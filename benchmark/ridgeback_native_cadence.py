"""Actual RF2O native scan pairs vs sparse office holdout; non-product benchmark."""
import argparse
from bisect import bisect_left
from collections import Counter
import csv
import json
import math
from pathlib import Path
from zipfile import ZipFile

from clearpath_rf2o_pairs import truth_delta
from evaluator import interpolate, load, validate
from export_clearpath_scans import sha
from fixed_sensor_geometry import scan_delta_to_base
from ridgeback_cadence_limits import episodes_from, summarize
from ridgeback_frozen_contact import labels_from_capture
from ridgeback_lateral_disagreement import LIDARS, NS, PAIR_MAX_NS, integrate, read_events, replay

ARCHIVES = {
    "nominal": (16630336088, "9ac94c14329d24fc704bed3256efd859ef103851e076ee149bcd773a5302d9f8"),
    "low_mu": (16630426062, "957306db9db51b0d1605a99978009e7d5f340e715517a14d7b7536c4dfca9c4a"),
}


def expected_pairs(stamps, phase):
    if phase not in (0, 1) or any(a >= b for a, b in zip(stamps, stamps[1:])):
        raise ValueError("native disjoint pair support")
    return list(zip(stamps[phase::2], stamps[phase+1::2]))


def unpack(surface, archive, root):
    _, digest = ARCHIVES[surface]
    if sha(archive) != digest:
        raise ValueError("holdout archive digest")
    with ZipFile(archive) as z:
        if z.testzip():
            raise ValueError("holdout archive CRC")
        for n in z.namelist():
            if n.startswith(("recording/", "events/", "native-material/", "pairs/")):
                z.extract(n, root)
        z.extract("scan-sources.json", root)
    r = root / "recording"
    rec = json.loads((r/"recording.json").read_text())
    if rec["robot"] != "ridgeback" or rec["seed"] != 73 or rec["lateral_sign"] != 1 or not rec["pass"]:
        raise ValueError("recording identity")
    for name, h in rec["file_sha256"].items():
        if sha(r/name) != h:
            raise ValueError("recording content hash")
    events = json.loads((root/"events/events.json").read_text())
    if events["recording_sha256"] != sha(r/"recording.json") or events["events_sha256"] != sha(root/"events/events.csv"):
        raise ValueError("events not bound to capture")


def read_native(path, supports, mount):
    pairs = []
    with path.open() as f:
        for row in csv.DictReader(f):
            a,b,status = int(row["start_ns"]),int(row["end_ns"]),row["status"]
            width = b - a
            if status not in ("ok", "gap", "rejected", "nonfinite") or (width > 50_000_000) != (status=="gap"):
                raise ValueError("native status/support")
            delta = None
            if status == "ok":
                d = tuple(float(row[k]) for k in ("dx", "dy", "dyaw"))
                if not all(map(math.isfinite,d)):
                    raise ValueError("nonfinite accepted increment")
                delta = scan_delta_to_base(mount, d)
            pairs.append((a,b,status,delta))
    if [(a,b) for a,b,_,_ in pairs] != supports:
        raise ValueError("actual RF2O support mismatch")
    return pairs


def residual_rows(pairs, wheels, clocks):
    wt = [w.stamp for w in wheels]
    for a,b,status,delta in pairs:
        i = bisect_left(clocks, b)
        if i >= len(clocks):
            break
        now = clocks[i]
        y = integrate(wheels,a,b,wt) if status=="ok" and now-b <= PAIR_MAX_NS else None
        r = None if y is None else (y-delta[1])/((b-a)/NS)
        yield now,a,b,r


def reference_rmse(pairs, truth):
    stamps = [v["stamp_ns"] for v in truth]
    e = []
    for a,b,status,delta in pairs:
        if status!="ok":
            continue
        u,v=(interpolate(truth,stamps,t,40_000_000) for t in (a,b))
        if u is not None and v is not None:
            e.append((delta[1]-truth_delta(u,v)[1])/((b-a)/NS))
    return dict(matched=len(e),lateral_pair_velocity_rmse_mps=math.sqrt(sum(x*x for x in e)/len(e)) if e else None)


def score(root, scans, out, surface):
    r = root/"recording"
    rec = json.loads((r/"recording.json").read_text())
    anchor,end=rec["motion_start_ns"],rec["motion_end_ns"]
    if rec.get("command_prelude_s")!=32 or end-anchor!=42*NS:
        raise ValueError("unexpected capture window")
    start,floor=anchor+32*NS,anchor+30*NS
    wheels,sparse,clocks=read_events((root/"events/events.csv").read_text())
    old,_=replay(wheels,sparse,clocks)
    orig=json.loads((root/"scan-sources.json").read_text())
    native=json.loads((scans/"scan-sources.json").read_text())
    if native["recording_sha256"]!=orig["recording_sha256"] or native["mount_snapshot_sha256"]!=orig["mount_snapshot_sha256"]:
        raise ValueError("native source lineage")
    labels=labels_from_capture(root/"native-material/material.jsonl")
    episodes=episodes_from(*labels,start,end)
    if (surface=="nominal" and episodes) or (surface=="low_mu" and len(episodes)!=4):
        raise ValueError("unexpected contact population")
    truth=load(r/"truth.jsonl")
    validate(truth,True)
    result=dict(surface=surface,archive_sha256=ARCHIVES[surface][1],sources={})
    in_route=lambda a,b: start<=a<b<end
    for f in LIDARS:
        s=native["sources"][f]
        prior=orig["sources"][f]
        p=scans/s["file"]
        if (s["min_period_ns"]!=0 or s["kept_count"]!=s["raw_count"] or
                s["raw_count"]!=prior["raw_count"] or s["mount"]!=prior["mount"] or
                s["topic"]!=prior["topic"] or s["geometry"]!=prior["geometry"] or s["duplicates"] or sha(p)!=s["sha256"]):
            raise ValueError("invalid native scan stream")
        stamps=[int(line.split(maxsplit=1)[0]) for line in p.read_text().splitlines()]
        if len(stamps)!=s["raw_count"]:
            raise ValueError("native scan count")
        report=dict(sparse=summarize([r for r in old[f] if in_route(r[1],r[2]) and r[0]<end],episodes,floor))
        for phase in (0,1):
            path=out/f"{f}-phase{phase}.csv"
            pairs=read_native(path,expected_pairs(stamps,phase),s["mount"]["planar_mount"])
            rows=[r for r in residual_rows(pairs,wheels,clocks) if in_route(r[1],r[2]) and r[0]<end]
            if not rows or not any(r[3] is not None for r in rows):
                raise ValueError("no useful native RF2O")
            pack=summarize(rows,episodes,floor)
            selected=[x for x in pairs if in_route(x[0],x[1])]
            pack.update(reference_rmse(selected,truth),sensor_pairs_sha256=sha(path),
                        producer_status=dict(Counter(x[2] for x in selected)))
            report[f"native_phase{phase}"]=pack
        result["sources"][f]=report
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("surface",choices=ARCHIVES)
    p.add_argument("archive",type=Path)
    p.add_argument("root",type=Path)
    p.add_argument("--scans",type=Path)
    p.add_argument("--results",type=Path)
    a=p.parse_args()
    if a.scans is None and a.results is None:
        unpack(a.surface,a.archive,a.root)
    elif a.scans is not None and a.results is not None:
        if sha(a.archive)!=ARCHIVES[a.surface][1]:
            raise ValueError("wrong scoring archive")
        report=score(a.root,a.scans,a.results,a.surface)
        (a.results/"cadence-report.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    else:
        p.error("both --scans and --results are required for scoring")


if __name__ == "__main__":
    main()
