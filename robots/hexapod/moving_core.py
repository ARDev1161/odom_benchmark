"""Replay the digest-pinned moving Hexapod pulse pair. No truth in events."""
import argparse
import hashlib
import itertools
import json
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import numpy as np

from contact_core import BACKENDS, CORE_SHA, build_events, native_gyro, replay
from contact_fk import estimates, model_chains
from contact_outage import events_file
from contact_trajectory import STEP, index, reference
from physical_core import accuracy, records
from physical_unloading import NS, compare_native, moving_trigger

CAPTURE = "7df1824fe22c8d68d8b3b848eeb20fe8743cbdb7"
MODEL = "b146f84d58123caabfcea8fe2a5e2a353acc33de"
ART = {
    "control": (16668390338, "d8b6b7dc5d0d3a2157b474d770d15141ee5ddb2d8e7306de105dd4c89677fd7c"),
    "pulse": (16668270791, "c787284bf8a60dc7bb21b94598032c05078058c63aea75354846db16012c640b"),
}
FILES = {"capture-commit.txt", "model-commit.txt", "eval-world.sdf", "model.urdf",
         "report.json", "pulse_schedule.txt"} | {n + ".jsonl" for n in
         ("truth", "imu", "joints", "contacts", "predictions", "material_samples")}


def recovery_metrics(rows, fk, airborne_start, airborne_last, recontact):
    clock = sorted(rows)
    if (not clock or clock[0] > -180*NS or clock[-1] < 680*NS or
            any(b-a != STEP for a,b in zip(clock,clock[1:]))):
        raise ValueError("incomplete replay clock")
    def first(predicate):
        return next((t-recontact for t in clock if t>=recontact and predicate(t)),None)
    return {
        "valid_ticks": sum(rows[t]["valid"] for t in clock),
        "clock_ticks": len(clock),
        "airborne_ticks": sum(airborne_start<=t<=airborne_last for t in clock),
        "valid_ticks_during_airborne": sum(airborne_start<=t<=airborne_last and rows[t]["valid"] for t in clock),
        "longest_invalid_on_grid_ns": max((len(list(g))*STEP for valid,g in
            itertools.groupby(clock,lambda t: rows[t]["valid"]) if not valid), default=0),
        "first_fk_delay_after_recontact_ns": first(set(fk).__contains__),
        "first_valid_delay_after_recontact_ns": first(lambda t: rows[t]["valid"]),
    }


def comparable_urdf(data, side):
    root=ET.fromstring(data)
    nodes=root.findall(".//plugin[@name='m11::HexapodMaterialSlip']/enable_pulse")
    value="true" if side=="pulse" else "false"
    if len(nodes)!=1 or nodes[0].text!=value:
        raise ValueError("unexpected simulation perturbation switch")
    nodes[0].text="verified"
    return hashlib.sha256(ET.tostring(root)).hexdigest()


def verify(path, side):
    expected = ART[side][1]
    if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
        raise ValueError("unexpected outer artifact digest")
    with ZipFile(path) as z:
        if z.testzip() is not None:
            raise ValueError("bad zip CRC")
        listed = dict((name,digest) for digest,name in
                      (line.split() for line in z.read("SHA256SUMS").decode().splitlines()))
        if listed.keys()!=FILES or any(hashlib.sha256(z.read(n)).hexdigest()!=v
                                      for n,v in listed.items()):
            raise ValueError("incomplete or invalid internal manifest")
        if (z.read("capture-commit.txt").decode().strip()!=CAPTURE or
                z.read("model-commit.txt").decode().strip()!=MODEL):
            raise ValueError("incorrect capture or model commit")
        r = json.loads(z.read("report.json"))
        trigger,release = map(int,z.read("pulse_schedule.txt").split())
        if r["route"]!="holdout" or r["errors"]:
            raise ValueError("incomplete holdout")
        imu=records(z,"imu")
        p=index(records(z,"predictions"),prediction=True)
        calls=index(estimates(model_chains(ET.fromstring(z.read("model.urdf"))),
                    records(z,"joints"),imu,records(z,"contacts")),prediction=True)
        if p.keys()!=calls.keys():
            raise ValueError("FK grids differ")
        for t,x in p.items():
            y=calls[t]
            k="velocity_m_s"
            if ({a:b for a,b in x.items() if a!=k}!={a:b for a,b in y.items() if a!=k}
                or (x[k] is None)!=(y[k] is None)
                or (x[k] is not None and not np.allclose(x[k],y[k],atol=1e-12,rtol=0.))):
                raise ValueError(f"FK mismatch at {t}")
        events=list(build_events(p,(r["phase_bounds_ns"]["stand"][0],trigger+700*NS+1),
                                 dict(native_gyro(imu))))
        return trigger,release,r,events,comparable_urdf(z.read("model.urdf"),side)


def study(paths, out, exe=None):
    tapes={s:verify(paths[s],s) for s in ART}
    model_hashes={t[-1] for t in tapes.values()}
    if len(model_hashes)!=1:
        raise ValueError("URDF differs between arms")
    source={}
    report={"scope":"one simulated paired moving holdout, not hardware or a cross-gap accuracy result",
            "capture_commit":CAPTURE,"core_commit":CORE_SHA,"arms":{}}
    for s,(trigger,release,r,events,_) in tapes.items():
        dest=out/s
        dest.mkdir(parents=True,exist_ok=True)
        src,sha=events_file(dest,"events",events)
        clock=[e[0] for e in events if e[1]=="clock"]
        arm=report["arms"][s]={"events_sha256":sha,"artifact_id": ART[s][0]}
        if exe is not None:
            source[s]={b:replay(exe,src,"imu,contact",b,dest/b.replace(".","_"),clock)[0]
                       for b in BACKENDS}
        arm["sensor_event_counts"]={k:sum(e[1]==k for e in events) for k in ("imu","contact","clock")}
    # Only now open the evaluator inputs. No reference samples enter the event CSVs.
    truth,native={},{}
    for s,(trigger,release,r,events,_) in tapes.items():
        with ZipFile(paths[s]) as z:
            truth[s]={t-trigger:reference(row) for t,row in index(records(z,"truth")).items()}
            native[s]=records(z,"material_samples")
        report["arms"][s]["pre_force_measured_displacement_m"]=moving_trigger(
            r["phase_bounds_ns"]["reverse"],trigger,release,
            [(t+trigger,p[0],p[1]) for t,p in truth[s].items()])
    a,b=(tapes[s][0] for s in ART)
    phys=report["physical"]=compare_native(native["control"],native["pulse"],a,b)
    p=phys["pulse"]
    first,last,contact=(p[k] for k in ("airborne_start_ns","airborne_last_ns","recontact_ns"))
    for s,(trigger,_,_,events,_) in tapes.items():
        fk=[e[0]-trigger for e in events if e[1]=="contact"]
        arm=report["arms"][s]
        arm["fk_ticks_during_matched_airborne"] = sum(first <= t <= last for t in fk)
        arm["first_fk_delay_after_matched_recontact_ns"] = next((t-contact for t in fk if t>=contact),None)
        arm["backends"]={}
        for backend,output in source.get(s,{}).items():
            rows={t-trigger:r for t,r in output.items() if -200*NS <= t-trigger <= 700*NS}
            m=recovery_metrics(rows,fk,first,last,contact)
            if any("xyz" in r or "quat_xyzw" in r for r in rows.values() if not r["valid"]):
                raise ValueError("invalid pose escaped replay")
            m["relative_error_contiguous_valid_spans"]=accuracy(rows,truth[s],sorted(rows))
            arm["backends"][backend]=m
    return report


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for k in ("control","pulse","out"):
        p.add_argument(k,type=Path)
    p.add_argument("--exe",type=Path)
    a=p.parse_args()
    print(json.dumps(study({"control":a.control,"pulse":a.pulse},a.out,
                         a.exe.resolve() if a.exe else None),allow_nan=False,indent=2))
