"""Replay two fixed camera outages without including reference in pair admission."""
import argparse
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from depth_registration import paired_fit, unproject

OUTAGES_NS = ((4_100_000_000, 4_600_000_000), (5_850_000_000, 6_350_000_000))
MAX_DT_NS = 150_000_000
PLANAR = [0, 1, 5]


def pair_plan(stamps, keep, max_dt_ns):
    if len(keep) != len(stamps) or any(np.diff(stamps) <= 0):
        raise ValueError("invalid depth timing or keep mask")
    seen = [int(i) for i in np.flatnonzero(keep)]
    return [(a, b) for a, b in zip(seen[:-1], seen[1:])
            if max_dt_ns is None or int(stamps[b] - stamps[a]) <= max_dt_ns]


def report_plan(stamps, rows, outages):
    planar = [(int(stamps[a]), int(stamps[b])) for a, b, valid in rows if valid]
    result = []
    for lo, hi in outages:
        first = next(((a, b) for a, b in planar if a >= hi), None)
        bridges = [(a, b) for a, b in planar if a < lo and b >= hi]
        result.append(dict(lo_ns=lo, hi_ns=hi,
                           first_planar_anchor_ns=first[0] if first else None,
                           recovery_since_requested_end_ns=first[1] - hi if first else None,
                           admitted_outage_bridge_ns=bridges))
    endpoints = [b for a, b in planar]
    return dict(planar_pairs=len(planar), next_stamp_count=len(rows),
                max_interval_between_planar_stamps_ns=max(
                    (b - a for a, b in zip(endpoints, endpoints[1:])), default=None),
                outages=result)


def run(path):
    raw = (path / "d455-depth.npz").read_bytes()
    window = (path / "depth-window.json").read_bytes()
    start = int(json.loads(window)["capture_start_stamp_ns"])
    with np.load(BytesIO(raw), allow_pickle=False) as d:
        stamps = d["stamp_ns"].astype(np.int64)
        if len(stamps) < 60 or not np.all(np.diff(stamps) > 0):
            raise ValueError("insufficient or nonmonotonic rendered depth")
        cloud = [unproject(im, d["K_full"], int(d["sampling_stride"])) for im in d["depth_m"]]
    times = tuple((start + a, start + b) for a, b in OUTAGES_NS)
    masks = [(stamps >= a) & (stamps < b) for a, b in times]
    if any(int(m.sum()) < 3 for m in masks):
        raise ValueError("cannot score an unobserved outage")
    keep = ~np.logical_or.reduce(masks)
    plans = {
        "nominal_native": pair_plan(stamps, np.ones(len(stamps), bool), None),
        "outage_ungated": pair_plan(stamps, keep, None),
        "outage_reanchor": pair_plan(stamps, keep, MAX_DT_NS),
    }
    if not set(plans["outage_reanchor"]) <= set(plans["nominal_native"]):
        raise ValueError("synthetic gap not separated by the predeclared clock limit")
    fits = {p: paired_fit(cloud[p[0]], cloud[p[1]]) for p in sorted(set().union(*plans.values()))}
    # Reference may only score already frozen emissions.
    truth_raw = (path / "truth.jsonl").read_bytes()
    truth = [json.loads(line) for line in truth_raw.splitlines()]
    ts = np.array([v["stamp_ns"] for v in truth], dtype=np.int64)
    if (len(ts) < 2 or not np.all(np.diff(ts) > 0) or
            stamps[0] < ts[0] or stamps[-1] > ts[-1]):
        raise ValueError("reference must be monotonic and bracket every depth frame")
    inside = (ts[1:] >= stamps[0]) & (ts[:-1] <= stamps[-1])
    if np.any(np.diff(ts)[inside] > 250_000_000):
        raise ValueError("gapped reference cannot score the capture")
    origin = ts[0]
    t1, t2 = (ts - origin) / 1e9, (stamps - origin) / 1e9
    p = np.array([v["xyz"] for v in truth])
    pos = np.column_stack([np.interp(t2, t1, x) for x in p.T])
    rot = Slerp(t1, Rotation.from_quat([v["quat_xyzw"] for v in truth]))(t2)

    def score(plan):
        rows = []
        for a, b in plan:
            t, r, axes = fits[a, b]
            if not np.all(axes[PLANAR]):
                continue
            ref_t = rot[a].inv().apply(pos[b] - pos[a])
            ref_r = rot[a].inv() * rot[b]
            rows.append(dict(anchor_ns=int(stamps[a]), end_ns=int(stamps[b]),
                             xy_error_m=float(np.linalg.norm((t - ref_t)[:2])),
                             yaw_component_error_deg=float(np.rad2deg(r.as_rotvec()[2] - ref_r.as_rotvec()[2]))))
        return rows

    result = {}
    for name, plan in plans.items():
        result[name] = report_plan(stamps, [(a, b, bool(np.all(fits[a, b][2][PLANAR])))
                                           for a, b in plan], times)
        result[name]["scores"] = score(plan)
    return dict(schema=1, depth_sha256=sha256(raw).hexdigest(),
                window_sha256=sha256(window).hexdigest(), truth_sha256=sha256(truth_raw).hexdigest(),
                native_frames=len(stamps), max_native_dt_ns=int(np.max(np.diff(stamps))),
                rejected_native_over_limit=int(np.sum(np.diff(stamps) > MAX_DT_NS)),
                dropped_counts=[int(m.sum()) for m in masks], max_pair_dt_ns=MAX_DT_NS,
                exact_common_planar_support=score(plans["outage_reanchor"]), cases=result)


if __name__ == "__main__":
    arg = argparse.ArgumentParser(description=__doc__)
    arg.add_argument("capture", type=Path)
    print(json.dumps(run(arg.parse_args().capture), indent=2, allow_nan=False))
