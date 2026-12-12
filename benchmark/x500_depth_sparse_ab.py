"""Paired, pinned X500 benchmark: change only source residual sampling stride."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import platform
import statistics
import time

import numpy as np

from x500_depth_keyframe_replay import CAPTURE, CONTROL, archive, exact_match, read_images
from x500_depth_moving import score
from x500_depth_runtime_audit import frozen_temporal_functions
from x500_depth_search_cache import _kernel, register_depth

STRIDES = (4, 8, 16)
MODELS = {
    "OakD-Lite/model.sdf": "b65d0762d51cbeb7caa0b8a1982f1df18e4166df",
    "x500_depth/model.sdf": "ae58503526bc298dfcce476d1dc92dce94808896",
}
POSE_KEYS = ("optical_tx_m", "optical_tz_m", "camera_yaw_deg")


def verify_models(path):
    for relative, expected in MODELS.items():
        b = (path / relative).read_bytes()
        sha = hashlib.sha1(f"blob {len(b)}\0".encode() + b, usedforsecurity=False)
        if sha.hexdigest() != expected:
            raise ValueError(f"wrong pinned model: {relative}")


def valid_depth(depth):
    interior = depth[40:440:4, 95:545:4]
    return np.count_nonzero((interior > 1) & (interior < 10)) >= 1000


def choose_fixed(stamps, minimum_ns):
    idx = [0]
    for i in range(1, len(stamps)):
        if int(stamps[i]) - int(stamps[idx[-1]]) >= minimum_ns:
            idx.append(i)
    return idx


def admitted(result):
    return result["lateral_confident"] and result["min_cost_m"] <= .05


def profile(call, repeats):
    results, walls, cpus = [], [], []
    for _ in range(repeats):
        w, c = time.perf_counter_ns(), time.process_time_ns()
        result = call()
        cpus.append((time.process_time_ns() - c) / 1e6)
        walls.append((time.perf_counter_ns() - w) / 1e6)
        results.append(result)
    if any(r != results[0] for r in results[1:]):
        raise RuntimeError("registration differed across repeated deterministic inputs")
    return results[0], walls, cpus


def run_paired(stamps, depths, K, estimate, repeats, *, strides=STRIDES):
    # Deliberately identical predeclared attempts: adjacent usable frames, no
    # crossing missing/insufficient depth. The temporal leg below still honors
    # each arm's reject/reanchor behavior, using the measured result cache.
    valid = list(map(valid_depth, depths))
    pairs = [(i-1, i) for i in range(1, len(stamps)) if valid[i-1] and valid[i]]
    timings = {s: {"wall": [], "cpu": []} for s in strides}
    cache = {}
    for i, (a, b) in enumerate(pairs):
        order = strides[i % len(strides):] + strides[:i % len(strides)]
        for stride in order:
            r, wall, cpu = profile(lambda: register_depth(
                depths[a], depths[b], K, sample_stride=stride), repeats)
            cache[stride, a, b] = r
            timings[stride]["wall"] += wall
            timings[stride]["cpu"] += cpu
    # Successor views are indexed by data address, not by image equality.
    slots = {image.ctypes.data: i for i, image in enumerate(depths)}
    arms = {}
    for stride in strides:
        def lookup(a, b, k, *, refine):
            assert k is K and refine
            return cache[stride, slots[a.ctypes.data], slots[b.ctypes.data]]
        rows = estimate(stamps, depths, K, refine=True, register=lookup)
        arms[stride] = ([{k:v for k,v in row.items() if k != "registration_ms"} for row in rows],
                        [cache[stride,a,b] for a,b in pairs])
    return pairs, arms, timings


def errors_report(errors):
    return np.sqrt(np.mean(np.square(errors), axis=0)).tolist() if errors else None


def score_stopped(rows, references):
    table = {(x["stamp_ns"], x["segment_anchor_ns"]): x["truth"] for x in references}
    scored = []
    for row in rows:
        if row["status"] != "accepted":
            continue
        key = row["stamp_ns"], row["segment_anchor_ns"]
        if key in table:
            dx, dz, yaw = np.asarray(row["pose"]) - table[key]
            scored.append({"timestamp_ns":key[0], "anchor_ns":key[1],
                           "error":[float(np.hypot(dx, dz)), abs((yaw+180)%360-180)]})
    return scored


def score_paired(name, stamps, pairs, fits, moving_poses, models, stopped_ref):
    rows = [{"stamp_ns":int(stamps[b]), "segment_anchor_ns":int(stamps[a]),
             "status":"accepted", "pose":[fit[k] for k in POSE_KEYS]}
            for (a,b),fit in zip(pairs,fits,strict=True) if admitted(fit)]
    if name.startswith("moving"):
        return score(stamps, rows, moving_poses, models)["rows"]
    # Convert segment-local reference poses into each pair's local frame,
    # including the segment root. No crossing the missing-depth barrier.
    refs = {}
    for row in stopped_ref:
        key = row["stamp_ns"]
        anchor = row["segment_anchor_ns"]
        refs[anchor] = ([0.,0.,0.], anchor)
        refs[key] = (row["truth"], anchor)
    pair_refs = []
    for a,b in pairs:
        a,b = int(stamps[a]),int(stamps[b])
        (x,z,h), ra = refs[a]
        (xx,zz,hh), rb = refs[b]
        assert ra == rb
        c,s = np.cos(np.deg2rad(h)), np.sin(np.deg2rad(h))
        dx,dz = xx-x,zz-z
        pair_refs.append(dict(stamp_ns=b,segment_anchor_ns=a,
                              truth=[c*dx+s*dz,c*dz-s*dx,hh-h]))
    return score_stopped(rows,pair_refs)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("moving_zip", type=Path)
    p.add_argument("stopped_zip", type=Path)
    p.add_argument("models", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--repeats", type=int, default=2)
    args=p.parse_args()
    if args.repeats < 1:
        p.error("positive repeat count required")
    verify_models(args.models)
    _kernel()
    _, estimate = frozen_temporal_functions()
    moving = archive(args.moving_zip,CAPTURE)
    stopped = archive(args.stopped_zip,CONTROL)
    for z in (moving,stopped):
        bad = z.testzip()
        if bad:
            raise ValueError(f"artifact CRC failed: {bad}")
    stamp, depths, K = read_images(moving,"moving-observations.npz")
    chosen = choose_fixed(stamp,200_000_000)
    inputs={"moving_native":(stamp,depths,K),"moving_fixed_200ms":(stamp[chosen],depths[chosen],K)}
    for name in ("nominal","gap"):
        inputs[f"stopped_{name}"]=read_images(stopped,f"observation-{name}.npz")
    # Warm evaluator-independent solvers and compiler out of timed measurement.
    for s in STRIDES:
        register_depth(depths[0],depths[1],K,sample_stride=s)
    replays = {name:run_paired(*obs,estimate,args.repeats) for name,obs in inputs.items()}
    # Simulation ground truth read after all fits and temporal output are fixed.
    poses = json.loads(moving.read("moving-evaluator-poses.json"))
    refs = json.loads(stopped.read("report.json"))
    metrics, profiles = {}, {}
    for name,(pairs,arms,timings) in replays.items():
        stamps, ds, _ = inputs[name]
        is_moving = name.startswith("moving")
        stopped_ref = None if is_moving else refs[name.removeprefix("stopped_")]["truth_optical_segments"]
        estimates, pair_errors = {}, {}
        metrics[name] = {"input_frames":len(ds), "fixed_attempt_pairs":len(pairs), "arms":{}}
        profiles[name] = {}
        for stride,(rows,fits) in arms.items():
            estimates[stride] = (score(stamps,rows,poses,args.models)["rows"] if is_moving
                                 else score_stopped(rows,stopped_ref))
            pair_errors[stride] = score_paired(name,stamps,pairs,fits,poses,args.models,stopped_ref)
            dense_samples = [x["source_depth_samples"] for x in arms[4][1]]
            actual_samples = [x["source_depth_samples"] for x in fits]
            metrics[name]["arms"][stride]=dict(
                timeline=dict(Counter(row["status"] for row in rows)),
                accepted_fixed_pairs=sum(map(admitted,fits)),
                lost_fixed_pair_stamps_ns=[int(stamps[b]) for (a,b),dense,fit in
                    zip(pairs,arms[4][1],fits,strict=True) if admitted(dense) and not admitted(fit)],
                added_fixed_pair_stamps_ns=[int(stamps[b]) for (a,b),dense,fit in
                    zip(pairs,arms[4][1],fits,strict=True) if not admitted(dense) and admitted(fit)],
                median_source_samples=statistics.median(actual_samples),
                dense_fallbacks=sum(a == b for a,b in zip(dense_samples,actual_samples,strict=True)) if stride != 4 else 0,
                fixed_pairs_common_with_dense=exact_match(pair_errors[stride],pair_errors[4]),
                temporal_common_gauge_with_dense=exact_match(estimates[stride],estimates[4]),
                temporal_own_rmse_m_deg=errors_report([r["error"] for r in estimates[stride]]))
            profiles[name][stride] = dict(
                **{f"{kind}_p{percentile}_ms":float(np.percentile(xs,percentile))
                   for kind,xs in timings[stride].items() for percentile in (50,95)},
                cpu_total_ms=float(sum(timings[stride]["cpu"])),
                measurements=len(timings[stride]["wall"]))
    args.output.write_text(json.dumps(dict(repeats=args.repeats, machine=platform.machine(),
          python=platform.python_version(), numpy=np.__version__, metrics=metrics, timing=profiles),
          sort_keys=True,indent=2)+"\n")


if __name__ == "__main__":
    main()
