
"""Deterministic-policy replay of digest-pinned X500 simulation captures."""
import argparse
from collections import Counter
import hashlib
import io
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np

from x500_depth_keyframes import MIN_NS, latest_only, select_indices
from x500_depth_moving import score
from x500_depth_runtime_audit import frozen_temporal_functions
from x500_depth_search_cache import _kernel, register_depth

CAPTURE = "3dcb59eaf69804165e728d1bfa4a3e635e5d46189fb7812fa514e08bf18ff30c"
CONTROL = "201a53cc30f286d671b1cfcc39e931b17d16b563a2c657c7d853574c16c668ea"


def archive(path, sha):
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != sha:
        raise ValueError(f"wrong ZIP digest: {path}")
    return ZipFile(io.BytesIO(data))


def read_images(z, name):
    with np.load(io.BytesIO(z.read(name)), allow_pickle=False) as f:
        return [f[key] for key in ("stamps_ns", "depths_m", "K")]


def selected_estimates(stamps, depths, K, selected, estimate):
    rows, run = [], []

    def flush():
        if run:
            rows.extend(estimate(stamps[run], depths[run], K, refine=True,
                                 register=register_depth))
            run.clear()

    for i, reason in selected:
        if reason in ("anchor", "gap_before", "missing", "low_support"):
            flush()
        if reason in ("missing", "low_support"):
            rows.append(dict(stamp_ns=int(stamps[i]), status=reason,
                             registration_ms=None))
        else:
            run.append(i)
    flush()
    return rows


def summary(stamps, selected, estimates):
    work = [row["registration_ms"] for row in estimates if row["registration_ms"] is not None]
    return dict(input_frames=len(stamps),
                choices=[[int(stamps[i]), reason] for i, reason in selected],
                statuses=dict(Counter(row["status"] for row in estimates)),
                registration_p50_ms=float(np.median(work)) if work else None)


def exact_match(candidate, reference):
    refs = {(row["timestamp_ns"], row["anchor_ns"]): row["error"] for row in reference}
    common = [(row["error"], refs[key]) for row in candidate
              if (key := (row["timestamp_ns"], row["anchor_ns"])) in refs]
    return dict(matched=len(common),
                candidate_reference_rmse_m_deg=np.sqrt(np.mean(np.square(common), axis=0)).tolist() if common else None)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("cadence_zip", type=Path)
    p.add_argument("stopped_zip", type=Path)
    p.add_argument("models", type=Path)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    _kernel()
    _, estimate = frozen_temporal_functions()
    moving = archive(args.cadence_zip, CAPTURE)
    stopped = archive(args.stopped_zip, CONTROL)
    stamp, depth, K = read_images(moving, "moving-observations.npz")
    # Frame indices below specify missing-input controls only, not keyframe tuning.
    midpoint = len(stamp) // 2
    labeled = depth.copy()
    labeled[midpoint] = np.nan
    short = np.arange(len(stamp)) != midpoint
    long = np.abs(np.arange(len(stamp)) - midpoint) > 1
    moving_inputs = dict(native_ros=(stamp, depth), labeled_missing=(stamp, labeled),
                         silent_single=(stamp[short], depth[short]),
                         silent_three=(stamp[long], depth[long]))
    runs = {}
    timing = {}
    for name, (ts, ds) in moving_inputs.items():
        choices = select_indices(ts, ds, transport_max_ns=100_000_000)
        runs[name] = ts, choices, selected_estimates(ts, ds, K, choices, estimate)
    # Fixed minimum-spacing ablation for nominal native captures only.
    fixed = [(0, "anchor")]
    for i in range(1, len(stamp)):
        if stamp[i] - stamp[fixed[-1][0]] >= MIN_NS:
            fixed.append((i, "fixed_min"))
    runs["fixed_min_200ms"] = stamp, fixed, selected_estimates(stamp, depth, K, fixed, estimate)
    # Arrival and prior dense solver statistics are timing input only, not truth.
    prior = json.loads(moving.read("cadence-report.json"))
    arrivals = prior["stream"]["retained_pair_ready_ns"]
    service = round(prior["trials"]["dense"]["registration_p50_ms"] * 1e6)
    scheduled, dropped = latest_only(runs["native_ros"][1], arrivals, service)
    choices = [(i, reason) for i, reason, _, _ in scheduled]
    runs["latest_only"] = stamp, choices, selected_estimates(stamp, depth, K, choices, estimate)
    timing["latest_only"] = dict(service_ms=service / 1e6,
                                 dropped_candidate_stamps_ns=[int(stamp[i]) for i in dropped],
                                 solves=[dict(stamp_ns=int(stamp[i]), wait_ms=(start - arrivals[i]) / 1e6,
                                              age_at_finish_ms=(end - arrivals[i]) / 1e6)
                                         for i, why, start, end in scheduled if why in ("change", "deadline")])
    rendering = {}
    for name in ("nominal", "gap"):
        ts, ds, intrinsics = read_images(stopped, f"observation-{name}.npz")
        # This archive contains only staged stopped renders every 633–634 ms.
        choices = select_indices(ts, ds, transport_max_ns=1_000_000_000)
        rendering[name] = ts, choices, selected_estimates(ts, ds, intrinsics, choices, estimate)

    # No evaluator pose or accuracy rows accessed until every estimator runs.
    poses = json.loads(moving.read("moving-evaluator-poses.json"))
    report = {"timing_simulation": timing, "moving": {}, "stopped": {},
              "units": ["metres", "degrees"]}
    for name, (ts, choices, rows) in runs.items():
        result = summary(ts, choices, rows)
        scored = score(ts, rows, poses, args.models)
        result["coverage_accepted_over_input"] = [scored["accepted"], len(ts)]
        result["accepted_rows"] = scored["rows"]
        result["own_timestamps_rmse_m_deg"] = scored["rmse"]
        for baseline in ("dense", "floor_440ms"):
            result[f"common_with_{baseline}"] = exact_match(scored["rows"], prior["trials"][baseline]["rows"])
        report["moving"][name] = result
    report["moving"]["native_ros"]["common_with_fixed_min_200ms"] = exact_match(
        report["moving"]["native_ros"]["accepted_rows"],
        report["moving"]["fixed_min_200ms"]["accepted_rows"])
    reference = json.loads(stopped.read("report.json"))
    for name, (ts, choices, rows) in rendering.items():
        result = summary(ts, choices, rows)
        indexed = {(row["stamp_ns"], row["segment_anchor_ns"]): row for row in
                   reference[name]["truth_optical_segments"]}
        matched = []
        for row in rows:
            if row["status"] != "accepted":
                continue
            key = row["stamp_ns"], row["segment_anchor_ns"]
            if key in indexed:
                expected = indexed[key]
                x, z, yaw = np.asarray(row["pose"]) - expected["truth"]
                matched.append(([float(np.hypot(x, z)), abs((yaw + 180) % 360 - 180)],
                                expected["refined_error"]))
        result["matched_same_gauge"] = len(matched)
        result["matched_candidate_reference_rmse_m_deg"] = (
            np.sqrt(np.mean(np.square(matched), axis=0)).tolist() if matched else None)
        report["stopped"][name] = result
    args.output.write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
