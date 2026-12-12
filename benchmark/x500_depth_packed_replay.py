"""Compare scalar, SSE4.1 and optional AVX2 dense projection on pinned observation archives."""
import argparse
from collections import Counter
import json
from pathlib import Path
import platform
import subprocess
import time

import numpy as np

from x500_depth_keyframe_replay import CAPTURE, CONTROL, archive, read_images
from x500_depth_moving import score
from x500_depth_runtime_audit import frozen_temporal_functions, untimed
from x500_depth_search_cache import register_depth
from x500_depth_sparse_ab import (
    POSE_KEYS, errors_report, score_paired, score_stopped, verify_models,
)
from x500_depth_sparse_holdout import selected_inputs, verify_motion

ARMS = ("scalar", "packed")
MODEL_COMMIT = b"e05f4312d3f28aa621157610584a4870406cb6d3"


def compare(observations, estimate, repeats, arms=ARMS):
    stamps, depths, k = observations
    runs, reference = {arm: [] for arm in arms}, None
    for i in range(repeats):
        start = i % len(arms)
        for arm in arms[start:] + arms[:start]:
            cpu = []
            def timed(a, b, k, *, refine):
                c = time.process_time_ns()
                result = register_depth(a, b, k, refine=refine, packed_projection=(arm == "packed"),
                                        vector_pixels=(arm == "vector"))
                cpu.append((time.process_time_ns() - c) / 1e6)
                return result

            w, c = time.perf_counter_ns(), time.process_time_ns()
            rows = estimate(stamps, depths, k, refine=True, register=timed)
            process_ms = (time.process_time_ns() - c) / 1e6
            wall_ms = (time.perf_counter_ns() - w) / 1e6
            clean = untimed(rows)
            if reference is None:
                reference = clean
            if clean != reference:
                raise AssertionError(f"{arm} repeat {i}: dense estimate or temporal row differs")
            wall = [x["registration_ms"] for x in rows if "estimate" in x]
            if len(wall) != len(cpu) or not wall:
                raise AssertionError("missing registration timings")
            runs[arm].append((wall, cpu, wall_ms, process_ms))
    profiles = {}
    for arm, data in runs.items():
        wall = [x for w, _, _, _ in data for x in w]
        cpu = [x for _, c, _, _ in data for x in c]
        profiles[arm] = dict(measurements=len(wall), total_pair_cpu_ms=sum(cpu),
                            cpu_pair_p95_ms=float(np.percentile(cpu, 95)),
                            wall_pair_p95_ms=float(np.percentile(wall, 95)),
                            sequence_wall_ms=[sw for _, _, sw, _ in data],
                            sequence_cpu_ms=[sc for _, _, _, sc in data])
    return reference, profiles


def checked_archive(path, expected):
    z = archive(path, expected)
    if bad := z.testzip():
        raise ValueError(f"archive CRC failed: {bad}")
    return z


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--models", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--repeats", type=int, default=2)
    p.add_argument("--vector-pixels", action="store_true", help="Include the explicit Linux x86-64 AVX2 arm")
    inputs = p.add_mutually_exclusive_group(required=True)
    inputs.add_argument("--develop", type=Path, nargs=2, metavar=("MOVING", "STOPPED"))
    inputs.add_argument("--holdout", type=Path)
    p.add_argument("--sha256")
    args = p.parse_args()
    if args.repeats < 1 or bool(args.holdout) != bool(args.sha256):
        p.error("positive repeats and --sha256 for holdout only")
    verify_models(args.models)
    if args.develop:
        moving, stopped = (checked_archive(path, sha) for path, sha in zip(args.develop, (CAPTURE, CONTROL)))
        observations = {"moving_200ms": selected_inputs(*read_images(moving, "moving-observations.npz"))}
        observations.update({name: read_images(stopped, f"observation-{name}.npz") for name in ("nominal", "gap")})
        digests = [CAPTURE, CONTROL]
    else:
        if args.sha256 in (CAPTURE, CONTROL):
            raise ValueError("development captures are not a holdout")
        moving = checked_archive(args.holdout, args.sha256)
        if moving.read("models.commit").strip() != MODEL_COMMIT:
            raise ValueError("wrong model snapshot")
        observations = {"holdout_200ms": selected_inputs(*read_images(moving, "moving-observations.npz"))}
        digests = [args.sha256]
    first = next(iter(observations.values()))
    arms = ARMS + ("vector",) if args.vector_pixels else ARMS
    for arm in arms:
        register_depth(first[1][0], first[1][1], first[2], packed_projection=(arm == "packed"),
                       vector_pixels=(arm == "vector"))
    _, estimate = frozen_temporal_functions()
    measured = {name: compare(obs, estimate, args.repeats, arms) for name, obs in observations.items()}
    # No truth read before all arms' full temporal outputs are fixed/equal.
    poses = json.loads(moving.read("moving-evaluator-poses.json"))
    refs = json.loads(stopped.read("report.json")) if args.develop else {}
    result = {}
    for name, (rows, profile) in measured.items():
        stamps, _, _ = observations[name]
        attempts = [r for r in rows if "estimate" in r]
        fitted = [r for r in rows if r["status"] == "accepted"]
        if name in refs:
            reference = refs[name]["truth_optical_segments"]
            indices = {int(stamp): i for i, stamp in enumerate(stamps)}
            pair_indices = [(indices[r["previous_stamp_ns"]], indices[r["stamp_ns"]]) for r in attempts]
            increments = score_paired(name, stamps, pair_indices, [r["estimate"] for r in attempts],
                                      None, args.models, reference)
            trajectory = score_stopped(rows, reference)
        else:
            motion_check = verify_motion if args.holdout else None
            trajectory = score(stamps, rows, poses, args.models, verify_motion=motion_check)["rows"]
            increment_rows = [dict(stamp_ns=r["stamp_ns"], status="accepted",
                                   segment_anchor_ns=r["previous_stamp_ns"],
                                   pose=[r["estimate"][key] for key in POSE_KEYS]) for r in fitted]
            increments = score(stamps, increment_rows, poses, args.models, verify_motion=motion_check)["rows"]
        result[name] = dict(input_frames=len(stamps), statuses=dict(Counter(r["status"] for r in rows)),
                            exact_all_temporal_and_registration_fields_except_time=True,
                            attempts=[[r["previous_stamp_ns"], r["stamp_ns"]] for r in attempts],
                            accepted_pairs=len(fitted),
                            trajectory_scores=len(trajectory), increment_scores=len(increments),
                            trajectory_rmse_m_deg=errors_report([r["error"] for r in trajectory]),
                            increment_rmse_m_deg=errors_report([r["error"] for r in increments]),
                            profile=profile)
    args.output.write_text(json.dumps(dict(runs=result, archive_sha256=digests,
           repeats=args.repeats, machine=platform.machine(), python=platform.python_version(),
           numpy=np.__version__, git_head=subprocess.check_output(["git", "rev-parse", "HEAD"],
           cwd=Path(__file__).resolve().parent, text=True).strip()), indent=2, sort_keys=True) + "\n")


if __name__ == "__main__":
    main()
