"""Measure the stock Waffle image-pair fit, not ROS callback or Gazebo latency."""
import argparse
from collections import Counter
from hashlib import sha256
from itertools import islice
import json
import math
from pathlib import Path
import platform
import time

import cv2
import numpy as np


def disjoint(frames):
    previous = None
    last = -1
    for stamp, image in frames:
        if stamp <= last:
            raise ValueError("camera timestamp order")
        last = stamp
        if previous is None:
            previous = stamp, image
        else:
            start, anchor = previous
            yield start, stamp, anchor, image
            previous = None


def selected(pairs):
    return islice(pairs, 0, None, 8)


def compare(pairs, evaluate, *, block_size=16):
    if block_size <= 0:
        raise ValueError("block size")
    timings = {k: [[], []] for k in (1, 2)}
    rows = {k: [[], []] for k in (1, 2)}
    pairs = iter(pairs)
    block_no = 0
    while block := list(islice(pairs, block_size)):
        order = (2, 1, 1, 2) if block_no % 2 == 0 else (1, 2, 2, 1)
        repeat = Counter()
        for threads in order:
            r = repeat[threads]
            repeat[threads] += 1
            for pair in block:
                value, cpu_ns, wall_ns = evaluate(pair, threads)
                rows[threads][r].append(value)
                timings[threads][r].append((cpu_ns, wall_ns))
        block_no += 1
    return timings, rows


def camera_frames(bag):
    # Reuse the production exporter's pixel conversion and stamp parser.
    from export_flow import gray, ns, rosbag2_py, deserialize_message, Image

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    while reader.has_next():
        topic, payload, receipt = reader.read_next()
        if topic == "/down_flow/image":
            msg = deserialize_message(payload, Image)
            stamp = ns(msg.header.stamp)
            if stamp != receipt:
                raise ValueError("camera header/record timestamp mismatch")
            yield stamp, gray(msg)


def measure_fit(pair, threads):
    from flow_world import FLOOR_DISTANCE, HFOV, WIDTH
    from optical_flow import estimate

    t0, t1, a, b = pair
    if cv2.getNumThreads() != threads:
        cv2.setNumThreads(threads)
    focal = WIDTH / (2 * math.tan(HFOV / 2))
    wall = time.perf_counter_ns()
    cpu = time.process_time_ns()
    value, reason = estimate(a, b, (t1 - t0) / 1e9, FLOOR_DISTANCE, focal)
    cpu_ns = time.process_time_ns() - cpu
    wall_ns = time.perf_counter_ns() - wall
    return dict(start_ns=t0, stamp_ns=t1, reason=reason, measurement=value), cpu_ns, wall_ns


def summarize(timings):
    cpu, wall = np.asarray(timings, dtype=np.int64).T
    return dict(cpu_total_s=float(cpu.sum() / 1e9), cpu_p95_ms=float(np.quantile(cpu, .95) / 1e6),
                wall_p50_ms=float(np.quantile(wall, .50) / 1e6),
                wall_p95_ms=float(np.quantile(wall, .95) / 1e6))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--bag", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    cv2.setNumThreads(1)
    timing, results = compare(selected(disjoint(camera_frames(args.bag))), measure_fit)
    n = len(results[2][0])
    if n < 100 or sum(row["reason"] == "ok" for row in results[2][0]) < 30:
        raise ValueError("insufficient usable observations in the predeclared camera sample")
    args.output.mkdir(parents=True, exist_ok=False)
    hashes, report = {}, {}
    for threads in (1, 2):
        for rep in (0, 1):
            key = f"threads-{threads}-repeat-{rep + 1}"
            rows = results[threads][rep]
            payload = "".join(json.dumps(r, sort_keys=True, allow_nan=False) + "\n" for r in rows)
            (args.output / (key + ".jsonl")).write_text(payload)
            (args.output / (key + "-timings.json")).write_text(json.dumps(timing[threads][rep]))
            hashes[key] = sha256(payload.encode()).hexdigest()
            report[key] = {"counts": Counter(r["reason"] for r in rows), **summarize(timing[threads][rep])}
    first = results[2][0]
    disagreements = {f"{threads}/{rep+1}": sum(a != b for a, b in zip(first, results[threads][rep], strict=True))
                     for threads in (1, 2) for rep in (0, 1)}
    parallel = next((line.strip() for line in cv2.getBuildInformation().splitlines()
                     if "Parallel framework" in line), "unknown")
    summary = dict(pairs=n, algorithm="stock estimate, corner retry disabled",
                   sampling="pair indexes 0,8,16,... in original disjoint native sequence",
                   untimed_sha256=hashes, bitwise_identical=len(set(hashes.values())) == 1,
                   disagreeing_rows=disagreements, opencv=cv2.__version__, parallel=parallel,
                   machine=platform.machine(), repetitions=report)
    print(json.dumps(summary, indent=2))
    (args.output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")


if __name__ == "__main__":
    main()
