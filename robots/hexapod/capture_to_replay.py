#!/usr/bin/env python3
"""Adapt the pinned Hexapod pilot JSONL, keeping estimator and reference paths separate."""
import argparse
import json
import math
from pathlib import Path

# Declared nominal model/launch parameters, not fit to the measured trajectory.
HEXAPOD_STAND_Z = 0.143
REPLAY_PRIOR_Z = 0.24
SETTLE_NS = 1_500_000_000


def _messages(rows, frame):
    last = 0
    for row in rows:
        stamp, msg = row["stamp_ns"], row["message"]
        header = msg["header"]
        if type(stamp) is not int or stamp <= last:
            raise ValueError("nonpositive or nonmonotonic acquisition timestamp")
        if header["frame_id"] != frame:
            raise ValueError(f"unexpected frame {header['frame_id']!r}, expected {frame!r}")
        if stamp != header["stamp"]["sec"] * 10**9 + header["stamp"]["nanosec"]:
            raise ValueError("timestamp/header mismatch")
        last = stamp
        yield stamp, msg


def _values(fields, keys):
    values = [fields[k] for k in keys]
    if not all(math.isfinite(v) for v in values):
        raise ValueError("nonfinite sample")
    return values


def normalize_imu(rows):
    kept = []
    first = None
    for stamp, msg in _messages(rows, "base_link"):
        if first is None:
            first = stamp
        accel = _values(msg["linear_acceleration"], "xyz")
        gyro = _values(msg["angular_velocity"], "xyz")
        if stamp - first >= SETTLE_NS:
            kept.append({"stamp_ns": stamp, "accel": accel, "gyro": gyro})
    if len(kept) < 2:
        raise ValueError("not enough raw samples after settling")
    return kept


def normalize_truth(rows, earliest=None):
    kept = []
    for stamp, msg in _messages(rows, "odom_ground_truth"):
        if msg["child_frame_id"] != "base_footprint":
            raise ValueError("unexpected truth child frame")
        pose = msg["pose"]["pose"]
        xyz = _values(pose["position"], "xyz")
        q = _values(pose["orientation"], "xyzw")
        if abs(math.hypot(*q) - 1) > 1e-5:
            raise ValueError("invalid truth quaternion")
        if earliest is None or stamp >= earliest:
            # Default launch declares zero x/y/yaw. Keep model orientation (-Y forward)
            # in both estimates and truth. Translate only nominal standing height.
            xyz[2] = xyz[2] - HEXAPOD_STAND_Z + REPLAY_PRIOR_Z
            kept.append({"stamp_ns": stamp, "xyz": xyz, "quat_xyzw": q})
    if not kept:
        raise ValueError("no reference samples")
    return kept


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("kind", choices=("imu", "truth"))
    p.add_argument("--input", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--earliest-truth", type=int)
    a = p.parse_args()
    if a.kind == "imu" and a.earliest_truth is not None:
        p.error("--earliest-truth is for evaluator reference only")
    raw = map(json.loads, a.input.read_text().splitlines())
    data = normalize_imu(raw) if a.kind == "imu" else normalize_truth(raw, a.earliest_truth)
    a.output.parent.mkdir(parents=True, exist_ok=True)
    a.output.write_text("".join(json.dumps(row, allow_nan=False) + "\n" for row in data))


if __name__ == "__main__":
    main()
