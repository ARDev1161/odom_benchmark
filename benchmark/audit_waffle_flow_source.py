"""Evaluate Waffle optical-flow errors from a digest-pinned Actions artifact.

Standalone scorer; never generates filter inputs. Durations are frame windows,
not wall-clock latency. The truth reference is the camera origin, not base_link.
"""
import argparse
from bisect import bisect_left
from collections import defaultdict
import hashlib
from io import BytesIO
import json
from math import atan2, cos, fsum, sin, sqrt
from pathlib import Path
from statistics import mean, median
from zipfile import ZipFile


def yaw(q):
    x, y, z, w = q
    return atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def wrap(a):
    return atan2(sin(a), cos(a))


def pose_at(poses, stamps, t):
    i = bisect_left(stamps, t)
    if i < len(stamps) and stamps[i] == t:
        return poses[i]
    if i == 0 or i == len(stamps) or stamps[i] - stamps[i-1] > 100_000_000:
        return None
    l, r = poses[i-1], poses[i]
    f = (t - stamps[i-1]) / (stamps[i] - stamps[i-1])
    # Interpolate shortest planar yaw, not a full 3D pose.
    return (l[0] + f * (r[0] - l[0]), l[1] + f * (r[1] - l[1]), l[2] + f * wrap(r[2] - l[2]))


def velocity(a, b, dt, offset=0.17):
    ax, ay, ah = a
    bx, by, bh = b
    dh = wrap(bh - ah)
    h = ah + dh / 2
    dx = bx - ax + offset * (cos(bh) - cos(ah))
    dy = by - ay + offset * (sin(bh) - sin(ah))
    return ((cos(h) * dx + sin(h) * dy) / dt,
            (-sin(h) * dx + cos(h) * dy) / dt, dh / dt)


def summarize(rows):
    return dict(count=len(rows),
                bias_xy_yaw=[mean(r[i] for r in rows) for i in range(3)],
                rmse_xy_yaw=[sqrt(mean(r[i] ** 2 for r in rows)) for i in range(3)],
                median_inliers=median(r[3] for r in rows),
                median_residual_px=median(r[4] for r in rows),
                median_pair_ms=1000 * median(r[5] for r in rows),
                sum_signed_forward_increment_m=fsum(r[0] * r[5] for r in rows))


def audit(base, candidate, truth):
    def keys(rows):
        return [(r["start_ns"], r["stamp_ns"]) for r in rows]
    pair_keys = keys(base)
    if not pair_keys or len(set(pair_keys)) != len(pair_keys) or pair_keys != keys(candidate):
        raise ValueError("camera pairs must match exactly and be unique")
    if any(start >= end for start, end in pair_keys):
        raise ValueError("nonpositive frame interval")
    if any(a[1] > b[0] for a, b in zip(pair_keys, pair_keys[1:])):
        raise ValueError("frame intervals must be ordered and disjoint")
    stamps = [r["stamp_ns"] for r in truth]
    if len(stamps) < 2 or any(a >= b for a, b in zip(stamps, stamps[1:])):
        raise ValueError("truth must have a strictly increasing clock")
    poses = [(*r["xyz"][:2], yaw(r["quat_xyzw"])) for r in truth]
    groups = defaultdict(list)
    coverage = defaultdict(int)
    for old, new in zip(base, candidate):
        common = old["reason"] == "ok"
        if common and any(new.get(k) != old[k] for k in ("reason", "vx", "vy", "wz")):
            raise ValueError("retry lost or changed a previously accepted observation")
        if new["reason"] != "ok":
            continue
        cohort = "common" if common else "recovered"
        coverage[cohort + "_accepted"] += 1
        t0, t1 = new["start_ns"], new["stamp_ns"]
        a, b = (pose_at(poses, stamps, t) for t in (t0, t1))
        if a is None or b is None:
            coverage[cohort + "_unmatched"] += 1
            continue
        dt = (t1 - t0) * 1e-9
        vx, vy, wz = velocity(a, b, dt)
        moving = "low_forward_speed" if abs(vx) < .05 else ("turn" if abs(wz) >= .2 else "straight")
        entry = (new["vx"] - vx, new["vy"] - vy, new["wz"] - wz,
                 new["inliers"], new["residual_px"], dt)
        groups[cohort].append(entry)
        groups[cohort + "/" + moving].append(entry)
        if not common:
            groups[cohort + "/reason=" + old["reason"]].append(entry)
    return dict(pairs=len(pair_keys), coverage=dict(coverage),
                groups={name: summarize(rows) for name, rows in sorted(groups.items())})


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("artifact", type=Path)
    p.add_argument("sha256")
    args = p.parse_args()
    data = args.artifact.read_bytes()
    if hashlib.sha256(data).hexdigest() != args.sha256.lower():
        raise ValueError("artifact digest mismatch")
    with ZipFile(BytesIO(data)) as z:
        def read(name):
            return [json.loads(row) for row in z.read(name).splitlines() if row.strip()]
        result = audit(read("result/baseline/raw.flow.jsonl"),
                       read("result/candidate/raw.flow.jsonl"),
                       read("flow-output/truth.jsonl"))
        route = json.loads(z.read("result/route-result.json"))
    result.update(world=route["world"], route=route["route"], sha256=args.sha256.lower())
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
