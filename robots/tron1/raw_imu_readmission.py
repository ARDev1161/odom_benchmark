"""Measure incremental IMU information on digest-pinned TRON1 #121 replays."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import zipfile

from wheel_kinematics import cross

DT_NS = 2_000_000
IMU_LAG = 10
CASES = (
    ("nominal", "f40a01aa1f0eeea91f0be57bee2da2ef70be128737e0617f1efa919d6c62a409"),
    ("left_unloaded", "daa3505256fce1eecb347d246985dc408d68979431f8ab259b7f91a2c5583c01"),
    ("both_low_traction", "c9e74921c2e205313bfb09a9e7308ef0a5fc1b4d5e158a91870d2dc3e547036f"),
)
WINDOWS = ((3500, 4000), (4000, 4250), (4250, 5000))
MODES = ("wheel_dwell", "accel", "gyro", "either", "old_longitudinal")


def vector_deltas(sensor_rows):
    out = []
    for i, m in enumerate(sensor_rows):
        if set(m) != {"stamp_ns", "q", "dq", "gyro", "accel"} or m["stamp_ns"] != i * DT_NS:
            raise ValueError("invalid measured input fields or clock")
        vectors = [m["accel"], m["gyro"]]
        if not all(len(v) == 3 and all(map(math.isfinite, v)) for v in vectors):
            raise ValueError("invalid raw vectors")
        d = None
        if i >= IMU_LAG:
            old = sensor_rows[i - IMU_LAG]
            d = tuple(math.dist(m[k], old[k]) for k in ("accel", "gyro"))
        out.append(d)
    return out


def nominal_threshold(values):
    values = sorted(values)
    return values[(995 * len(values) + 999) // 1000 - 1]


def archive_rows(path, digest, names):
    if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
        raise ValueError(f"wrong archive digest: {path}")
    result = {}
    with zipfile.ZipFile(path) as z:
        for name in names:
            with z.open(name + ".jsonl") as f:
                rows = list(map(json.loads, f))
                if len(rows) != 6000 or any(row["stamp_ns"] != i * DT_NS for i, row in enumerate(rows)):
                    raise ValueError(f"unexpected clock in {name}")
                result[name] = rows
    return result


def gates(measured, thresholds):
    deltas = vector_deltas(measured["sensors"])
    since = None
    out = []
    for i, (w, d, old) in enumerate(zip(measured["wheel_kinematics"], deltas,
                                        measured["imu_delta"], strict=True)):
        now = i * DT_NS
        sensor_ok = w["articulated_xyz_m_s"] is not None and w["left_right_delta_m_s"] <= .15
        since = (now if since is None else since) if sensor_ok else None
        dwell = since is not None and now - since >= 20_000_000
        if dwell and d is None:
            raise ValueError("expected 20ms contiguous vectors before first dwell")
        a = d is not None and d[0] > thresholds[0]
        g = d is not None and d[1] > thresholds[1]
        out.append((dwell, dwell and not a, dwell and not g, dwell and not (a or g),
                    dwell and old["alarm"] is not True))
    return out


def world_to_body(q, v):
    u = [-x for x in q[1:]]
    c = cross(u, v)
    return [x + 2 * (q[0] * y + z) for x, y, z in zip(v, c, cross(u, c))]


def score_window(lo, hi, decisions, wheels, truth, contacts):
    rows = []
    for i in range(lo // 2, hi // 2):
        t, s, w = truth[i], contacts[i], wheels[i]
        supports = s["left"], s["right"]
        dual = all(x is not None and x["normal_load_n"] > 0 for x in supports)
        low_slip = dual and max(x["max_slip_m_s"] for x in supports) < .08
        v = [(p - q) / .004 for p, q in zip(truth[i+1]["position"], truth[i-1]["position"])]
        vx, vy, _ = world_to_body(t["quat_wxyz"], v)
        est = w["articulated_xyz_m_s"]
        safe = low_slip and est is not None and math.hypot(est[0]-vx, est[1]-vy) <= .08
        rows.append((2*i-lo, dual, low_slip, safe, decisions[i]))
    report = {}
    for j, mode in enumerate(MODES):
        accepted = [r for r in rows if r[4][j]]
        report[mode] = dict(admitted=len(accepted),
                            off_support=sum(not r[1] for r in accepted),
                            supported_slip=sum(r[1] and not r[2] for r in accepted),
                            safe_withheld=sum(r[3] and not r[4][j] for r in rows),
                            first_safe_ms=next((r[0] for r in accepted if r[3]), None))
    return report


def replay(root):
    names = ("sensors", "wheel_kinematics", "imu_delta")
    path = root / "nominal.zip"
    nominal = archive_rows(path, CASES[0][1], ("sensors",))
    calibration = vector_deltas(nominal["sensors"])[500:1750]
    thresholds = [nominal_threshold(v[col] for v in calibration) for col in range(2)]
    out = dict(calibration_nominal_ms=[1000, 3500], thresholds=thresholds, cases={})
    for case, digest in CASES:
        path = root / (case + ".zip")
        measured = archive_rows(path, digest, names)
        decisions = gates(measured, thresholds)
        evaluation = archive_rows(path, digest, ("truth", "wheel_support_eval"))
        out["cases"][case] = {
            f"{lo}:{hi}": score_window(lo, hi, decisions, measured["wheel_kinematics"],
                                       evaluation["truth"], evaluation["wheel_support_eval"])
            for lo, hi in WINDOWS
        }
    return out


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("archives", type=Path)
    print(json.dumps(replay(p.parse_args().archives), indent=2, allow_nan=False))
