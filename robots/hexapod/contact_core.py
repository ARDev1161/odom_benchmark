"""Offline pinned Hexapod contact-FK + real libodom planar replay."""
import argparse
import csv
import hashlib
import itertools
import json
import math
from pathlib import Path
import subprocess
from zipfile import ZipFile

from contact_trajectory import ARTIFACTS, CAPTURE_SHA, PHASES, RUN_ID, STEP
from contact_trajectory import index, read_archive, reference, rotate

CORE_SHA = "db342075f18622782e7d81c15d06bf6eef229229"
BACKENDS = ("mherb.ekf", "mherb.ukf")
FIELDS = ("stamp_ns", "source", "model", "start_ns", "vx", "vy", "wz")


def build_events(predictions, bounds, gyro=None):
    start, end = bounds
    grid = range((start + STEP - 1) // STEP * STEP, end, STEP)
    if gyro is None:
        gyro = {t: row["gyro_z_rad_s"] for t, row in predictions.items()
                if row["gyro_z_rad_s"] is not None}
    events = [(t, "imu", "gyro_z", 0, "", "", w) for t, w in gyro.items()
              if start <= t < end]
    for t in grid:
        row = predictions.get(t)
        if row is not None and row["velocity_m_s"] is not None:
            x, y, _ = row["velocity_m_s"]
            events.append((t, "contact", "contact_fk_xy", 0, x, y, ""))
        events.append((t, "clock", "clock", 0, "", "", ""))
    priority = {"imu": 0, "contact": 1, "clock": 2}
    return iter(sorted(events, key=lambda row: (row[0], priority[row[1]])))


def native_gyro(rows):
    last = 0
    for row in rows:
        t, message = row["stamp_ns"], row["message"]
        header = message["header"]
        if (type(t) is not int or t <= last or header["frame_id"] != "base_link"
                or t != header["stamp"]["sec"] * 10**9 + header["stamp"]["nanosec"]):
            raise ValueError("IMU timestamp or frame")
        w = message["angular_velocity"]["z"]
        if not math.isfinite(w):
            raise ValueError("nonfinite IMU z")
        last = t
        yield t, w


def planar_pose(row):
    x, y, z, w = row["quat_xyzw"]
    return (*row["xyz"][:2], math.atan2(2. * (w*z + x*y), 1. - 2. * (y*y + z*z)))


def relative(pose, anchor):
    return rotate(pose[0] - anchor[0], pose[1] - anchor[1], -anchor[2])


def summarize(clock, gyro, contact, truth):
    gyro_valid = sum(gyro[t]["valid"] for t in clock)
    contact_valid = sum(contact[t]["valid"] for t in clock)
    if gyro_valid:
        raise ValueError("gyro-only core unexpectedly reports full planar validity")
    if any(gyro[t]["vy_observed"] for t in clock):
        raise ValueError("gyro-only core unexpectedly reports physical vy")
    longest = max((len(list(g)) for valid, g in itertools.groupby(clock, lambda t: contact[t]["valid"])
                   if not valid), default=0)
    ss_fk = ss_zero = ss_yaw = 0.
    n = 0
    segments = []
    for valid, group in itertools.groupby(clock, lambda t: contact[t]["valid"]):
        span = list(group)
        if not valid or len(span) < 2 or not all(t in truth for t in span):
            continue
        ref0, est0 = truth[span[0]], planar_pose(contact[span[0]])
        for t in span[1:]:
            est = planar_pose(contact[t])
            ref = relative(truth[t], ref0)
            fk_error = math.dist(relative(est, est0), ref)
            zero_error = math.hypot(*ref)
            yaw_error = abs(math.remainder((est[2] - est0[2]) - (truth[t][2] - ref0[2]), 2 * math.pi))
            ss_fk += fk_error ** 2
            ss_zero += zero_error ** 2
            ss_yaw += yaw_error ** 2
        n += len(span) - 1
        segments.append({"start_ns": span[0], "end_ns": span[-1], "intervals": len(span)-1,
                         "fk_end_error_m": fk_error, "zero_end_error_m": zero_error,
                         "fk_abs_end_yaw_error_rad": yaw_error})
    return {
        "ticks": len(clock), "gyro_only_valid_ticks": gyro_valid, "contact_valid_ticks": contact_valid,
        "contact_trajectory_gap_ticks": sum(contact[t]["trajectory_gap"] for t in clock),
        "longest_contact_invalid_gap_ns": longest * STEP,
        "paired_valid_core_ticks": 0, "gyro_only_ate_m": None,
        "zero_common_scored_intervals": n,
        "zero_ate_m": math.sqrt(ss_zero / n) if n else None,
        "contact_ate_m": math.sqrt(ss_fk / n) if n else None,
        "contact_yaw_rmse_rad": math.sqrt(ss_yaw / n) if n else None,
        "segments": segments,
    }


def replay(exe, source, mask, backend, prefix, clock):
    path, report = (prefix.with_suffix(ext) for ext in (".jsonl", ".json"))
    result = subprocess.run([exe, source, mask, backend, "ungated", path, report],
                            capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError(f"core replay {mask} {backend} failed: {result.stderr.strip()}")
    rows = {r["stamp_ns"]: r for r in map(json.loads, path.read_text().splitlines())}
    if list(rows) != clock:
        raise ValueError("core replay changed the clock")
    stats = json.loads(report.read_text())["sources"]
    if any(s["attempted"] != s["accepted"] for s in stats.values()):
        raise ValueError(f"unexpected core rejection: {mask} {backend}: {stats}")
    if mask == "imu,contact" and any(r["valid"] and not all(
            r[f"{axis}_observed"] for axis in ("vx", "vy", "wz")) for r in rows.values()):
        raise ValueError("valid contact row without all explicitly supported physical axes")
    return rows, stats


def study(path, surface, exe, out):
    audit = read_archive(path, surface)  # Includes independent sensor-only FK reproduction.
    with ZipFile(path) as archive:
        p = index(list(map(json.loads, archive.read("predictions.jsonl").splitlines())), prediction=True)
        g = dict(native_gyro(map(json.loads, archive.read("imu.jsonl").splitlines())))
        bounds = json.loads(archive.read("report.json"))["phase_bounds_ns"]
    result = {"artifact_id": audit["artifact_id"], "zip_sha256": audit["zip_sha256"],
              "verified_fk_rows": audit["verified_prediction_rows"], "phases": {}}
    completed = {}
    for phase in PHASES:
        events = list(build_events(p, bounds[phase], g))
        clock = [row[0] for row in events if row[1] == "clock"]
        root = out / surface / phase
        root.mkdir(parents=True, exist_ok=True)
        source = root / "events.csv"
        with source.open("w", newline="") as f:
            writer = csv.writer(f, lineterminator="\n")
            writer.writerow(FIELDS)
            writer.writerows(events)
        digest = hashlib.sha256(source.read_bytes()).hexdigest()
        result["phases"][phase] = {"events_sha256": digest, "backends": {}}
        for backend in BACKENDS:
            b = root / backend
            b.mkdir(exist_ok=True)
            gyro, gs = replay(exe, source, "imu", backend, b / "gyro", clock)
            contact, cs = replay(exe, source, "imu,contact", backend, b / "contact", clock)
            if gs["imu"] != cs["imu"]:
                raise ValueError("IMU admission differs between arms")
            completed[phase, backend] = clock, gyro, contact, cs
    # Reference is never serialized into replay events, used as a heading/covariance input,
    # or sent to the C++ runner. This read is solely for separate scoring.
    with ZipFile(path) as archive:
        truth = {t: reference(r) for t, r in index(
            list(map(json.loads, archive.read("truth.jsonl").splitlines()))).items()}
    for (phase, backend), (clock, gyro, contact, stats) in completed.items():
        report = summarize(clock, gyro, contact, truth)
        if not report["contact_valid_ticks"] or not report["zero_common_scored_intervals"]:
            raise ValueError("contact FK was accepted but never produced scored valid planar output")
        report["accepted_sources"] = {key: value["accepted"] for key, value in stats.items()}
        result["phases"][phase]["backends"][backend] = report
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("exe", type=Path)
    p.add_argument("nominal", type=Path)
    p.add_argument("low_mu", type=Path)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    report = {"core_commit": CORE_SHA, "capture_commit": CAPTURE_SHA, "capture_run": RUN_ID,
              "scope": "simulation, planar local pose, uncalibrated pilot",
              "surfaces": {s: study(getattr(args, s), s, args.exe.resolve(), args.output) for s in ARTIFACTS}}
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
