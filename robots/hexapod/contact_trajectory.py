"""Diagnostic Hexapod planar dead reckoning; not a fusion or pose producer."""
import argparse
import hashlib
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path
from zipfile import ZipFile

STEP = 20_000_000
PHASES = ("reverse", "clockwise_arc")
CAPTURE_SHA = "0dee0034c6dede446d806b3fc8a9286397fbf4f6"
RUN_ID = 48675600818
ARTIFACTS = {
    "nominal": (16468418716, "885fcb57af4451566240064c19b0d64599e874bbb67b3a6871ef9503ffc7095c"),
    "low_mu": (16468039550, "33968fd0104c06afc6819fc3145d2da9f06e45b746bebd7d92479db94aaf894d"),
}


def rotate(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return c * x - s * y, s * x + c * y


def integrate(rows, *, zero=False):
    """No truth input. Each adjacent measured span uses trapezoidal integration."""
    x = y = yaw = 0.
    states = [(x, y, yaw)]
    for a, b in zip(rows, rows[1:]):
        if b["stamp_ns"] - a["stamp_ns"] != STEP:
            raise ValueError("cannot integrate a timestamp gap")
        dt = STEP / 1e9
        next_yaw = yaw + dt * (a["gyro_z_rad_s"] + b["gyro_z_rad_s"]) / 2
        if not zero:
            ax, ay = rotate(*a["velocity_m_s"][:2], yaw)
            bx, by = rotate(*b["velocity_m_s"][:2], next_yaw)
            x += dt * (ax + bx) / 2
            y += dt * (ay + by) / 2
        yaw = next_yaw
        states.append((x, y, yaw))
    return states


def index(rows, *, prediction=False):
    result = {}
    previous = 0
    for row in rows:
        stamp = row["stamp_ns"]
        if type(stamp) is not int or stamp <= previous or stamp % STEP:
            raise ValueError("expected strict positive 50 Hz grid timestamps")
        previous = stamp
        if prediction:
            gyro, velocity = row["gyro_z_rad_s"], row["velocity_m_s"]
            if (row["frame"] != "base_link" or (gyro is not None and not math.isfinite(gyro))
                    or (velocity is not None and
                        (gyro is None or len(velocity) != 3 or not all(map(math.isfinite, velocity))))):
                raise ValueError("invalid body-frame prediction row")
        result[stamp] = row
    return result


def reference(row):
    m = row["message"]
    if (m["header"]["frame_id"], m["child_frame_id"]) != ("odom_ground_truth", "base_footprint"):
        raise ValueError("unexpected truth frame")
    pose = m["pose"]["pose"]
    xy = tuple(pose["position"][k] for k in "xy")
    q = [pose["orientation"][k] for k in "xyzw"]
    norm = math.hypot(*q)
    if not all(map(math.isfinite, xy)) or not .99 <= norm <= 1.01:
        raise ValueError("invalid truth pose")
    x, y, z, w = (component / norm for component in q)
    return (*xy, math.atan2(2 * (w * z + x * y), 1 - 2 * (y*y + z*z)))


def evaluate(pred_rows, truth_rows, bounds):
    predictions = index(pred_rows, prediction=True)
    refs = {t: reference(row) for t, row in index(truth_rows).items()}
    start, end = bounds
    if type(start) is not int or type(end) is not int or not 0 < start < end:
        raise ValueError("invalid phase boundaries")
    grid = range((start + STEP - 1) // STEP * STEP, end, STEP)
    windows, current = [], []
    baseline_intervals = 0
    last_gyro = False
    for t in grid:
        p = predictions.get(t)
        gyro = p is not None and p["gyro_z_rad_s"] is not None
        baseline_intervals += last_gyro and gyro
        last_gyro = gyro
        if gyro and p["velocity_m_s"] is not None:
            current.append(p)
        else:
            windows.append(current)
            current = []
    windows.append(current)
    windows = [rows for rows in windows if len(rows) > 1]
    available = sum(len(rows) - 1 for rows in windows)
    sums = [0., 0.]
    segments = []
    paired = 0
    for rows in windows:
        stamps = [p["stamp_ns"] for p in rows]
        fk, zero = integrate(rows), integrate(rows, zero=True)
        if not all(t in refs for t in stamps):
            continue  # Evaluation exclusion only: truth does not split or initialize the integrator.
        ax, ay, heading = refs[stamps[0]]
        for i, t in enumerate(stamps[1:], 1):
            tx, ty, _ = refs[t]
            ref = rotate(tx - ax, ty - ay, -heading)
            errors = [math.dist(fk[i][:2], ref), math.dist(zero[i][:2], ref)]
            for j, error in enumerate(errors):
                sums[j] += error ** 2
        paired += len(stamps) - 1
        segments.append({
            "start_ns": stamps[0], "end_ns": stamps[-1], "intervals": len(stamps) - 1,
            "truth_end_xy_m": ref, "contact_fk_end_xy_m": fk[-1][:2],
            "contact_fk_end_error_m": errors[0], "zero_end_error_m": errors[1],
            "shared_abs_end_yaw_error_rad": abs(math.remainder(
                fk[-1][2] - (refs[stamps[-1]][2] - heading), 2 * math.pi)),
        })
    possible = max(0, len(grid) - 1)
    return {"possible_intervals": possible, "baseline_available_intervals": baseline_intervals,
            "fk_available_intervals": available, "paired_intervals": paired,
            "paired_coverage": paired / possible if possible else None,
            "contact_fk_ate_m": math.sqrt(sums[0] / paired) if paired else None,
            "zero_ate_m": math.sqrt(sums[1] / paired) if paired else None,
            "segments": segments}


def read_archive(path, surface, *, score_reference=True):
    artifact, expected = ARTIFACTS[surface]
    with path.open("rb") as f:
        digest = hashlib.file_digest(f, "sha256").hexdigest()
    if digest != expected:
        raise ValueError(f"{surface}: ZIP digest mismatch")
    with ZipFile(path) as z, tempfile.TemporaryDirectory() as temp:
        temp = Path(temp)
        # Only measured inputs are supplied to the estimator subprocess.
        inputs = ("model.urdf", "joints.jsonl", "imu.jsonl", "contacts.jsonl")
        for name in inputs:
            (temp / name).write_bytes(z.read(name))
        output = temp / "predictions.jsonl"
        subprocess.run([sys.executable, str(Path(__file__).with_name("contact_fk.py")),
                        *(str(temp / name) for name in inputs), str(output)], check=True)
        predictions = list(map(json.loads, z.read("predictions.jsonl").splitlines()))
        local = list(map(json.loads, output.read_text().splitlines()))
        if len(predictions) != len(local):
            raise ValueError("FK replay changed row count")
        largest_diff = 0.
        for source, reproduced in zip(predictions, local):
            source_v = source["velocity_m_s"]
            reproduced_v = reproduced.pop("velocity_m_s")
            if ({k: v for k, v in source.items() if k != "velocity_m_s"} != reproduced
                    or (source_v is None) != (reproduced_v is None)):
                raise ValueError("FK replay changed timestamp, metadata, or availability")
            if source_v is not None:
                if len(source_v) != 3 or len(reproduced_v) != 3:
                    raise ValueError("FK replay changed velocity dimensions")
                largest_diff = max(largest_diff, *(abs(a - b) for a, b in zip(source_v, reproduced_v)))
        if largest_diff > 1e-12:
            raise ValueError("FK replay differs from exact CI artifact")
        ref = (list(map(json.loads, z.read("truth.jsonl").splitlines()))
               if score_reference else None)
        capture = json.loads(z.read("report.json"))
        if capture["route"] != "holdout" or capture["errors"]:
            raise ValueError("expected accepted holdout capture")
    return {"artifact_id": artifact, "zip_sha256": digest, "verified_prediction_rows": len(local),
            "max_fk_replay_abs_delta_m_s": largest_diff,
            "phases": {p: evaluate(predictions, ref, capture["phase_bounds_ns"][p])
                       for p in PHASES} if ref is not None else {}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("nominal_zip", type=Path)
    parser.add_argument("low_mu_zip", type=Path)
    args = parser.parse_args()
    report = {"capture_commit": CAPTURE_SHA, "workflow_run_id": RUN_ID,
              "nominal": read_archive(args.nominal_zip, "nominal"),
              "low_mu": read_archive(args.low_mu_zip, "low_mu")}
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
