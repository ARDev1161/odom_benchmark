"""Score fixed Hexapod velocity predictions against separate simulator truth."""
import argparse
import json
from pathlib import Path

import numpy as np


def body_velocity(previous, center, following):
    dt = (following[0] - previous[0]) / 1e9
    world = (following[1] - previous[1]) / dt
    q = center[2]
    norm = np.linalg.norm(q)
    if not np.isfinite(norm) or not .99 <= norm <= 1.01:
        raise ValueError("invalid reference quaternion")
    q = q / norm
    v, w = q[:3], q[3]
    return world - 2 * w * np.cross(v, world) + 2 * np.cross(v, np.cross(v, world))


def metrics(pred, truth):
    d = np.asarray(pred) - np.asarray(truth)
    return {
        "rmse_xy_m_s": float(np.sqrt(np.mean(np.sum(d[:, :2]**2, axis=1)))),
        "rmse_xyz_m_s": float(np.sqrt(np.mean(np.sum(d**2, axis=1)))),
        "rmse_axis_m_s": np.sqrt(np.mean(d**2, axis=0)).tolist(),
        "bias_axis_m_s": np.mean(d, axis=0).tolist(),
        "p95_xy_m_s": float(np.quantile(np.linalg.norm(d[:, :2], axis=1), .95)),
    }


def score(output, reference, bounds):
    predictions = {r["stamp_ns"]: r for r in output}
    if len(predictions) != len(output) or any(r["frame"] != "base_link" for r in output):
        raise ValueError("invalid prediction frame or duplicate stamp")
    truth = []
    for row in reference:
        m = row["message"]
        if (m["header"]["frame_id"], m["child_frame_id"]) != ("odom_ground_truth", "base_footprint"):
            raise ValueError("unexpected reference frame")
        pose = m["pose"]["pose"]
        truth.append((row["stamp_ns"], np.array([pose["position"][k] for k in "xyz"]),
                      np.array([pose["orientation"][k] for k in "xyzw"])))
    if any(a[0] >= b[0] for a, b in zip(truth, truth[1:])):
        raise ValueError("invalid reference timestamps")
    report = {}
    for phase, (start, end) in bounds.items():
        centers = [(p, c, n) for p, c, n in zip(truth, truth[1:], truth[2:])
                   if start <= p[0] < c[0] < n[0] < end
                   and c[0] - p[0] == n[0] - c[0] == 20_000_000]
        paired = [(predictions[c[0]], body_velocity(p, c, n))
                  for p, c, n in centers if predictions.get(c[0], {}).get("velocity_m_s") is not None]
        d = {"reference_ticks": len(centers), "common_valid_ticks": len(paired),
             "coverage": len(paired) / len(centers) if centers else None,
             "joint_ticks": sum(predictions.get(c[0], {}).get("joint_age_ns") is not None
                                for _, c, _ in centers)}
        if paired:
            est, ref = zip(*paired)
            d["contact_fk"] = metrics([p["velocity_m_s"] for p in est], ref)
            d["worst_paired_joint_age_ms"] = max(p["joint_age_ns"] for p in est) / 1e6
            d["worst_paired_gyro_age_ms"] = max(p["gyro_age_ns"] for p in est) / 1e6
            d["zero_same_ticks"] = metrics(np.zeros_like(ref), ref)
        report[phase] = d
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("predictions", "truth", "capture_report", "report"):
        p.add_argument(name, type=Path)
    p.add_argument("--motion-phases", nargs="+", default=["forward", "turn"])
    a = p.parse_args()
    bounds = json.loads(a.capture_report.read_text())["phase_bounds_ns"]
    with a.predictions.open() as predictions, a.truth.open() as truth:
        report = score([json.loads(line) for line in predictions], [json.loads(line) for line in truth], bounds)
    a.report.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(json.dumps(report, allow_nan=False), flush=True)
    for phase in a.motion_phases:
        if report.get(phase, {}).get("common_valid_ticks", 0) < 20:
            raise ValueError(f"{phase}: too few common valid ticks")


if __name__ == "__main__":
    main()
