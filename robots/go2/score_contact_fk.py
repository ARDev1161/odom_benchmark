"""Score fixed Go2 contact FK predictions against separate simulator truth poses."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path

import numpy as np
from contact_fk import ARMS, LEGS, read


def body_velocity(previous, center, following):
    # Ground truth has pose, not twist. A 40 ms centered slope avoids
    # comparing the prediction to a reference shifted back by half a period.
    dt = (following["stamp_ns"] - previous["stamp_ns"]) / 1e9
    world = (np.asarray(following["xyz"]) - previous["xyz"]) / dt
    q = np.asarray(center["quat_xyzw"], dtype=float)
    norm = np.linalg.norm(q)
    if not np.isfinite(norm) or not 0.99 <= norm <= 1.01:
        raise ValueError("invalid reference quaternion")
    a, b, c, w = q / norm
    v = np.array([a, b, c])
    return world - 2 * w * np.cross(v, world) + 2 * np.cross(v, np.cross(v, world))


def errors(pred, ref):
    if not ref:
        return None
    d = np.asarray(pred) - np.asarray(ref)
    return dict(rmse_xy_m_s=float(np.sqrt(np.mean(np.sum(d[:, :2]**2, axis=1)))),
                rmse_xyz_m_s=float(np.sqrt(np.mean(np.sum(d**2, axis=1)))),
                rmse_axis_m_s=np.sqrt(np.mean(d**2, axis=0)).tolist(),
                bias_axis_m_s=np.mean(d, axis=0).tolist(),
                p95_xy_m_s=float(np.quantile(np.linalg.norm(d[:, :2], axis=1), .95)))


STRAIGHT = (("prewalk", 1, 2), ("walk", 2, 9), ("postwalk", 9, 10))
FIGURE_S = (("prewalk", 1, 2), ("entry", 2, 3.5), ("left", 3.5, 6),
            ("right", 6, 8.5), ("exit", 8.5, 9), ("postwalk", 9, 10))


def turn_evidence(truth, begin_ns, end_ns):
    poses = [r for r in truth if begin_ns <= r["stamp_ns"] < end_ns]
    yaw = []
    for r in poses:
        x, y, z, w = r["quat_xyzw"]
        yaw.append(math.atan2(2*(w*z + x*y), 1-2*(y*y + z*z)))
    return dict(
        poses=len(poses),
        yaw_delta_rad=sum(math.remainder(b-a, 2*math.pi) for a, b in zip(yaw, yaw[1:]))
        if len(yaw) > 1 else None,
        distance_xy_m=sum(math.dist(a["xyz"][:2], b["xyz"][:2]) for a, b in zip(poses, poses[1:])),
    )


def score(estimates, truth, start, windows=STRAIGHT):
    by_stamp = {r["stamp_ns"]: r for r in estimates}
    if len(by_stamp) != len(estimates):
        raise ValueError("duplicate predictions")
    if {r.get("frame", "odom") for r in truth} != {"odom"}:
        raise ValueError("unexpected reference frame")
    result = {}
    for phase, begin, end in windows:
        pairs = []
        for p, c, n in zip(truth, truth[1:], truth[2:]):
            t = c["stamp_ns"]
            if start + int(begin * 1e9) <= t < start + int(end * 1e9):
                if t - p["stamp_ns"] != 20_000_000 or n["stamp_ns"] - t != 20_000_000:
                    continue
                pairs.append((by_stamp.get(t, {}).get("candidates", {}), body_velocity(p, c, n)))
        if not pairs:
            continue
        common = [(pred, ref) for pred, ref in pairs if all(pred.get(k) is not None for k in ARMS)]
        refs = [r for _, r in common]
        report = {
            "reference_ticks": len(pairs),
            "joint_ticks": sum(bool(p) for p, _ in pairs),
            "common_ticks": len(common),
            "common": {"zero": errors([np.zeros(3)]*len(refs), refs),
                       **{k: errors([p[k] for p, _ in common], refs) for k in ARMS}},
            "available": {},
        }
        for arm in ARMS:
            valid = [(p[arm], r) for p, r in pairs if p.get(arm) is not None]
            report["available"][arm] = dict(
                ticks=len(valid), coverage=len(valid)/len(pairs),
                errors=errors([p for p, _ in valid], [r for _, r in valid]),
                zero_same_ticks=errors([np.zeros(3)]*len(valid), [r for _, r in valid]))
        result[phase] = report
    return result


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    for name in ("predictions", "truth", "capture_summary", "output"):
        cli.add_argument(name, type=Path)
    cli.add_argument("--figure-s", type=Path, metavar="SURFACE_JSON")
    a = cli.parse_args()
    estimates, truth = read(a.predictions), read(a.truth)
    capture = json.loads(a.capture_summary.read_text())
    start = capture["capture_start_stamp_ns"]
    if a.figure_s:
        surface = json.loads(a.figure_s.read_text())
        phases = score(estimates, truth, start, FIGURE_S)
        for phase, begin, end in FIGURE_S:
            phases.setdefault(phase, {}).update(
                turn_evidence(truth, start + int(begin*1e9), start + int(end*1e9)))
        left = phases["left"]["yaw_delta_rad"]
        right = phases["right"]["yaw_delta_rad"]
        observed_s = left is not None and left >= .12 and right is not None and right <= -.12
        paired = all(phases[p].get("common_ticks", 0) >= 20 for p in ("left", "right"))
        report = dict(surface=surface, reference=capture["figure_s"], phases=phases,
                      reference_observed_both_turns=observed_s, both_turns_have_common_ticks=paired,
                      slip_verified=False)
        payload = json.dumps(report, allow_nan=False)
        a.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
        print("GO2_TURN_FK", payload, flush=True)
        if surface["surface"] == "nominal" and not (
                capture["figure_s"]["passes_upright_check"] and observed_s and paired):
            raise ValueError("nominal reference did not establish upright, paired left/right turns")
        return
    phases = score(estimates, truth, start)
    walk = phases.get("walk", {})
    if walk.get("common_ticks", 0) < 20:
        raise ValueError("not enough paired data to compare hypotheses")
    walk_est = [r for r in estimates if start + 2e9 <= r["stamp_ns"] < start + 9e9]
    result = {
        "stage": "offline sim-positive-contact-conditioned foot-center audit",
        "prediction_frame": "base_link",
        "prediction_walk_status": dict(Counter(r["status"] for r in walk_est)),
        "walk_support_age_ns_per_foot": {
            leg: {str(age): count for age, count in Counter(r["foot_age_ns"][leg] for r in walk_est).items()}
            for leg in LEGS
        },
        "reference_body_velocity": "exact timestamp; centered 40 ms pose slope rotated by reference quaternion",
        "phases": phases,
    }
    a.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print("GO2_CONTACT_FK", json.dumps(result, allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
