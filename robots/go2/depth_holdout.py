"""Score the frozen #152 D455-only estimator on an independent Go2 capture."""
import argparse
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from depth_registration import evaluate, paired_fit, unproject


def measured_excitation(xyz, rot):
    step = np.diff(xyz, axis=0)
    lateral = rot[:-1].inv().apply(step)[:, 1]
    axis = rot.apply(np.tile([1., 0., 0.], (len(xyz), 1)))
    heading = np.rad2deg(np.unwrap(np.arctan2(axis[:, 1], axis[:, 0])))
    turns = np.diff(heading)
    return {
        "world_xy_path_m": float(np.linalg.norm(step[:, :2], axis=1).sum()),
        "body_lateral_path_m": float(abs(lateral).sum()),
        "body_lateral_positive_m": float(lateral[lateral > 0].sum()),
        "body_lateral_negative_m": float(-lateral[lateral < 0].sum()),
        "body_lateral_net_m": float(lateral.sum()),
        "heading_left_deg": float(turns[turns > 0].sum()),
        "heading_right_deg": float(-turns[turns < 0].sum()),
        "heading_net_deg": float(heading[-1] - heading[0]),
        "min_height_m": float(xyz[:, 2].min()),
        "min_up_z": float(rot.as_matrix()[:, 2, 2].min()),
    }


def run(capture):
    probe = capture / "d455-depth.npz"
    truth_path = capture / "truth.jsonl"
    window_path = capture / "depth-window.json"
    raw = probe.read_bytes()
    with np.load(BytesIO(raw), allow_pickle=False) as depth:
        stamps = depth["stamp_ns"]
        if len(stamps) < 60 or np.any(np.diff(stamps) <= 0):
            raise ValueError("insufficient or nonmonotonic rendered depth")
        clouds = [unproject(frame, depth["K_full"], int(depth["sampling_stride"]))
                  for frame in depth["depth_m"]]
    # Freeze every pair before even opening the reference or command window.
    fits = [paired_fit(a, b, diagnostics=True) for a, b in zip(clouds[:-1], clouds[1:])]
    truth_raw = truth_path.read_bytes()
    truth = [json.loads(line) for line in truth_raw.splitlines()]
    timing = np.array([r["stamp_ns"] for r in truth], dtype=np.int64)
    if (len(timing) < 2 or (np.diff(timing) <= 0).any() or
            (np.diff(timing[(timing >= stamps[0] - 250_000_000) &
                            (timing <= stamps[-1] + 250_000_000)]) > 250_000_000).any()):
        raise ValueError("nonmonotonic or gapped evaluator reference")
    score = evaluate(stamps, fits, truth)  # checks reference bracketing
    origin = timing[0]
    ref, query = (timing - origin) / 1e9, (stamps - origin) / 1e9
    xyz = np.array([r["xyz"] for r in truth])
    if not np.isfinite(xyz).all():
        raise ValueError("nonfinite evaluator reference")
    pos = np.column_stack([np.interp(query, ref, p) for p in xyz.T])
    rot = Slerp(ref, Rotation.from_quat([r["quat_xyzw"] for r in truth]))(query)
    start = json.loads(window_path.read_bytes())["capture_start_stamp_ns"]
    rel = (stamps - start) / 1e9
    motion = measured_excitation(pos, rot)
    phases = {}
    for name, lo, hi in (("strafe_left", 2, 3.75), ("turn_left", 3.75, 5.25),
                         ("strafe_right", 5.25, 7), ("turn_right", 7, 9)):
        chosen = (rel >= lo) & (rel < hi)
        if chosen.sum() < 5:
            raise ValueError("too few observations in " + name)
        phases[name] = measured_excitation(pos[chosen], rot[chosen])
    admitted = np.array([v for _, _, v, _ in fits])
    planar = np.all(admitted[:, [0, 1, 5]], axis=1)
    # Shared planar errors on exactly those pairs admitting all three axes.
    predicted = np.array([np.r_[t, r.as_rotvec()] for t, r, _, _ in fits])
    actual = np.column_stack((rot[:-1].inv().apply(np.diff(pos, axis=0)),
                              (rot[:-1].inv() * rot[1:]).as_rotvec()))
    planar_errors = {}
    for i, name, scale in ((0, "x_cm", 100.), (1, "y_cm", 100.),
                           (5, "yaw_deg", 180. / np.pi)):
        planar_errors[name] = (
            dict(rmse=float(scale * np.sqrt(np.mean((predicted[planar, i] -
                                                    actual[planar, i]) ** 2))),
                 zero_rmse=float(scale * np.sqrt(np.mean(actual[planar, i] ** 2))))
            if planar.any() else None)
    # Capture gates fixed before looking at rendered data; not ICP gates.
    qualifies = (motion["world_xy_path_m"] >= .25 and motion["min_height_m"] >= .13 and
                 motion["min_up_z"] >= .6 and
                 phases["strafe_left"]["body_lateral_net_m"] >= .05 and
                 phases["strafe_right"]["body_lateral_net_m"] <= -.05 and
                 phases["turn_left"]["heading_net_deg"] >= 8. and
                 phases["turn_right"]["heading_net_deg"] <= -8.)
    return dict(depth_sha256=sha256(raw).hexdigest(),
                truth_sha256=sha256(truth_raw).hexdigest(),
                window_sha256=sha256(window_path.read_bytes()).hexdigest(),
                measured_holdout_qualifies=bool(qualifies), motion=motion, phases=phases,
                planar_common_errors=planar_errors, **score)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    args = parser.parse_args()
    report = run(args.capture)
    print(json.dumps(report, indent=2, allow_nan=False), flush=True)
    if not report["measured_holdout_qualifies"]:
        raise SystemExit("actual body motion failed predeclared holdout capture gates")
