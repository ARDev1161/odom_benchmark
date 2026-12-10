"""Independently normalize Go2 IMU input and evaluate a pinned A/B recording."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics

from evaluator import errors, evaluate, interpolate, load, validate

ARTIFACT = 16196652298
IMU_SHA256 = "7def33fafeec9c0115eaf34da0aeb7d302dfbdab35f7d93308e6074f105802a8"
TRUTH_SHA256 = "ff89315bd714a4c1265495254798146a824946a62a224b7b976fffdea4f73f97"


def checked(path, digest):
    if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
        raise ValueError(f"unexpected recording file: {path}")
    return load(path)


def write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2) + "\n")


def stationary_blocks(rows, joints):
    # Capture commands zero Twist for at least the first two simulation
    # seconds. Use only a fixed pre-motion half-second, not an error-tuned
    # window, and only infer initial tilt; the replay keeps raw IMU samples.
    t0 = rows[0]["stamp_ns"] + 500_000_000
    t1 = t0 + 500_000_000
    selected = [r for r in rows if t0 <= r["stamp_ns"] < t1]
    observed = [r for r in joints if t0 <= r["stamp_ns"] < t1]

    def cover(samples, min_count, max_gap):
        stamps = [r["stamp_ns"] for r in samples]
        return (len(stamps) >= min_count and stamps[0] - t0 <= max_gap
                and t1 - stamps[-1] <= max_gap
                and all(0 < b-a <= max_gap for a,b in zip(stamps, stamps[1:])))

    names = {f"{leg}_{joint}_joint" for leg in ("lf", "rf", "lh", "rh")
             for joint in ("hip", "upper_leg", "lower_leg")}
    if not cover(selected, 40, 20_000_000) or not cover(observed, 90, 15_000_000):
        raise ValueError("incomplete initial stationary evidence")
    if any(set(r["position"]) != names or
           not all(math.isfinite(x) for x in r["position"].values()) for r in observed):
        raise ValueError("missing or invalid stationary joint evidence")
    max_joint_span = max(max(r["position"][k] for r in observed) -
                         min(r["position"][k] for r in observed) for k in names)
    max_gyro = max(math.hypot(*r["gyro"]) for r in selected)
    if max_joint_span >= 0.01 or max_gyro >= 0.04:
        raise ValueError("initial joint or gyro evidence indicates motion")

    vectors = []
    for i in range(5):
        lo = t0 + i * 100_000_000
        block = [r for r in selected if lo <= r["stamp_ns"] < lo + 100_000_000]
        if len(block) < 8:
            raise ValueError("incomplete stationary gravity block")
        vectors.append([statistics.mean(r["accel"][k] for r in block) for k in range(3)])
    norms = [math.hypot(*v) for v in vectors]
    if any(abs(x - 9.8) >= 0.35 for x in norms):
        raise ValueError("initial block-mean gravity outside stationary bounds")
    # Reject a change in mean horizontal acceleration that a norm alone
    # would miss; this is an evidence check, not a motion correction.
    mean = [statistics.mean(v[k] for v in vectors) for k in range(3)]
    deviation = max(math.dist(v, mean) for v in vectors)
    if deviation >= 0.35:
        raise ValueError("initial gravity vector changes across blocks")
    return selected, dict(gate="joint+gyro+five-100ms-gravity-blocks",
                          start_ns=t0, end_exclusive_ns=t1,
                          imu_samples=len(selected), joint_samples=len(observed),
                          max_joint_span_rad=max_joint_span, max_gyro_rad_s=max_gyro,
                          gravity_block_norm_m_s2=norms,
                          max_block_deviation_m_s2=deviation)


def prepare(imu_path, out, imu_sha=IMU_SHA256, artifact=ARTIFACT, joints_path=None, joints_sha=None):
    # No truth path is accepted by the producer.
    rows = checked(imu_path, imu_sha)
    if any(row["frame"] != "imu_link" or
           len(row["accel"]) != 3 or len(row["gyro"]) != 3 or
           not all(math.isfinite(x) for x in row["accel"] + row["gyro"]) for row in rows):
        raise ValueError("invalid Go2 IMU")
    dt = [b["stamp_ns"] - a["stamp_ns"] for a, b in zip(rows, rows[1:])]
    if len(rows) < 100 or min(dt) <= 0:
        raise ValueError("invalid IMU timeline")

    if joints_path is not None and not joints_sha:
        raise ValueError("measured joints require a pinned SHA-256")
    if joints_path is not None:
        still, initial_evidence = stationary_blocks(rows, checked(joints_path, joints_sha))
        initial_evidence["joints_sha256"] = joints_sha
    else:
        # Historical single-sensor fixtures retain the strict pointwise gate.
        first = rows[0]["stamp_ns"]
        still = [r for r in rows if 0.5e9 <= r["stamp_ns"] - first <= 1.0e9]
        if len(still) < 40 or any(
            abs(math.hypot(*r["accel"]) - 9.8) >= 0.35 or math.hypot(*r["gyro"]) >= 0.04 for r in still
        ):
            raise ValueError("no confirmed initial stationary window")
        initial_evidence = dict(gate="imu-pointwise", imu_samples=len(still))
    a = [statistics.mean(r["accel"][i] for r in still) for i in range(3)]
    roll = math.atan2(a[1], a[2])
    pitch = math.atan2(-a[0], math.hypot(a[1], a[2]))
    cr, sr = math.cos(roll/2), math.sin(roll/2)
    cp, sp = math.cos(pitch/2), math.sin(pitch/2)
    quat = [sr*cp, cr*sp, -sr*sp, cr*cp]  # declared yaw zero, gravity-only roll/pitch
    t0 = still[-1]["stamp_ns"]
    out.mkdir(parents=True, exist_ok=True)
    (out/"initial.txt").write_text(" ".join(map(str, [t0, *quat])) + "\n")
    begin = rows.index(still[-1])
    gaps = 0
    with (out/"events.txt").open("w") as f:
        for prev, curr in zip(rows[begin:], rows[begin+1:]):
            lo, hi = prev["stamp_ns"], curr["stamp_ns"]
            if hi-lo > 50_000_000:
                f.write(f"gap {hi}\n")
                gaps += 1
            else:
                measured = [(x+y)*0.5 for x,y in zip(prev["accel"]+prev["gyro"], curr["accel"]+curr["gyro"])]
                f.write(" ".join(map(str, ["imu", lo, hi, *measured])) + "\n")
    write(out/"normalization.json", dict(
        artifact=artifact, imu_sha256=imu_sha, initial_stamp_ns=t0,
        imu_to_base="identity from the pinned Go2 trunk and IMU fixed joints",
        initial_position_m=[0,0,0], initial_velocity_m_s=[0,0,0], initial_yaw_prior_rad=0,
        tilt_from="stationary accelerometer", source="raw IMU only",
        initial_evidence=initial_evidence,
        propagation="trapezoidal IMU intervals; no bridging above 50 ms", gaps=gaps))


def reference(path, t0, t1, truth_sha=TRUTH_SHA256):
    truth = checked(path, truth_sha)
    validate(truth, True)
    anchor = interpolate(truth, [r["stamp_ns"] for r in truth], t0, 25_000_000)
    if anchor is None:
        raise ValueError("no reference at the declared start")
    # One initial translation sets the origin. No heading alignment or post-hoc fit.
    return [dict(r, xyz=[x-o for x,o in zip(r["xyz"], anchor["xyz"])])
            for r in truth if t0 <= r["stamp_ns"] <= t1]


def score(truth_path, estimates_path, t0, truth_sha=TRUTH_SHA256):
    est = load(estimates_path)
    gt = reference(truth_path, t0, est[-1]["stamp_ns"], truth_sha)
    metrics = evaluate(gt, est, space="se3", max_gap_ns=25_000_000)
    samples = [r["stamp_ns"] for r in est if r["valid"]]
    metrics["max_valid_output_gap_ns"] = max((b-a for a,b in zip(samples,samples[1:])), default=None)
    end = next((r for r in reversed(est) if r["valid"] and r["stamp_ns"] <= gt[-1]["stamp_ns"]), None)
    ref = interpolate(gt, [r["stamp_ns"] for r in gt], end["stamp_ns"], 25_000_000) if end else None
    metrics["last_matched_stamp_ns"] = end["stamp_ns"] if ref else None
    metrics["last_matched_position_error_m"], metrics["last_matched_orientation_error_rad"] = (
        errors(end, ref, "se3") if ref else (None,None)
    )
    return metrics


def compare(truth_path, first, second, out, truth_sha=TRUTH_SHA256):
    normalized = json.loads((first/"normalization.json").read_text())
    t0 = normalized["initial_stamp_ns"]
    if (first/"normalization.json").read_bytes() != (second/"normalization.json").read_bytes():
        raise ValueError("normalization differs across variants")
    a, b = load(first/"imu.jsonl"), load(second/"imu.jsonl")
    if [r["stamp_ns"] for r in a] != [r["stamp_ns"] for r in b]:
        raise ValueError("different estimator tick grids on identical IMU")
    common = [x["valid"] and y["valid"] for x,y in zip(a,b)]
    if not any(common):
        raise ValueError("no common valid support")
    gt = reference(truth_path, t0, a[-1]["stamp_ns"], truth_sha)
    same = lambda rows: [dict(r, valid=v) for r,v in zip(rows, common)]
    result = dict(
        artifact=normalized["artifact"], ground_truth_sha256=truth_sha,
        baseline_core=(first/"core.sha").read_text().strip(),
        candidate_core=(second/"core.sha").read_text().strip(),
        matched_tick_count=sum(common),
        full_baseline=json.loads((first/"imu.metrics.json").read_text()),
        full_candidate=json.loads((second/"imu.metrics.json").read_text()),
        common_baseline=evaluate(gt, same(a), space="se3", max_gap_ns=25_000_000),
        common_candidate=evaluate(gt, same(b), space="se3", max_gap_ns=25_000_000))
    write(out,result)
    print(json.dumps(result,indent=2))


p = argparse.ArgumentParser()
sub = p.add_subparsers(dest="mode",required=True)
for cmd, args in {
    "prepare": ("imu","out"), "score": ("truth","estimates","meta","out"),
    "compare": ("truth","baseline","candidate","out"),
}.items():
    parser=sub.add_parser(cmd)
    for arg in args:
        parser.add_argument(arg,type=Path)
    if cmd == "prepare":
        parser.add_argument("--imu-sha256", default=IMU_SHA256)
        parser.add_argument("--artifact", type=int, default=ARTIFACT)
        parser.add_argument("--joints", type=Path)
        parser.add_argument("--joints-sha256")
    else:
        parser.add_argument("--truth-sha256", default=TRUTH_SHA256)
a=p.parse_args()
if a.mode=="prepare":
    prepare(a.imu,a.out,a.imu_sha256,a.artifact,a.joints,a.joints_sha256)
elif a.mode=="score":
    write(a.out,score(a.truth,a.estimates,json.loads(a.meta.read_text())["initial_stamp_ns"],a.truth_sha256))
else:
    compare(a.truth,a.baseline,a.candidate,a.out,a.truth_sha256)
