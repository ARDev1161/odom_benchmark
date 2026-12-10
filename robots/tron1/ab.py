"""TRON1 bring-up capture SE(3) IMU-only benchmark adapter."""
import hashlib
import json
import math
import sys
from pathlib import Path

CAPTURE = dict(
    artifact_id=16190518459,
    run_id=48112158451,
    platform="WF_TRON1A",
    simulator="mujoco",
    simulator_version="3.3.7",
    robot_sha="8e44031d1e7aebb54e493f100c9d10a6963d9855",
    controller_sha="f15f78343a6ac0e908720a26b3dc4d8a5efc6843",
    imu_site="imu",
    sample_rate_hz=500,
    initial_z_m=0.90782,
)
CORE = {
    "baseline": "6f95b781b6ea9c71e8f0db357ae7f8edc9723d35",
    "candidate": "db342075f18622782e7d81c15d06bf6eef229229",
}
SHIFT_NS = 1_000_000_000


def rows(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def stamps(data):
    expected = list(range(0, 12_000_000_000, 2_000_000))
    if [r["stamp_ns"] for r in data] != expected:
        raise ValueError("capture must contain exact contiguous 500 Hz acquisition stamps")


def prepare(capture, output):
    summary = json.loads((capture / "summary.json").read_text())
    for key, value in CAPTURE.items():
        if key not in {"artifact_id", "run_id"} and summary.get(key) != value:
            raise ValueError(f"unexpected immutable fixture {key}")
    source = capture / "sensors.jsonl"
    data = rows(source)
    stamps(data)
    axes = []
    for row in data:
        if set(row) != {"stamp_ns", "q", "dq", "gyro", "accel"}:
            raise ValueError("unsupported sensor schema or illicit measurement")
        for names, size in [("gyro", 3), ("accel", 3), ("q", 8), ("dq", 8)]:
            if len(row[names]) != size or not all(map(math.isfinite, row[names])):
                raise ValueError(f"bad physical sensor row {names}")
        axes.append(row["accel"] + row["gyro"])
    output.mkdir(parents=True, exist_ok=True)
    # The simulator starts from this declared upright reset state with zero
    # velocity, before settling. Do not seek a GT-matched initial state.
    (output / "initial.txt").write_text(f"{SHIFT_NS} 0 0 0 1\n")
    with (output / "events.txt").open("w") as file:
        for i, (left, right) in enumerate(zip(axes, axes[1:])):
            start = data[i]["stamp_ns"] + SHIFT_NS
            end = data[i+1]["stamp_ns"] + SHIFT_NS
            means = " ".join(str(0.5 * (x+y)) for x, y in zip(left, right))
            file.write(f"imu {start} {end} {means}\n")
    (output / "fixture.json").write_text(json.dumps(
        CAPTURE | {"sensor_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
                   "frame": "body, identity transform base_Link to imu",
                   "gravity_mps2": [0, 0, -9.81], "stamp_shift_ns": SHIFT_NS,
                   "start_reference_from_base": [0, 0, CAPTURE["initial_z_m"], 0, 0, 0, 1],
                   "initial_velocity_mps": [0, 0, 0], "mode": "open-loop IMU-only"},
        indent=2,
    ) + "\n")


def specialize(path):
    content = path.read_text()
    replacements = {
        "argc!=5": "argc!=6",
        "initial events mask output": "initial events mask output spawn_z",
        'bool gps=mask=="all"||mask=="gps"||mask=="all_ungated"||mask=="imu_dropout";':
            "bool gps=false; // this paired fixture is IMU-only",
        "o.session.noise.gravity<<0,0,-9.8;": "o.session.noise.gravity<<0,0,-9.81;",
        "o.initial.mean.reference_from_base.translation={0,0,.24};":
            "o.initial.mean.reference_from_base.translation={0,0,std::stod(argv[5])};",
    }
    for source, dest in replacements.items():
        if content.count(source) != 1:
            raise ValueError(f"unexpected shared helper revision: {source}")
        content = content.replace(source, dest)
    path.write_text(content)


def export_truth(capture, output):
    data = rows(capture / "truth.jsonl")
    stamps(data)
    with (output / "reference.jsonl").open("w") as file:
        for item in data:
            q = item["quat_wxyz"]
            row = dict(stamp_ns=item["stamp_ns"] + SHIFT_NS, xyz=item["position"], quat_xyzw=q[1:]+q[:1])
            file.write(json.dumps(row, allow_nan=False) + "\n")


def compare(root):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "benchmark"))
    from evaluator import evaluate, errors

    dirs = {rev: root / ("tron1-imu-" + rev) for rev in CORE}
    equal_files = ["events.txt", "initial.txt", "fixture.json", "reference.jsonl"]
    for field in equal_files:
        if (dirs["baseline"]/field).read_bytes() != (dirs["candidate"]/field).read_bytes():
            raise ValueError(f"A/B input differs: {field}")
    truth_data = rows(dirs["baseline"]/"reference.jsonl")
    truth = {r["stamp_ns"]: r for r in truth_data}
    report = {"fixture": json.loads((dirs["baseline"]/"fixture.json").read_text()), "controls": {}}
    for mode in ("imu", "imu_dropout", "none"):
        controls = {}
        valid = {}
        for rev, directory in dirs.items():
            if (directory/"core-sha.txt").read_text().strip() != CORE[rev]:
                raise ValueError("wrong core revision")
            est = rows(directory/(mode+".jsonl"))
            if [r["stamp_ns"] for r in est] != list(truth)[1:]:
                raise ValueError("estimate must account for every interval")
            valid[rev] = {r["stamp_ns"]: r for r in est if r["valid"]}
            seen = list(valid[rev])
            if mode == "imu" and not seen:
                raise ValueError("no nominal propagation")
            if mode == "imu_dropout" and (not seen or any(t >= SHIFT_NS+3_000_000_000 for t in seen)):
                raise ValueError("invalidity during and after IMU dropout not preserved")
            if mode == "none" and seen:
                raise ValueError("false validity without measurements")
            trajectory = evaluate(truth_data, est, space="se3")
            endpoints = [min(truth), *seen, max(truth)]
            trajectory["max_valid_pose_gap_s"] = max(b-a for a,b in zip(endpoints,endpoints[1:])) / 1e9
            controls[rev] = trajectory
        common = set(valid["baseline"]) & set(valid["candidate"])
        for rev in CORE:
            err = [errors(valid[rev][stamp], truth[stamp], "se3") for stamp in sorted(common)]
            controls[rev]["common_valid_ate_rmse_m"] = math.sqrt(sum(p*p for p,_ in err)/len(err)) if err else None
            controls[rev]["common_valid_orientation_rmse_rad"] = math.sqrt(sum(a*a for _,a in err)/len(err)) if err else None
        report["controls"][mode] = {"common_support_samples": len(common), "results": controls}
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    mode, *paths = sys.argv[1:]
    {"prepare": prepare, "specialize": specialize, "truth": export_truth, "compare": compare}[mode](*map(Path, paths))
