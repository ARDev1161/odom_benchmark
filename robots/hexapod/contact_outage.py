"""Replay deliberate post-FK source blackouts on digest-pinned simulated Hexapod tapes."""
import argparse
import csv
import hashlib
import itertools
import json
import math
from pathlib import Path
from zipfile import ZipFile

from contact_core import BACKENDS, CORE_SHA, FIELDS, build_events, native_gyro, planar_pose, relative, replay
from contact_trajectory import ARTIFACTS, CAPTURE_SHA, PHASES, RUN_ID, STEP, index, read_archive, reference

DURATIONS_MS = (40, 300, 800)
ONSET_TICKS = 75


def suppress(events, start, stop):
    return [row for row in events if not (row[1] == "contact" and start <= row[0] < stop)]


def paired_errors(clock, full, cut, truth):
    """Score only contiguous common valid spans, each with its own local gauge."""
    def common(t):
        return (t in truth and full[t]["valid"] and cut[t]["valid"]
                and not full[t]["trajectory_gap"] and not cut[t]["trajectory_gap"])
    ss = [0., 0.]
    yaw_ss = [0., 0.]
    n = 0
    spans = []
    for key, group in itertools.groupby(clock, common):
        ts = list(group)
        if not key or len(ts) < 2:
            continue
        anchors = [planar_pose(rows[ts[0]]) for rows in (full, cut)]
        true_anchor = truth[ts[0]]
        for t in ts[1:]:
            ref = relative(truth[t], true_anchor)
            dyaw = truth[t][2] - true_anchor[2]
            for i, rows in enumerate((full, cut)):
                pose = planar_pose(rows[t])
                ss[i] += math.dist(relative(pose, anchors[i]), ref)**2
                yaw_ss[i] += math.remainder((pose[2] - anchors[i][2]) - dyaw, 2 * math.pi)**2
        n += len(ts) - 1
        spans.append({"start_ns": ts[0], "end_ns": ts[-1], "intervals": len(ts) - 1})
    return {"paired_intervals": n, "paired_spans": spans,
            **{f"{arm}_{axis}_rmse_{unit}": math.sqrt(sums[i] / n) if n else None
               for i, arm in enumerate(("baseline", "masked"))
               for axis, unit, sums in (("xy", "m", ss), ("yaw", "rad", yaw_ss))}}


def rates(clock, full, cut, start, stop):
    if not all(row["valid"] and not row["trajectory_gap"] for row in full.values()):
        raise ValueError("baseline did not stay fully valid")
    if any(full[t] != cut[t] for t in clock if t < start):
        raise ValueError("outage changed the replay before the injection")
    invalid = [t for t in clock if not cut[t]["valid"]]
    if any("xyz" in cut[t] or "quat_xyzw" in cut[t] for t in invalid):
        raise ValueError("invalid pose escaped the replay")
    resume = next((t for t in clock if t >= stop and cut[t]["valid"]), None)
    longest = max((len(list(group)) for valid, group in
                   itertools.groupby(clock, lambda t: cut[t]["valid"]) if not valid), default=0)
    shift = None if resume is None else math.dist(planar_pose(cut[resume])[:2],
                                                   planar_pose(full[resume])[:2])
    return {"baseline_valid_ticks": len(clock), "masked_valid_ticks": len(clock)-len(invalid),
            "first_invalid_ns": invalid[0] if invalid else None,
            "stale_latency_from_first_omitted_ns": invalid[0]-start if invalid else None,
            "longest_invalid_ns": longest * STEP, "first_valid_at_or_after_release_ns": resume,
            "readmission_latency_ns": resume-stop if resume is not None else None,
            "xy_separation_at_recovery_m": shift,
            "masked_trajectory_gap_ticks": sum(row["trajectory_gap"] for row in cut.values())}


def events_file(root, name, events):
    path = root / f"{name}.csv"
    with path.open("w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(FIELDS)
        writer.writerows(events)
    return path, hashlib.sha256(path.read_bytes()).hexdigest()


def study(path, surface, exe, out):
    check = read_archive(path, surface, score_reference=False)
    with ZipFile(path) as archive:
        pred = index(list(map(json.loads, archive.read("predictions.jsonl").splitlines())), prediction=True)
        gyro = dict(native_gyro(map(json.loads, archive.read("imu.jsonl").splitlines())))
        bounds = json.loads(archive.read("report.json"))["phase_bounds_ns"]
    report = {"zip_sha256": check["zip_sha256"], "artifact_id": check["artifact_id"], "phases": {}}
    pending = []
    for phase in PHASES:
        events = list(build_events(pred, bounds[phase], gyro))
        clock = [r[0] for r in events if r[1] == "clock"]
        onset = clock[ONSET_TICKS]
        root = out / surface / phase
        root.mkdir(parents=True, exist_ok=True)
        path_full, digest = events_file(root, "baseline", events)
        phase_report = {"baseline_events_sha256": digest, "outages": {}}
        report["phases"][phase] = phase_report
        full_by_backend = {b: replay(exe, path_full, "imu,contact", b, root / (b.replace(".", "_") + "_full"), clock)
                           for b in BACKENDS}
        for duration in DURATIONS_MS:
            end = onset + duration * 1_000_000
            dropped = suppress(events, onset, end)
            count = len(events) - len(dropped)
            if count != duration * 1_000_000 // STEP:
                raise ValueError("unexpected natural FK absence in injection window")
            path_drop, digest = events_file(root, f"drop-{duration}", dropped)
            case = {"start_ns": onset, "release_ns": end, "omitted_fk": count,
                    "events_sha256": digest, "backends": {}}
            phase_report["outages"][str(duration)] = case
            for b, (full, fs) in full_by_backend.items():
                cut, cs = replay(exe, path_drop, "imu,contact", b,
                                 root / (b.replace(".", "_") + f"_drop-{duration}"), clock)
                if fs["imu"] != cs["imu"] or fs["contact"]["accepted"] - cs["contact"]["accepted"] != count:
                    raise ValueError("admissions changed beyond the injected contact source")
                result = rates(clock, full, cut, onset, end)
                result["accepted_gyro"] = cs["imu"]["accepted"]
                result["accepted_fk"] = cs["contact"]["accepted"]
                case["backends"][b] = result
                pending.append((result, clock, full, cut))
    # The estimator processes both arms before the evaluator reads any reference pose.
    with ZipFile(path) as archive:
        truth = {t: reference(r) for t, r in index(
            list(map(json.loads, archive.read("truth.jsonl").splitlines()))).items()}
    for result, clock, full, cut in pending:
        result.update(paired_errors(clock, full, cut, truth))
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for field in ("exe", "nominal", "low_mu", "output"):
        p.add_argument(field, type=Path)
    a = p.parse_args()
    print(json.dumps({"scope": "deliberate source dropout on simulation recordings",
                      "core_commit": CORE_SHA, "capture_commit": CAPTURE_SHA, "capture_run": RUN_ID,
                      "surfaces": {s: study(getattr(a, s), s, a.exe.resolve(), a.output) for s in ARTIFACTS}},
                     indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
