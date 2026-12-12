"""Replay a real Gazebo support-loss pair through pinned libodom; no masking."""
import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import numpy as np

from contact_core import BACKENDS, CORE_SHA, build_events, native_gyro, planar_pose, relative, replay
from contact_fk import estimates, model_chains
from contact_outage import events_file
from contact_trajectory import STEP, index, reference
from physical_unloading import NS, compare_native

CAPTURE_SHA = "70e328065ce9832467e47975aa64934cb65be3db"
RUN_ID = 48914785320
ARTIFACTS = {
    "control": (16589203531, "98eab2d717aa01bb14acd89e04dada18c0aef7555da44421c4923ace43f29813"),
    "pulse": (16590870015, "626a8234d9f3b6a4d85661e60b6677db44c88355de0434263dc443d532833666"),
}


def records(archive, name):
    return list(map(json.loads, archive.read(name + ".jsonl").splitlines()))


def summarize_validity(rows, clock, fk, start, end, contact):
    invalid = [t for t in clock if not rows[t]["valid"]]
    if any("xyz" in rows[t] or "quat_xyzw" in rows[t] for t in invalid):
        raise ValueError("invalid pose escaped the replay")
    onset = next((t for t in invalid if t >= 0), None)
    first_fk = next((t for t in fk if t >= contact), None)
    resume = next((t for t in clock if t >= contact and rows[t]["valid"]), None)
    return {
        "clock_ticks": len(clock), "valid_ticks": len(clock) - len(invalid),
        "fk_rows_in_matched_airborne_window": sum(start <= t <= end for t in fk),
        "last_fk_before_airborne_ns": max((t for t in fk if t < start), default=None),
        "first_invalid_since_trigger_ns": onset,
        "last_invalid_ns": invalid[-1] if invalid else None,
        "invalid_duration_on_grid_ns": len(invalid) * STEP,
        "longest_invalid_on_grid_ns": max((STEP * len(list(g)) for valid, g in
            itertools.groupby(clock, lambda t: rows[t]["valid"]) if not valid), default=0),
        "first_fk_after_recontact_ns": first_fk,
        "first_core_valid_after_recontact_ns": resume,
        "trajectory_gap_ticks": sum(rows[t]["trajectory_gap"] for t in clock),
    }


def summarize_covariance(rows, event_times):
    out = {}
    for key, t in event_times.items():
        r = rows.get(t)
        if r is None:
            continue
        result = {"ns_relative_to_force": t, "valid": r["valid"],
                  "estimate_age_ns": r["estimate_age_ns"],
                  "physical_axes_vx_vy_wz": [r[k + "_observed"] for k in ("vx", "vy", "wz")]}
        for kind in ("pose", "twist"):
            c = r[kind + "_cov_planar_diag"]
            if c is not None and (len(c) != 3 or not all(math.isfinite(x) and x >= 0 for x in c)):
                raise ValueError("invalid selected covariance diagonal")
            result[kind + "_cov_planar_diag"] = c
        out[key] = result
    return out


def accuracy(rows, truth, clock):
    """Score only contiguous valid spans against each arm's own Gazebo pose."""
    report = []
    for usable, group in itertools.groupby(clock, lambda t: rows[t]["valid"] and t in truth):
        ts = list(group)
        if not usable or len(ts) < 2:
            continue
        est0, ref0 = planar_pose(rows[ts[0]]), truth[ts[0]]
        sxy = syaw = 0.
        for t in ts[1:]:
            est, ref = planar_pose(rows[t]), truth[t]
            sxy += math.dist(relative(est, est0), relative(ref, ref0))**2
            syaw += math.remainder((est[2] - est0[2]) - (ref[2] - ref0[2]), math.tau)**2
        n = len(ts)-1
        report.append({"start_ns": ts[0], "end_ns": ts[-1], "intervals": n,
                       "xy_rmse_m": math.sqrt(sxy/n), "yaw_rmse_rad": math.sqrt(syaw/n)})
    return report


def sensor_replay(path, side, exe, out):
    artifact_id, digest = ARTIFACTS[side]
    if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
        raise ValueError(f"wrong {side} archive digest")
    with ZipFile(path) as archive:
        if archive.testzip() is not None:
            raise ValueError(f"bad {side} archive CRC")
        imu = records(archive, "imu")
        g = dict(native_gyro(imu))
        p = index(records(archive, "predictions"), prediction=True)
        model = model_chains(ET.fromstring(archive.read("model.urdf")))
        reproduced = index(estimates(model, records(archive, "joints"), imu,
                                     records(archive, "contacts")), prediction=True)
        if p.keys() != reproduced.keys():
            raise ValueError(f"{side} FK clock mismatch")
        for t, r in p.items():
            v, w = r["velocity_m_s"], reproduced[t]["velocity_m_s"]
            if ({k: x for k, x in r.items() if k != "velocity_m_s"} !=
                {k: x for k, x in reproduced[t].items() if k != "velocity_m_s"} or
                (v is None) != (w is None) or
                (v is not None and not np.allclose(v, w, rtol=0, atol=1e-12))):
                raise ValueError(f"{side} FK reproduction mismatch at {t}")
        trigger, release = map(int, archive.read("pulse_schedule.txt").split())
        stand = json.loads(archive.read("report.json"))["phase_bounds_ns"]["stand"]
    if trigger - stand[0] != 800 * NS or release - trigger != 100 * NS:
        raise ValueError("invalid native force schedule")
    events = list(build_events(p, (stand[0], trigger + 700 * NS + 1), g))
    root = out / side
    root.mkdir(parents=True, exist_ok=True)
    src, sha = events_file(root, "events", events)
    clock = [e[0] for e in events if e[1] == "clock"]
    fk = [e[0] - trigger for e in events if e[1] == "contact"]
    replays = {}
    for b in BACKENDS:
        rows, stats = replay(exe, src, "imu,contact", b, root / b.replace(".", "_"), clock)
        replays[b] = ({t-trigger: r for t, r in rows.items()}, stats)
    return trigger, fk, replays, {"artifact_id": artifact_id, "zip_sha256": digest,
            "events_sha256": sha, "reproduced_fk_grid_rows": len(p)}


def study(exe, paths, out):
    ready = {s: sensor_replay(paths[s], s, exe, out) for s in ARTIFACTS}
    # Evaluator-only Gazebo probe and truth are opened for analysis after both
    # estimators have already consumed their independent sensor-only events.
    truth, native = {}, {}
    for s, path in paths.items():
        with ZipFile(path) as archive:
            truth[s] = {t-ready[s][0]: reference(r) for t, r in
                        index(records(archive, "truth")).items()}
            native[s] = records(archive, "material_samples")
    physical = compare_native(native["control"], native["pulse"],
                              ready["control"][0], ready["pulse"][0])
    p = physical["pulse"]
    start, end, contact = (p[k] for k in ("airborne_start_ns", "airborne_last_ns", "recontact_ns"))
    result = {}
    for s, (_, fk, replays, audit) in ready.items():
        result[s] = dict(audit, backends={})
        for b, (rows, stats) in replays.items():
            clock = [t for t in rows if -200 * NS <= t <= 700 * NS]
            m = summarize_validity(rows, clock, fk, start, end, contact)
            if (s == "control" and m["valid_ticks"] != len(clock)) or (
                    s == "pulse" and (m["first_invalid_since_trigger_ns"] is None or
                    m["fk_rows_in_matched_airborne_window"] != 0 or
                    m["first_fk_after_recontact_ns"] is None or
                    m["first_core_valid_after_recontact_ns"] != m["first_fk_after_recontact_ns"])):
                raise ValueError(f"expected physical contrast absent: {s} {b}")
            m["accepted_sensor_events_since_stand"] = {key: x["accepted"] for key, x in stats.items()}
            m["relative_pose_error_contiguous_valid_spans"] = accuracy(rows, truth[s], clock)
            m["covariance_checkpoints"] = summarize_covariance(rows, {
                "last_fk_before_airborne": m["last_fk_before_airborne_ns"],
                "first_invalid": m["first_invalid_since_trigger_ns"],
                "last_invalid": m["last_invalid_ns"],
                "first_valid_after_matched_recontact": m["first_core_valid_after_recontact_ns"],
                "post_700ms": clock[-1],
            })
            result[s]["backends"][b] = m
    return {"scope": "single standing Gazebo simulated force-pulse/no-force pair; uncalibrated planar pilot",
            "core_commit": CORE_SHA, "capture_commit": CAPTURE_SHA, "capture_run": RUN_ID,
            "physical": physical, "arms": result}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    for name in ("exe", "control", "pulse", "out"):
        ap.add_argument(name, type=Path)
    a = ap.parse_args()
    print(json.dumps(study(a.exe.resolve(), {"control": a.control, "pulse": a.pulse}, a.out),
                     indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
