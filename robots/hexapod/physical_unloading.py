"""Evaluator-only analysis of a fresh Gazebo force-pulse / no-force pair."""
import argparse
from collections import defaultdict
import json
import math
from pathlib import Path
from statistics import median

LEGS = {f"leg_{s}{i}" for s in "lr" for i in (1, 2, 3)}
NS = 1_000_000
CLEARANCE_M = .003
MIN_LOSS_NS = 60 * NS


def scheduled_window(stand_start):
    return stand_start + 800 * NS, stand_start + 900 * NS


def phase_pulse_window(phase, configured, start):
    if configured not in ("stand", "reverse", "clockwise_arc"):
        raise ValueError("unsupported physical pulse phase")
    if phase != configured:
        return None
    if configured == "stand":
        return scheduled_window(start)
    return start + 2000 * NS, start + 2100 * NS


def moving_trigger(bounds, trigger, release, truth, phase="reverse"):
    if phase_pulse_window(phase, phase, bounds[0]) != (trigger, release):
        raise ValueError("force was not scheduled at fixed offset into the requested motion phase")
    if trigger + 700 * NS > bounds[1]:
        raise ValueError("support recovery window extends outside the requested motion phase")
    samples = [(t, x, y) for t, x, y in truth
               if trigger - 350 * NS <= t <= trigger - 50 * NS]
    if (len(samples) < 5 or samples[0][0] > trigger - 300 * NS or
            samples[-1][0] < trigger - 100 * NS or
            not all(0 < b[0] - a[0] <= 60 * NS for a, b in zip(samples, samples[1:])) or
            not all(math.isfinite(v) for _, x, y in samples for v in (x, y))):
        raise ValueError("insufficient stamped planar truth in moving pre-window")
    delta = math.hypot(samples[-1][1] - samples[0][1], samples[-1][2] - samples[0][2])
    if delta < .01:
        raise ValueError("no measured translation before force")
    return delta


def summaries(rows, trigger, perturbed):
    pairs = defaultdict(dict)
    for r in rows:
        t = r["stamp_ns"] - trigger
        if not -200 * NS <= t <= 700 * NS:
            continue
        if r["leg"] in pairs[t]:
            raise ValueError("duplicate native foot sample")
        pairs[t][r["leg"]] = r
    times = sorted(pairs)
    if not times or times[0] > -195 * NS or times[-1] < 695 * NS or any(
            b - a > 5 * NS for a,b in zip(times,times[1:])):
        raise ValueError("incomplete native clock in the scoring window")
    longest = (0, None, None)
    begin = None
    force, positive, pre_support, pre_min_z = [], [], [], []
    for t in times:
        frame = pairs[t]
        if frame.keys() != LEGS:
            raise ValueError("incomplete native foot frame")
        values = list(frame.values())
        loads = {r["force_n"] for r in values}
        if len(loads) != 1:
            raise ValueError("inconsistent force across a frame")
        load = loads.pop()
        if load:
            force.append(t)
        n = sum(r["state"] in ("contact","contact_no_twist") for r in values)
        if n:
            positive.append(t)
        clear = [r["clearance_m"] for r in values]
        complete = all(v is not None and math.isfinite(v) for v in clear)
        if t < -30 * NS:
            pre_support.append(n)
            if complete:
                pre_min_z.append(min(clear))
        if t >= 0 and complete and min(clear) > CLEARANCE_M and n == 0:
            begin = t if begin is None else begin
            if t - begin > longest[0]:
                longest = (t - begin, begin, t)
        else:
            begin = None
    if not pre_min_z or median(pre_support) < 2:
        raise ValueError("fixture was not positively supported before scheduled force")
    if perturbed:
        if not force or force[0] not in range(-5*NS, 6*NS) or not 90*NS <= force[-1]-force[0] <= 105*NS:
            raise ValueError("recorded pulse not at scheduled time or wrong duration")
        if longest[0] < MIN_LOSS_NS:
            raise ValueError("could not certify physical support interruption")
    elif force or longest[0] >= MIN_LOSS_NS:
        raise ValueError("control applied force or lost support")
    end = longest[2]
    recontact = next((t for t in positive if end is not None and t > end), None)
    if perturbed and recontact is None:
        raise ValueError("no observed physical reacquisition after interruption")
    return dict(max_airborne_ns=longest[0], airborne_start_ns=longest[1], airborne_last_ns=end,
                recontact_ns=recontact, force_first_ns=force[0] if force else None,
                force_last_ns=force[-1] if force else None,
                pre_median_support=median(pre_support), pre_median_min_clearance_m=median(pre_min_z))


def compare_native(control, pulse, control_start, pulse_start):
    a, b = summaries(control, control_start, False), summaries(pulse, pulse_start, True)
    if abs(a["pre_median_min_clearance_m"]-b["pre_median_min_clearance_m"]) > .01 or abs(
            a["pre_median_support"]-b["pre_median_support"]) > 1:
        raise ValueError("control and pulse differed materially in the pre-force window")
    return dict(control=a, pulse=b)


def records(path):
    with path.open() as f:
        return [json.loads(line) for line in f]


def coverage(folder, trigger, start, end):
    pred = [r for r in records(folder/"predictions.jsonl") if start <= r["stamp_ns"]-trigger <= end]
    present = [r for r in pred if r["velocity_m_s"] is not None]
    x = {"clock_rows":len(pred), "fk_velocity_rows":len(present),
         "imu_paired_rows":sum(r["gyro_age_ns"] is not None for r in pred),
         "joint_paired_rows":sum(r["joint_age_ns"] is not None for r in pred)}
    if not pred or min(x["imu_paired_rows"], x["joint_paired_rows"]) < .9*len(pred):
        raise ValueError("paired IMU/joints missing during compared window")
    return x


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for side in ("control", "pulse"):
        p.add_argument(side, type=Path)
    p.add_argument("--moving", action="store_true")
    p.add_argument("--moving-phase", choices=("reverse", "clockwise_arc"), default="reverse")
    a = p.parse_args()
    folders = (a.control,a.pulse)
    times = [int((d/"pulse_schedule.txt").read_text().split()[0]) for d in folders]
    report = compare_native(*(records(d/"material_samples.jsonl") for d in folders), *times)
    if a.moving:
        for side, d, trigger in zip(("control", "pulse"), folders, times):
            capture = json.loads((d / "report.json").read_text())
            if capture["route"] != "holdout" or capture["errors"]:
                raise ValueError("capture did not complete the holdout route")
            release = int((d / "pulse_schedule.txt").read_text().split()[1])
            def positions():
                for r in records(d / "truth.jsonl"):
                    pos = r["message"]["pose"]["pose"]["position"]
                    yield r["stamp_ns"], pos["x"], pos["y"]
            report[side]["pre_force_planar_displacement_m"] = moving_trigger(
                capture["phase_bounds_ns"][a.moving_phase], trigger, release, positions(), a.moving_phase)
    start,end = (report["pulse"][k] for k in ("airborne_start_ns","airborne_last_ns"))
    for name,d,trigger in zip(("control","pulse"),folders,times):
        side = report[name]
        side["matched_airborne_window_fk"] = coverage(d,trigger,start,end)
        side["pre_force_fk"] = coverage(d,trigger,-200*NS,-30*NS)
        if name == "pulse":
            native = side["recontact_ns"]
            recovery = next((r["stamp_ns"]-trigger-native for r in records(d/"predictions.jsonl")
                             if native <= r["stamp_ns"]-trigger <= 700*NS
                             and r["velocity_m_s"] is not None),None)
            side["first_fk_after_native_recontact_ns"] = recovery
    print(json.dumps(report, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
