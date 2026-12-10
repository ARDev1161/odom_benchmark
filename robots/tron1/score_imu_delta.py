"""Isolated oracle score for the TRON1 short-window diagnostic."""
import argparse
import json
from pathlib import Path

from fault_support import WINDOW, SLIP
from wheel_support import records

CASES = ("nominal", "left_unloaded", "both_low_traction")


def calc(diagnostic, contacts, case):
    phases = {}
    first = first_target_ms = None
    n = achieved = 0
    for d, c in zip(diagnostic, contacts, strict=True):
        if d["stamp_ns"] != c["stamp_ns"] or d["stamp_ns"] != n*2_000_000:
            raise ValueError("unequal or broken score clock")
        n += 1
        ms = d["stamp_ns"]//1_000_000
        phase = ("settle" if ms < 3000 else "straight" if ms < 6000
                 else "turn" if ms < 9000 else "stop")
        window = WINDOW[0] <= ms < WINDOW[1]
        if case != "nominal" and window:
            phase = "perturbation"
        p = phases.setdefault(phase, dict(rows=0, available=0, good_available=0,
            false_alarms=0, wheel_false_alarms=0, unsupported_or_slip_available=0,
            imu_alarms_on_unsupported_or_slip=0, selected_fault_rows=0,
            imu_alarm_on_selected_fault=0, wheel_alarm_on_selected_fault=0,
            imu_only_alarm_on_selected_fault=0, wheel_available=0))
        l, r = c["left"], c["right"]
        supported = all(s is not None and s["max_slip_m_s"] < SLIP for s in (l,r))
        target = (window and ((case == "left_unloaded" and l is None and r is not None)
                  or (case == "both_low_traction" and all(
                      s is not None and s["max_slip_m_s"] >= SLIP for s in (l,r)))))
        achieved += int(target)
        p["rows"] += 1
        p["wheel_available"] += d["wheel_alarm"] is not None
        p["selected_fault_rows"] += int(target)
        p["wheel_alarm_on_selected_fault"] += int(target and d["wheel_alarm"] is True)
        p["wheel_false_alarms"] += int(supported and d["wheel_alarm"] is True)
        if target and first_target_ms is None:
            first_target_ms = ms
        if d["alarm"] is None:
            continue
        p["available"] += 1
        p["good_available"] += int(supported)
        p["unsupported_or_slip_available"] += int(not supported)
        p["false_alarms"] += int(supported and d["alarm"])
        p["imu_alarms_on_unsupported_or_slip"] += int(not supported and d["alarm"])
        p["imu_alarm_on_selected_fault"] += int(target and d["alarm"])
        p["imu_only_alarm_on_selected_fault"] += int(target and d["alarm"] and d["wheel_alarm"] is False)
        if target and d["alarm"] and first is None:
            first = ms
    if n != 6000 or (case != "nominal" and achieved < 20) or not any(
            p["available"] for p in phases.values()):
        raise ValueError("capture, diagnostic, or fault achievement missing")
    return dict(case=case, phases=phases, first_target_ms=first_target_ms,
                imu_detection_latency_ms=None if first is None else first-first_target_ms)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("capture", type=Path)
    p.add_argument("case", choices=CASES)
    a = p.parse_args()
    with (a.capture/"imu_delta.jsonl").open() as d, (a.capture/"wheel_support_eval.jsonl").open() as c:
        report = json.dumps(calc(records(d), records(c), a.case), allow_nan=False)
    (a.capture/"imu_delta_score.json").write_text(report+"\n")
    print("TRON1_IMU_DELTA", report)


if __name__ == "__main__":
    main()
