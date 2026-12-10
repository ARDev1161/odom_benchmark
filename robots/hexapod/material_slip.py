"""Evaluate tangential velocity of Hexapod foot material points at Gazebo floor contacts."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
from contact_capture import LEGS



def material_speed(origin, linear, angular, point, normal):
    if not all(len(v) == 3 and all(math.isfinite(x) for x in v)
               for v in (origin, linear, angular, point, normal)):
        return None
    n = math.hypot(*normal)
    if not .9 <= n <= 1.1 or abs(normal[2]/n) < .99:
        return None
    nx, ny, nz = (v/n for v in normal)
    x, y, z = (p-o for p,o in zip(point, origin))
    wx, wy, wz = angular
    vx = linear[0] + wy*z-wz*y
    vy = linear[1] + wz*x-wx*z
    vz = linear[2] + wx*y-wy*x
    dot = vx*nx + vy*ny + vz*nz
    return math.hypot(vx-dot*nx, vy-dot*ny, vz-dot*nz)


def distribution(values):
    if not values:
        return None
    vals = sorted(values)
    return {name: vals[max(0,math.ceil(q*len(vals))-1)]
            for name,q in (("p50",.50),("p95",.95),("max",1.))}


def score(rows, bounds):
    fields = ("recorded_ticks","observed_contact_ticks","valid_contact_ticks","ambiguous_contact_ticks",
              "no_floor_report_ticks","unavailable_ticks","multi_point_ticks","persistent_contact_ticks",
              "persistent_ticks_above_0_05_m_s")
    counts = {(name, leg): Counter() for name in bounds for leg in LEGS}
    speeds = {key: [] for key in counts}
    previous = {}
    for r in rows:
        leg, t, tick, dt = (r[k] for k in ("leg","stamp_ns","tick","dt_ns"))
        if leg not in LEGS or dt <= 0:
            raise ValueError("invalid foot/physics step")
        old_tick, old_t, old_valid = previous.get(leg, (-1,-1,False))
        if tick <= old_tick or t <= old_t:
            raise ValueError("foot tick or stamp not strictly increasing")
        phase = next((name for name,(a,b) in bounds.items() if a <= t < b), None)
        c = counts[(phase,leg)] if phase else Counter()
        c["recorded_ticks"] += 1
        valid = False
        state = r["state"]
        if state in ("contact", "contact_no_twist"):
            c["observed_contact_ticks"] += 1
            points = r["points"]
            c["multi_point_ticks"] += len(points)>1
            v = [material_speed(r["origin"],r["linear"],r["angular"],p,n)
                 for p,n in points] if state == "contact" else []
            valid = bool(v) and all(s is not None for s in v)
            if not valid:
                c["ambiguous_contact_ticks"] += 1
            else:
                c["valid_contact_ticks"] += 1
                if old_valid and old_tick+1 == tick and t-old_t == dt:
                    c["persistent_contact_ticks"] += 1
                    c["persistent_ticks_above_0_05_m_s"] += max(v) > .05
                    if phase:
                        speeds[phase,leg].append(max(v))
        elif state == "no_floor_report":
            c["no_floor_report_ticks"] += 1
        elif state == "unavailable":
            c["unavailable_ticks"] += 1
        else:
            raise ValueError(f"unknown observation state {state}")
        previous[leg] = tick, t, valid
    return {phase: {leg: dict(
        {name: counts[phase,leg][name] for name in fields},
        valid_fraction_of_observed=(counts[phase,leg]["valid_contact_ticks"] /
            counts[phase,leg]["observed_contact_ticks"]) if counts[phase,leg]["observed_contact_ticks"] else None,
        persistent_speed_m_s=distribution(speeds[phase,leg]))
        for leg in LEGS} for phase in bounds}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("surface", choices=("nominal", "low_mu"))
    args = parser.parse_args()
    d = args.directory
    capture = json.loads((d / "report.json").read_text())
    with (d / "material_samples.jsonl").open() as f:
        phases = score((json.loads(line) for line in f), capture["phase_bounds_ns"])
    totals = {}
    for phase, legs in phases.items():
        totals[phase] = {
            key: sum(leg[key] for leg in legs.values())
            for key in ("observed_contact_ticks", "valid_contact_ticks", "persistent_contact_ticks",
                        "persistent_ticks_above_0_05_m_s")
        }
    report = dict(surface=args.surface, phases=phases, totals=totals,
                  estimator_input=False, floor_at_rest=True, threshold_m_s=.05,
                  realized_poses=capture["maneuver_end_pose_xyzyaw"],
                  capture_errors=capture["errors"])
    (d / "material_slip.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print("HEXAPOD_MATERIAL_SLIP", json.dumps(report, allow_nan=False), flush=True)
    for phase in ("reverse", "clockwise_arc"):
        for leg in LEGS:
            row = phases[phase][leg]
            if row["persistent_contact_ticks"] < 20 or (row["valid_fraction_of_observed"] or 0) < .90:
                raise ValueError(f"{phase}/{leg}: inadequate exact-step material velocity coverage")


if __name__ == "__main__":
    main()
