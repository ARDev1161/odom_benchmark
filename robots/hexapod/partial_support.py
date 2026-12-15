"""Evaluator-only paired analysis of a light Gazebo unloading pulse."""
from collections import Counter
from itertools import groupby
import json
import math
from pathlib import Path
from statistics import median
import sys

from physical_unloading import CLEARANCE_M, LEGS as FEET, NS, moving_trigger, records
from support_force import measure
from support_transport import score as transport_score

LOAD_N = 1.
PHASE = "clockwise_arc"
NATIVE_TIMES = range(0, 100 * NS, NS)


def classify(control, trial):
    if set(control) != FEET or set(trial) != FEET:
        return "unknown"
    forces = [{k: measure(v)[1] for k, v in arm.items()} for arm in (control, trial)]
    if any(v is None for f in forces for v in f.values()):
        return "unknown"
    a, b = forces
    if max(b.values()) < LOAD_N:
        if all(trial[k]["state"] == "no_floor_report" and
               (trial[k]["clearance_m"] or 0) > CLEARANCE_M for k in FEET):
            return "air"
        return "uncertain_support"
    if max(a.values()) < LOAD_N:
        return "uncertain_support"
    if any(a[k] >= LOAD_N and trial[k]["state"] == "no_floor_report" and
           (trial[k]["clearance_m"] or 0) > CLEARANCE_M for k in FEET):
        return "partial"
    return "supported"


def compare(control, trial):
    states, best, length = {}, 0, 0
    for t in NATIVE_TIMES:
        kind = classify(control.get(t, {}), trial.get(t, {}))
        states[t] = kind
        length = length + 1 if kind == "partial" else 0
        best = max(best, length)
    counts = dict(Counter(states.values()))
    return dict(state_counts=counts, longest_partial_samples=best,
                certified_partial=best >= 20 and not set(counts)-{"partial", "supported"},
                partial_at_ns=[t for t,v in states.items() if v=="partial"],
                air_at_ns=[t for t,v in states.items() if v=="air"])


def load(folder, pulsed):
    meta = json.loads((folder/"report.json").read_text())
    if meta["route"] != "holdout" or meta["errors"]:
        raise ValueError("incomplete motion fixture")
    start, stop = map(int, (folder/"pulse_schedule.txt").read_text().split())
    def positions():
        for r in records(folder/"truth.jsonl"):
            p = r["message"]["pose"]["pose"]["position"]
            yield r["stamp_ns"], p["x"], p["y"]
    travel = moving_trigger(meta["phase_bounds_ns"][PHASE], start, stop, positions(), PHASE)
    frames, load_n = {}, []
    def tape():
        with (folder/"material_samples.jsonl").open() as f:
            for row in map(json.loads, f):
                if start-NS <= row["stamp_ns"] <= stop+NS:
                    yield row
    for t, group in groupby(tape(), lambda r: r["stamp_ns"]):
        rows = list(group)
        frame = {x["leg"]:x for x in rows}
        if t-start in frames or len(rows) != len(FEET) or set(frame) != FEET:
            raise ValueError("malformed native frame")
        if any(x["clearance_m"] is not None and not math.isfinite(x["clearance_m"]) for x in rows):
            raise ValueError("nonfinite clearance")
        (force,) = {x["force_n"] for x in rows}
        if not math.isfinite(force) or (force > 0) != (pulsed and start <= t < stop):
            raise ValueError("recorded force disagrees with arm and schedule")
        if start <= t < stop:
            frames[t-start] = frame
            load_n.append(force)
    if not load_n:
        raise ValueError("missing pulse tape")
    # Independent mass from the exact simulator model, not observed contacts.
    import xml.etree.ElementTree as ET
    urdf = ET.parse(folder/"model.urdf")
    model_mass = math.fsum(float(e.attrib["value"]) for e in urdf.findall("./link/inertial/mass"))
    if pulsed and (model_mass <= 0 or abs(median(load_n)/model_mass-6.) > .6):
        raise ValueError("unexpected wrench magnitude for light pulse")
    fk = {r["stamp_ns"]-start:r["velocity_m_s"] is not None
          for r in records(folder/"predictions.jsonl") if 0 <= r["stamp_ns"]-start < 100*NS}
    return frames, fk, dict(travel_m=travel, median_applied_force_n=median(load_n),
                            model_mass_kg=model_mass, transport=transport_score(folder))


def main():
    c, c_fk, control = load(Path(sys.argv[1]), False)
    p, p_fk, light = load(Path(sys.argv[2]), True)
    gate = compare(c,p)
    partial = set(gate["partial_at_ns"])
    for result, fk in ((control,c_fk),(light,p_fk)):
        result["pulse_fk_valid"] = sum(fk.values())
        result["pulse_fk_ticks"] = len(fk)
        result["partial_fk_valid"] = sum(v for t,v in fk.items() if t in partial)
        result["partial_fk_ticks"] = sum(t in partial for t in fk)
    print(json.dumps(dict(control=control, unload=light, support=gate),indent=2,sort_keys=True,allow_nan=False))


if __name__ == "__main__":
    main()
