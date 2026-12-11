"""Produce causal FK confidence rows, then independently score the experiment."""
import argparse
import itertools
import json
import math
from pathlib import Path

# Prespecified sensitivity sweep, not a learned or recommended default.
GATES = (.02, .05, .10)


def diagnostic(row):
    """Inputs are simultaneous causal support estimates, no truth or future samples."""
    legs = row["support_velocity_m_s"]
    if row["velocity_m_s"] is None or len(legs) < 3:
        return None
    return max(math.dist(a[:2], b[:2]) for a, b in itertools.combinations(legs.values(), 2))


def gated(rows, threshold):
    for r in rows:
        distance = diagnostic(r)
        yield {**r, "velocity_m_s": r["velocity_m_s"] if distance is not None
               and distance <= threshold else None}


def rejected(rows, threshold):
    """Opposite partition: baseline-valid rows not retained, never zero-fill."""
    for r in rows:
        distance = diagnostic(r)
        yield {**r, "velocity_m_s": r["velocity_m_s"] if distance is None
               or distance > threshold else None}


def material_labels(rows):
    """Label exact estimator ticks from consecutive simulator contact reports.

    No nearest/future interpolation. Missing, nonpersistent and invalid are unknown.
    """
    from material_slip import material_speed
    previous = {}
    indexed = {}
    for r in rows:
        leg, t, tick, dt = (r[k] for k in ("leg", "stamp_ns", "tick", "dt_ns"))
        before = previous.get(leg, (-1, -1, False))
        if t <= before[0] or tick <= before[1] or dt <= 0:
            raise ValueError("invalid physics timeline")
        speeds = ([material_speed(r["origin"], r["linear"], r["angular"], p, n)
                   for p, n in r["points"]] if r["state"] == "contact" else [])
        valid = bool(speeds) and all(s is not None for s in speeds)
        if valid and before[2] and t - before[0] == dt and tick - before[1] == 1:
            indexed[t, leg] = max(speeds) > .05
        previous[leg] = (t, tick, valid)
    return indexed


def classifications(rows, material, start, end):
    records = []
    incomplete = 0
    count = 0
    for row in rows:
        t = row["stamp_ns"]
        if not start <= t < end or row["velocity_m_s"] is None:
            continue
        count += 1
        estimates = row["support_velocity_m_s"]
        labels = [material.get((t, leg)) for leg in estimates]
        margin = diagnostic(row)
        if margin is None or not labels or None in labels:
            incomplete += 1
            continue
        records.append((margin, any(labels)))
    return {"baseline_valid": count, "unknown_or_insufficient_support": incomplete,
            "exact_labelled": len(records),
            "gates": {str(gate): {key: sum(x == k and (score > gate) == flag
                                             for score, x in records)
                                  for (k, flag), key in zip(
                                      ((True,True),(False,True),(True,False),(False,False)),
                                      ("tp","fp","fn","tn"))}
                      for gate in GATES}}


def read(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def main():
    from score_contact_fk import score
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("directory", type=Path)
    d = p.parse_args().directory
    rows = read(d / "support_predictions.jsonl")
    baseline = read(d / "predictions.jsonl")
    if [{k: v for k, v in r.items() if k != "support_velocity_m_s"} for r in rows] != baseline:
        raise ValueError("support capture changed the frozen estimator")
    bounds = json.loads((d / "report.json").read_text())["phase_bounds_ns"]
    truth = read(d / "truth.jsonl")
    with (d / "material_samples.jsonl").open() as f:
        labels = material_labels(json.loads(line) for line in f)
    out = {"scope": "independent sim-only offline confidence audit; no new estimator defaults",
           "coverage_and_error": {"baseline": score(rows, truth, bounds),
                                  **{str(g): score(list(gated(rows, g)), truth, bounds) for g in GATES}},
           "rejected_partition": {str(g): score(list(rejected(rows, g)), truth, bounds) for g in GATES},
           "material_agreement": {phase: classifications(rows, labels, a, b)
                                  for phase, (a, b) in bounds.items()}}
    (d / "confidence.json").write_text(json.dumps(out, indent=2, allow_nan=False) + "\n")
    for phase in bounds:
        metrics = {}
        for gate, data in out["coverage_and_error"].items():
            r = data[phase]
            metrics[gate] = [r["common_valid_ticks"], r["reference_ticks"],
                             r.get("contact_fk", {}).get("rmse_xy_m_s"),
                             r.get("contact_fk", {}).get("p95_xy_m_s")]
        print("HEXAPOD_CONFIDENCE", phase, json.dumps({"metrics": metrics,
              "material": out["material_agreement"][phase]}, allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
