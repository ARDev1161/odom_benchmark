"""Audit Go2 support-foot XY disagreement against exact material-point slip."""
import argparse
from collections import Counter
import hashlib
import itertools
import json
import math
from pathlib import Path
import zipfile

from material_slip import LEGS, WINDOWS, material_speed

THRESHOLD_M_S = 0.05
ARCHIVES = {
    "nominal": (16436626293, "601ae7960d1e6b5c45a8a4a67f8bc25a33a222cc6fe5c115285d975eda9d8d51"),
    "low_mu": (16432674826, "77ef4d9f06f39f9def6ad1c6816e88a8e322f18309c2a6f705ea65c288fe03d8"),
}


def alarm(feet):
    """Only causal per-foot body-frame hypotheses enter the diagnostic."""
    if len(feet) < 2:
        return None
    return max(math.dist(a[:2], b[:2]) for a, b in itertools.combinations(feet.values(), 2)) > THRESHOLD_M_S


def persistent_labels(rows):
    """Evaluator only: exact positive contact on consecutive physics steps."""
    previous, labels = {}, {}
    for r in rows:
        leg, t, tick, dt = (r[k] for k in ("leg", "stamp_ns", "tick", "dt_ns"))
        old_tick, old_t, old_valid = previous.get(leg, (-1, -1, False))
        if leg not in LEGS or dt <= 0 or tick <= old_tick or t <= old_t:
            raise ValueError("invalid or unordered physics tick")
        speeds = [material_speed(r["origin"], r["linear"], r["angular"], p, n)
                  for p, n in r["points"]] if r["state"] == "contact" else []
        valid = bool(speeds) and all(v is not None for v in speeds)
        if valid and old_valid and tick == old_tick + 1 and t - old_t == dt:
            labels[t, leg] = max(speeds)
        previous[leg] = tick, t, valid
    return labels


def score(predictions, labels, start, windows=WINDOWS):
    counts = {name: Counter(dict.fromkeys(
        ("ticks", "eligible", "flagged", "hypothetical_retained", "missing_label",
         "missing_label_flagged", "tp", "fp", "tn", "fn"), 0)) for name, _, _ in windows}
    last = -1
    for r in predictions:
        t = r["stamp_ns"]
        if t <= last:
            raise ValueError("unordered prediction")
        last = t
        phase = next((name for name, a, b in windows
                      if start + int(a * 1e9) <= t < start + int(b * 1e9)), None)
        if phase is None:
            continue
        c = counts[phase]
        c["ticks"] += 1
        feet = r["per_foot"]
        flag = alarm(feet)
        if (flag is not None) != (r["candidates"]["fresh_two"] is not None):
            raise ValueError("baseline coverage and support hypotheses disagree")
        if flag is None:
            continue
        c["eligible"] += 1
        c["flagged"] += flag
        c["hypothetical_retained"] += not flag
        values = [labels.get((t, leg)) for leg in feet]
        if None in values:
            c["missing_label"] += 1
            c["missing_label_flagged"] += flag
            continue
        slipped = max(values) > THRESHOLD_M_S
        c["tp" if slipped and flag else "fn" if slipped else "fp" if flag else "tn"] += 1
    return counts


def audit(path, surface, urdf):
    artifact_id, expected = ARCHIVES[surface]
    with path.open("rb") as f:
        actual = hashlib.file_digest(f, "sha256").hexdigest()
    if actual != expected:
        raise ValueError(f"{surface} archive SHA-256 mismatch (expected {expected}, got {actual})")

    with zipfile.ZipFile(path) as z:
        def rows(name):
            with z.open(name + ".jsonl") as f:
                yield from map(json.loads, f)

        def read(name):
            with z.open(name + ".json") as f:
                return json.load(f)

        if urdf is None:
            predictions = rows("predictions")
        else:
            from contact_fk import estimate, from_urdf, pinned_geometry
            fk, imu_base = from_urdf(pinned_geometry(urdf))
            predictions = estimate(list(rows("joints")), list(rows("imu")),
                                   list(rows("physical_contact")), fk, imu_base)
        labels = persistent_labels(rows("material_samples"))
        counts = score(predictions, labels, read("summary")["capture_start_stamp_ns"])
    return dict(artifact_id=artifact_id, sha256=actual, phases=counts)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("nominal", type=Path)
    parser.add_argument("low_mu", type=Path)
    parser.add_argument("--urdf", type=Path,
                        help="Rebuild FK from raw sensors using the pinned upstream urdf folder.")
    a = parser.parse_args()
    result = dict(threshold_m_s=THRESHOLD_M_S,
                  prediction_source="recomputed" if a.urdf else "archived",
                  gate_applied=False, captures={s: audit(getattr(a, s), s, a.urdf) for s in ARCHIVES})
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
