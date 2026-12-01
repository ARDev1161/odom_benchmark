"""Prediction-only adaptive endpoint experiment. No reference/commands in policy.

Weights are heuristic, not Kalman gains or independent observations. A disagreement
does not identify the faulty sensor. Wheel-only output is explicitly kinematic.
No bridge extension/re-anchor from wheel; no pose or fusion validity claim.
"""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path

from evaluator import load
from evaluate_bridge import HORIZONS, ref_velocity
from aggregate_bridge import CAPTURES, KINDS

MAX_WHEEL_AGE_NS = 60_000_000
MAX_MONITOR_AGE_NS = 300_000_000
MAX_BRIDGE_AGE_NS = 2_000_000_000
MODES = ("wheel", "gyro_coast", "equal", "adaptive", "guarded")


def wheel_rows(path):
    rows = []
    with path.open() as f:
        for r in csv.DictReader(f):
            if r["kind"] != "wheel":
                continue
            t = int(r["stamp_ns"])
            v = .033*.5*(float(r["v0"])+float(r["v1"]))
            if t <= 0 or (rows and t <= rows[-1][0]) or not math.isfinite(v):
                raise ValueError("invalid wheel sample")
            rows.append((t, v))
    if not rows:
        raise ValueError("missing wheel samples")
    return rows


def monitor_rows(rows):
    out = []
    last_end = last_available = 0
    for r in rows:
        if "reference" in r or "phase" in r:
            raise ValueError("evaluator input forbidden")
        lo, hi = r["start_ns"], r["stamp_ns"]
        available = r["available_ns"] if r["valid"] else hi+20_000_000
        if not last_end < lo < hi <= available <= hi+20_000_000 or available <= last_available:
            raise ValueError("noncausal monitor order")
        value = None
        if r["valid"]:
            d = r["gyro_coast"]
            risk = max(d["longitudinal_risk"], d["lateral_risk"], d["angular_risk"])
            if not math.isfinite(risk) or not 1. <= risk <= 16.:
                raise ValueError("monitor risk")
            flags = [d[k] for k in ("longitudinal_disagreement", "lateral_disagreement", "angular_disagreement")]
            if any(type(flag) is not bool for flag in flags):
                raise ValueError("monitor flags")
            value = (risk, any(flags))
        out.append((available, hi, value))
        last_end, last_available = hi, available
    return out


def choose(wheel, bridge, monitor, age_ns, envelope):
    # No latest-wheel fallback is allowed to reset the inertial anchor.
    # Both estimates retain their provenance; a blend is a dependent prediction.
    if bridge is not None and (age_ns <= 0 or age_ns > MAX_BRIDGE_AGE_NS or
                               not math.isfinite(envelope) or not 0 < envelope <= .5):
        bridge = None
    out = dict(wheel=wheel, gyro_coast=bridge, equal=None, adaptive=None, guarded=None,
               weight=None, reason="no_support")
    if wheel is None or bridge is None:
        if wheel is not None:
            out.update(adaptive=wheel, reason="wheel_kinematic_only")
            # Unknown traction, no claim of full observed velocity.
            if monitor is not None and not monitor[1]:
                out["guarded"] = wheel
        elif bridge is not None:
            out.update(adaptive=bridge, guarded=bridge, weight=1., reason="bounded_prediction_only")
        return out

    blend = lambda w: [(1-w)*a+w*b for a, b in zip(wheel, bridge)]
    out["equal"] = blend(.5)
    if monitor is None:
        out.update(adaptive=wheel, weight=0., reason="monitor_unknown")
        return out

    risk, disagreement = monitor
    # Provisional scale, fixed before looking at per-anchor error. Age and the
    # uncertainty envelope reduce preference for inertial propagation.
    age = age_ns/MAX_BRIDGE_AGE_NS
    risk_weight = .2 + .65*(risk-1.)/15.
    if disagreement:
        risk_weight = max(risk_weight, .65)
    weight = min(.85, risk_weight)*max(.15, 1.-.55*age-.35*envelope/.5)
    out.update(adaptive=blend(weight), weight=weight,
               reason="disagreement" if disagreement else "maneuver_risk")
    # An alternate conservative policy abstains when disagreement is detected:
    # these are correlated hypotheses, not independent fault-identifying votes.
    if not disagreement:
        out["guarded"] = out["adaptive"]
    return out


def predict(predictions, wheels, windows):
    wt = [r[0] for r in wheels]
    mt = [r[0] for r in windows]
    seen = set()
    out = []
    for p in predictions:
        anchor, target, age = p["anchor_ns"], p["stamp_ns"], p["horizon_ns"]
        key = (p["kind"], anchor, age)
        if key in seen or key[0] not in KINDS or age not in HORIZONS or target-anchor != age:
            raise ValueError("prediction identity")
        seen.add(key)
        i = bisect.bisect_right(wt, target)-1
        w = [wheels[i][1], 0.] if i >= 0 and target-wt[i] <= MAX_WHEEL_AGE_NS else None
        j = bisect.bisect_right(mt, target)-1
        m = windows[j][2] if j >= 0 and target-windows[j][1] <= MAX_MONITOR_AGE_NS else None
        b = None
        available = target
        envelope = 0.
        if p["valid"]:
            available = p["available_ns"]
            if not target <= available <= target+20_000_000:
                raise ValueError("invalid prediction availability")
            b = [p["vx"], p["vy"]]
            envelope = p["error_budget_m_s"]
            if not all(math.isfinite(x) for x in b):
                raise ValueError("invalid velocity")
        row = choose(w, b, m, age, envelope)
        out.append(dict(row, kind=key[0], anchor_ns=anchor, horizon_ns=age, stamp_ns=target,
                        available_ns=available, monitor_end_ns=windows[j][1] if m is not None else None))
    return out


def evaluate(rows, truth):
    from evaluator import validate
    validate(truth, True)
    ts = [r["stamp_ns"] for r in truth]
    return [dict(r, reference=ref_velocity(truth, ts, r["stamp_ns"])) for r in rows]


def metrics(rows, mode):
    errors = [math.dist(r[mode], r["reference"]) for r in rows
              if r[mode] is not None and r["reference"] is not None]
    return dict(matched=len(errors), available=sum(r[mode] is not None for r in rows),
                rmse_m_s=math.sqrt(sum(e*e for e in errors)/len(errors)) if errors else None)


def summarize(rows):
    result = {}
    for kind in KINDS:
        result[kind] = {}
        for h in HORIZONS:
            subset = [r for r in rows if r["kind"] == kind and r["horizon_ns"] == h]
            pairwise = {}
            for candidate in ("adaptive", "guarded", "equal"):
                for baseline in ("wheel", "gyro_coast"):
                    common = [r for r in subset if r[candidate] is not None and
                              r[baseline] is not None and r["reference"] is not None]
                    pairwise[candidate+"_vs_"+baseline] = dict(
                        common=len(common), candidate=metrics(common,candidate),
                        baseline=metrics(common,baseline))
            result[kind][str(h)] = dict(requested=len(subset), all_support={m:metrics(subset,m) for m in MODES},
                pairwise=pairwise, reasons={k:sum(r["reason"]==k for r in subset)
                                           for k in sorted({r["reason"] for r in subset})})
    return result


def main():
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=("predict","evaluate","aggregate"))
    for arg in ("raw","windows","predictions","truth","root","output"):
        p.add_argument("--"+arg, type=Path, required=arg=="output")
    a = p.parse_args()
    if a.mode == "predict":
        rows = predict(load(a.predictions), wheel_rows(a.raw), monitor_rows(load(a.windows)))
        a.output.write_text("".join(json.dumps(r,allow_nan=False)+"\n" for r in rows))
        return
    if a.mode == "evaluate":
        rows = evaluate(load(a.predictions), load(a.truth))
        a.output.write_text("".join(json.dumps(r,allow_nan=False)+"\n" for r in rows))
        return
    captures = {n:load(a.root/f"adaptive-{n}"/"evaluated.jsonl") for n in CAPTURES}
    if any(not r for r in captures.values()):
        raise ValueError("empty capture")
    result = dict(scope="exploratory endpoint prediction, not independent sensor or full trajectory; fixed provisional policy",
                  captures={n:summarize(r) for n,r in captures.items()},
                  treatments={t:summarize([x for n,r in captures.items() if n.rsplit("-",1)[0]==t for x in r])
                              for t in ("dry","low","asymmetric")},
                  pooled=summarize([x for r in captures.values() for x in r]))
    a.output.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
    print("ADAPTIVE_VELOCITY",json.dumps(result["pooled"],allow_nan=False),flush=True)


if __name__ == "__main__":
    main()
