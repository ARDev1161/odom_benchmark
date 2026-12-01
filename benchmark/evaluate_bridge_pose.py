"""Anchor-relative planar displacement evaluation; truth is evaluator-only.

Baselines integrate raw encoder rates, with encoder yaw or raw gyro yaw.
All reported comparisons use identical anchors and endpoints; no fitted pose
alignment or truth-derived estimator input. Raw stream interpolation is bounded
and offline; this is a segment-error experiment, not online fusion.
"""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path

from evaluator import load, validate, interpolate, yaw
from evaluate_bridge import HORIZONS
from aggregate_bridge import CAPTURES, ATTITUDES, KINDS


def rot(angle, v):
    c, s = math.cos(angle), math.sin(angle)
    return c*v[0]-s*v[1], s*v[0]+c*v[1]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Stream:
    def __init__(self, rows, max_gap):
        self.rows = rows
        self.times = [t for t, _ in rows]
        self.max_gap = max_gap
        if len(rows) < 2 or any(b <= a for a, b in zip(self.times, self.times[1:])):
            raise ValueError("invalid stream order")
        if any(not all(math.isfinite(x) for x in v) for _, v in rows):
            raise ValueError("nonfinite stream")

    def at(self, t):
        i = bisect.bisect_left(self.times, t)
        if i < len(self.times) and self.times[i] == t:
            return self.rows[i][1]
        if i == 0 or i == len(self.times):
            return None
        lo, hi = self.times[i-1], self.times[i]
        if hi-lo > self.max_gap:
            return None
        u = (t-lo)/(hi-lo)
        return tuple(a+u*(b-a) for a, b in zip(self.rows[i-1][1], self.rows[i][1]))

    def supports(self, lo, hi):
        if self.at(lo) is None or self.at(hi) is None:
            return False
        first = max(0, bisect.bisect_right(self.times, lo)-1)
        last = bisect.bisect_left(self.times, hi)
        return all(self.times[i+1]-self.times[i] <= self.max_gap
                   for i in range(first, last))

    def interior(self, lo, hi):
        return self.times[bisect.bisect_right(self.times, lo):bisect.bisect_left(self.times, hi)]


def raw_streams(path):
    wheel, gyro = [], []
    with path.open() as f:
        for r in csv.DictReader(f):
            t = int(r["stamp_ns"])
            if r["kind"] == "wheel":
                l, rr = .033*float(r["v0"]), .033*float(r["v1"])
                wheel.append((t, ((l+rr)/2., (rr-l)/.287)))
            elif r["kind"] == "imu":
                gyro.append((t, (float(r["v0"]),)))
    return Stream(wheel, 60_000_000), Stream(gyro, 20_000_000)


def integrate(wheel, gyro, lo, hi):
    if hi <= lo or not wheel.supports(lo, hi) or (gyro is not None and not gyro.supports(lo, hi)):
        return None
    grid = sorted({lo, hi, *wheel.interior(lo, hi),
                   *(gyro.interior(lo, hi) if gyro is not None else [])})
    x = y = angle = 0.
    for a, b in zip(grid, grid[1:]):
        dt = (b-a)*1e-9
        va, wa = wheel.at(a)
        vb, wb = wheel.at(b)
        if gyro is not None:
            wa, wb = gyro.at(a)[0], gyro.at(b)[0]
        next_angle = angle + .5*dt*(wa+wb)
        ax, ay = rot(angle, (va, 0.))
        bx, by = rot(next_angle, (vb, 0.))
        x += .5*dt*(ax+bx)
        y += .5*dt*(ay+by)
        angle = next_angle
    return [x, y, angle]


def reference(truth, times, lo, hi):
    a, b = (interpolate(truth, times, t, 60_000_000) for t in (lo, hi))
    if a is None or b is None:
        return None
    h = yaw(a["quat_xyzw"])
    x, y = rot(-h, tuple(b["xyz"][i]-a["xyz"][i] for i in (0, 1)))
    return [x, y, wrap(yaw(b["quat_xyzw"])-h)]


def evaluate(truth, wheel, gyro, predictions):
    validate(truth, True)
    times = [r["stamp_ns"] for r in truth]
    rows, keys = [], set()
    for p in predictions:
        lo, hi, horizon = p["anchor_ns"], p["stamp_ns"], p["horizon_ns"]
        key = (p["kind"], lo, horizon)
        if key in keys or key[0] not in KINDS or horizon not in HORIZONS or hi-lo != horizon:
            raise ValueError("prediction identity")
        keys.add(key)
        bridge = None
        if p["valid"]:
            if not hi <= p["available_ns"] <= hi+20_000_000:
                raise ValueError("prediction availability")
            bridge = [p[k] for k in ("dx_m", "dy_m", "dyaw_rad")]
            if not all(math.isfinite(x) for x in bridge):
                raise ValueError("nonfinite prediction")
        rows.append(dict(kind=key[0], anchor_ns=lo, horizon_ns=horizon,
                         truth=reference(truth, times, lo, hi), bridge=bridge,
                         wheel=integrate(wheel, None, lo, hi),
                         wheel_gyro=integrate(wheel, gyro, lo, hi)))
    return rows


def scores(rows, mode):
    paired = [r for r in rows if r["truth"] is not None and r[mode] is not None]
    e = [math.dist(r["truth"][:2], r[mode][:2]) for r in paired]
    a = [wrap(r[mode][2]-r["truth"][2]) for r in paired]
    rmse = lambda values: math.sqrt(sum(x*x for x in values)/len(values)) if values else None
    return dict(matched=len(paired), available=sum(r[mode] is not None for r in rows),
                translation_rmse_m=rmse(e), yaw_rmse_rad=rmse(a),
                max_translation_error_m=max(e) if e else None)


MODES = ("ahrs", "gyro_coast", "wheel", "wheel_gyro")


def pair(a, g):
    def idx(rows):
        d = {(r["kind"], r["anchor_ns"], r["horizon_ns"]): r for r in rows}
        if len(d) != len(rows):
            raise ValueError("duplicate segment")
        return d
    aa, gg = idx(a), idx(g)
    if aa.keys() != gg.keys():
        raise ValueError("segment identity mismatch")
    out = []
    for key in sorted(aa):
        x, y = aa[key], gg[key]
        if any(x[k] != y[k] for k in ("truth", "wheel", "wheel_gyro")):
            raise ValueError("different reference or baseline")
        out.append(dict(x, ahrs=x["bridge"], gyro_coast=y["bridge"]))
    return out


def summarize(rows):
    result = {}
    for kind in KINDS:
        result[kind] = {}
        for h in HORIZONS:
            selected = [r for r in rows if r["kind"] == kind and r["horizon_ns"] == h]
            common = [r for r in selected if r["truth"] is not None
                      and all(r[m] is not None for m in MODES)]
            result[kind][str(h)] = dict(requested=len(selected), common_matched=len(common),
                all_support={m: scores(selected, m) for m in MODES},
                common_support={m: scores(common, m) for m in MODES})
    return result


def main():
    p = argparse.ArgumentParser()
    for arg in ("truth", "raw", "predictions", "root", "output"):
        p.add_argument("--"+arg, type=Path, required=arg=="output")
    a = p.parse_args()
    if a.root:
        captures = {}
        for name in CAPTURES:
            modes = [load(a.root / f"bridge-{name}" / f"{mode}.pose.jsonl") for mode in ATTITUDES]
            captures[name] = pair(*modes)
            if not any(all(r[m] is not None for m in MODES) and r["truth"] is not None
                       and r["kind"] == "rolling" for r in captures[name]):
                raise ValueError(f"{name}: no common rolling segments")
        result = dict(scope="anchor-relative segment error; not full-trajectory ATE or production fusion",
                      captures={k: summarize(v) for k, v in captures.items()},
                      treatments={k: summarize([r for n, v in captures.items()
                                     if n.rsplit("-", 1)[0] == k for r in v])
                                  for k in ("dry", "low", "asymmetric")},
                      pooled=summarize([r for v in captures.values() for r in v]))
        print("BRIDGE_POSE_POOLED", json.dumps(result["pooled"], allow_nan=False), flush=True)
    else:
        if not all((a.truth, a.raw, a.predictions)):
            p.error("provide truth, raw and predictions or root")
        rows = evaluate(load(a.truth), *raw_streams(a.raw), load(a.predictions))
        a.output.with_suffix(".jsonl").write_text("".join(json.dumps(r, allow_nan=False)+"\n" for r in rows))
        result = {"segments": len(rows), "bridge_available": sum(r["bridge"] is not None for r in rows)}
    a.output.write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")


if __name__ == "__main__":
    main()
