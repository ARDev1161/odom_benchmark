"""Offline Ridgeback wheel-vs-RF2O lateral interval disagreement, not an estimator."""
import argparse
import bisect
from collections import Counter
import csv
import hashlib
import io
import json
import math
from pathlib import Path
from typing import NamedTuple

from ridgeback_lateral_fault import HEADER, inject

NS = 1_000_000_000
LIDARS = ("lidar2d_0_laser", "lidar2d_1_laser")
WHEEL_MAX_NS = 150_000_000
PAIR_MAX_NS = 300_000_000
# Fixed before fault scoring, matching the existing replay's age bounds.
# First 30s for calibration; three consecutive same-sign exceedances for an alarm.
CAL_S = 30
MIN_CAL = 20
RUN = 3


class Wheel(NamedTuple):
    stamp: int
    vx: float
    vy: float
    wz: float


class Pair(NamedTuple):
    start: int
    end: int
    vx: float
    vy: float
    wz: float


def twist_delta(vx, vy, wz, dt):
    h = wz * dt
    if abs(h) < 1e-7:
        a, b = 1-h*h/6, h/2-h**3/24
    else:
        a, b = math.sin(h)/h, (1-math.cos(h))/h
    return dt*(a*vx-b*vy), dt*(b*vx+a*vy), h


def integrate(wheels, start, end, stamps=None):
    """Zero-order hold; integrate same base origin in base_link at pair start."""
    if stamps is None:
        stamps = [w.stamp for w in wheels]
    i = bisect.bisect_right(stamps, start) - 1
    t, y, heading = start, 0., 0.
    while t < end:
        if i < 0:
            return None
        w = wheels[i]
        stop = min(end, stamps[i+1]) if i+1 < len(stamps) else end
        if stop-w.stamp > WHEEL_MAX_NS:
            return None
        dx, dy, dh = twist_delta(w.vx, w.vy, w.wz, (stop-t)/NS)
        y += math.sin(heading)*dx + math.cos(heading)*dy
        heading += dh
        t, i = stop, i+1
    return y


def read_events(text):
    reader = csv.DictReader(io.StringIO(text))
    if reader.fieldnames != HEADER.split(","):
        raise ValueError("unexpected event header")
    wheel, pairs, ticks = [], {key: [] for key in LIDARS}, []
    last, cutoff = {}, 0
    for row in reader:
        src, model = row["source"], row["model"]
        end, start = int(row["stamp_ns"]), int(row["start_ns"])
        if end <= last.get(src, 0) or end < cutoff or (ticks and end == ticks[-1]):
            raise ValueError("event or clock order")
        cutoff, last[src] = end, end
        if src == "clock" and model == "clock" and start == 0:
            ticks.append(end)
        elif src == "imu" and model == "gyro_z" and start == 0:
            continue  # raw gyro has no independent translational observation
        else:
            v = [float(row[k]) for k in ("vx", "vy", "wz")]
            if not all(map(math.isfinite, v)):
                raise ValueError("non-finite twist")
            if src == "wheel" and model == "wheel_planar_twist" and start == 0:
                wheel.append(Wheel(end, *v))
            elif src in pairs and model == "lidar_twist_se2" and 50_000_000 <= end-start <= 200_000_000:
                if pairs[src] and start <= pairs[src][-1].end:
                    raise ValueError("overlapping lidar intervals")
                pairs[src].append(Pair(start, end, *v))
            else:
                raise ValueError("unexpected measurement model")
    return wheel, pairs, ticks


def replay(wheel, pairs, ticks):
    """At each archive clock tick, consume only pair ends at/before that tick.

    Emit each pair exactly once. Health is clock-level; a still-fresh pair
    cannot contribute another alarm vote. Unusable emissions break the streak.
    """
    trace, health = {}, {}
    stamps = [w.stamp for w in wheel]
    for src in LIDARS:
        rows = []
        hist = Counter(dict.fromkeys(("available", "no_pair", "stale_pair", "wheel_uncovered"), 0))
        data = pairs[src]
        index, value = 0, None
        for now in ticks:
            while index < len(data) and data[index].end <= now:
                p = data[index]
                index += 1
                value = None
                if now-p.end <= PAIR_MAX_NS:
                    y = integrate(wheel, p.start, p.end, stamps)
                    if y is not None:
                        ly = twist_delta(p.vx, p.vy, p.wz, (p.end-p.start)/NS)[1]
                        value = (y-ly)/((p.end-p.start)/NS)
                rows.append((now, p.start, p.end, value))
            if not index:
                status = "no_pair"
            elif now-data[index-1].end > PAIR_MAX_NS:
                status = "stale_pair"
            else:
                status = "available" if value is not None else "wheel_uncovered"
            hist[status] += 1
        trace[src] = rows
        health[src] = dict(hist)
    return trace, health


def score(rows, threshold, windows, floor):
    """Fault annotations never enter the replay or run-length thresholding."""
    segments = [dict(start_ns=lo, end_ns=hi, bias_mps=b,
                     usable_pairs=0, alarms=0, first_alarm_latency_s=None)
                for lo, hi, b in windows]
    false_votes = usable = false_episodes = count = 0
    above, previous_sign = False, 0
    last_end, last_emission = 0, 0
    for now, start, end, value in rows:
        if start < floor:
            continue
        sign = 0 if value is None or abs(value) <= threshold else (1 if value > 0 else -1)
        if not sign or sign != previous_sign or now-last_emission > PAIR_MAX_NS or start-last_end > PAIR_MAX_NS:
            above, count = False, 0
        count += bool(sign)
        active = count >= RUN
        hit = next((s for s in segments if s["start_ns"] <= now < s["end_ns"]), None)
        overlaps = any(start < hi and end > lo for lo, hi, _ in windows)
        if hit is not None:
            hit["usable_pairs"] += value is not None
            if active:
                hit["alarms"] += 1
                if hit["first_alarm_latency_s"] is None:
                    hit["first_alarm_latency_s"] = (now-hit["start_ns"])/NS
        elif not overlaps and value is not None:
            usable += 1
            false_votes += active
            false_episodes += active and not above
        above, previous_sign = active, sign
        last_end, last_emission = end, now
    return dict(usable_nonfault_pairs=usable, false_alarm_pairs=false_votes,
                false_alarm_episodes=false_episodes, faults=segments)


def residual_stats(values):
    samples = sorted(map(abs, values))
    if not samples:
        return None
    return dict(n=len(samples), abs_p95_mps=samples[math.ceil(.95*len(samples))-1],
                abs_max_mps=samples[-1], rmse_mps=math.sqrt(sum(x*x for x in samples)/len(samples)))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("capture", type=Path)
    p.add_argument("replay_archive", type=Path)
    p.add_argument("out", type=Path)
    a = p.parse_args()
    manifest, = a.capture.rglob("recording.json")
    events, = a.replay_archive.rglob("events.json")
    rec, meta = [json.loads(f.read_text()) for f in (manifest, events)]
    sha = lambda f: hashlib.sha256(f.read_bytes()).hexdigest()
    event_csv = events.with_suffix(".csv")
    if (rec["robot"] != "ridgeback" or meta["robot"] != "ridgeback"
            or sha(manifest) != meta["recording_sha256"]
            or sha(event_csv) != meta["events_sha256"]):
        raise ValueError("capture/replay provenance")
    physical = meta["sources"]
    if len({physical[key]["physical_id"] for key in ("wheel", *LIDARS)}) != 3:
        raise ValueError("wheel and RF2O must have distinct physical sources")
    anchor = rec["motion_start_ns"]
    if meta.get("evaluation_window_start_ns") not in (None, anchor):
        raise ValueError("capture clock mismatch")
    cutoff = anchor + CAL_S*NS
    windows = [(anchor+40*NS, anchor+45*NS, .2), (anchor+65*NS, anchor+70*NS, -.2)]
    raw = event_csv.read_text()
    biased, fault_counts = inject(raw, windows)
    nominal_inputs = read_events(raw)
    fault_inputs = read_events(biased)
    if nominal_inputs[1:] != fault_inputs[1:]:
        raise ValueError("challenge changed lidar or archive clock")
    nominal, nominal_health = replay(*nominal_inputs)
    fault, fault_health = replay(*fault_inputs)
    report = dict(capture_sha256=sha(manifest), events_sha256=sha(event_csv),
                  lidar_producer_status=meta.get("lidar_pair_status"),
                  anchor_ns=anchor, calibration_end_ns=cutoff,
                  wheel_max_age_ns=WHEEL_MAX_NS, pair_max_age_ns=PAIR_MAX_NS,
                  consecutive_required=RUN, fault_wheel_samples=fault_counts, sources={})
    for src in LIDARS:
        cal = [v for now, start, _, v in nominal[src]
               if anchor <= start and now < cutoff and v is not None]
        stats = residual_stats(cal)
        item = dict(calibration=stats, health_nominal=nominal_health[src],
                    health_fault=fault_health[src])
        report["sources"][src] = item
        if len(cal) < MIN_CAL:
            item["status"] = "insufficient_nominal_pairs"
            continue
        threshold = max(.02, stats["abs_max_mps"])  # engineering floor, not fit to fault labels
        item.update(status="scored", threshold_mps=threshold,
                    nominal=score(nominal[src], threshold, [], cutoff),
                    biased=score(fault[src], threshold, windows, cutoff))
        for label in ("missing_lidar", "lidar_gap", "wheel_gap"):
            wheel, lidars, ticks = nominal_inputs
            stress = ({**lidars, src: []} if label == "missing_lidar" else lidars)
            lo, hi = anchor + 35*NS, anchor + 38*NS
            if label == "lidar_gap":
                stress = {**lidars, src: [p for p in lidars[src] if not (p.start < hi and p.end > lo)]}
            if label == "wheel_gap":
                wheel = [w for w in wheel if not lo <= w.stamp < hi]
            stress_trace, stress_health = replay(wheel, stress, ticks)
            item[label] = dict(health=stress_health[src], score=score(stress_trace[src], threshold, [], cutoff))
        for r in item["biased"]["faults"]:
            lo, hi = r["start_ns"], r["end_ns"]
            for label, trace in (("nominal_residual", nominal[src]), ("fault_residual", fault[src])):
                r[label] = residual_stats(v for now, start, end, v in trace
                                          if lo <= start < end <= hi and now < hi and v is not None)
    a.out.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    print(a.out.read_text(), end="")


if __name__ == "__main__":
    main()
