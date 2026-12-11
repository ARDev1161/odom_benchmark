"""Offline association only. Physical contact labels never enter the frozen detector."""
import argparse
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
import json
from pathlib import Path

from ridgeback_disagreement_holdout import THRESHOLD_MPS
from ridgeback_lateral_disagreement import (CAL_S, LIDARS, NS, PAIR_MAX_NS, RUN, read_events, replay)
from ridgeback_material_slip import SIDE, SIGN, project

STEP = 2_000_000


def associate(rows, floor):
    previous_sign = count = last_end = last_now = 0
    for now, start, end, value in rows:
        if start < floor:
            continue
        sign = 0 if value is None or abs(value) <= THRESHOLD_MPS else (1 if value > 0 else -1)
        if not sign or sign != previous_sign or now-last_now > PAIR_MAX_NS or start-last_end > PAIR_MAX_NS:
            count = 0
        count += bool(sign)
        yield now, start, end, value, None if value is None else count >= RUN
        last_now, last_end, previous_sign = now, end, sign


def label_interval(stamps, labels, start, end, step=STEP):
    lo, hi = bisect_right(stamps, start), bisect_right(stamps, end)
    if True in labels[lo:hi]:
        return True
    if hi == lo or stamps[lo]-start > step or end-stamps[hi-1] >= step:
        return None
    if any(b-a != step for a, b in zip(stamps[lo:hi-1], stamps[lo+1:hi])):
        return None
    return None if None in labels[lo:hi] else False


def labels_from_capture(path):
    steps, last, prev_contact = defaultdict(dict), {}, {}
    with path.open() as f:
        for line in f:
            r = json.loads(line)
            wheel, tick, t = r["leg"], int(r["tick"]), int(r["stamp_ns"])
            if wheel not in SIDE or tick <= last.get(wheel, -1):
                raise ValueError("native wheel or tick")
            last[wheel] = tick
            if wheel in steps[t]:
                raise ValueError("duplicate native wheel at stamp")
            steps[t][wheel] = None
            if r["state"] not in ("contact", "contact_no_twist"):
                continue
            persist = prev_contact.get(wheel) == tick-1
            prev_contact[wheel] = tick
            if not persist:
                continue
            values = []
            for p, n in r["points"]:
                try:
                    v, _ = project(r.get("linear", []), r.get("angular", []), r.get("origin", []), p, n, r.get("drive", []))
                    values.append(abs(v))
                except ValueError:
                    continue
            if values:
                steps[t][wheel] = max(values) > SIGN
    stamps = sorted(steps)
    if any((b-a) % STEP for a, b in zip(stamps, stamps[1:])):
        raise ValueError("native stamps not on one simulation lattice")
    labels = []
    for t in stamps:
        values = steps[t].values()
        labels.append(True if True in values else False if len(values) == len(SIDE) and None not in values else None)
    return stamps, labels


def update(counts, real, alarm):
    state = "unknown" if real is None else "positive" if real else "negative"
    verdict = "unavailable" if alarm is None else "alarm" if alarm else "clear"
    counts[state+"_"+verdict] += 1


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for key in ("recording", "events", "native", "output"):
        p.add_argument(key, type=Path)
    a = p.parse_args()
    rec = json.loads(a.recording.read_text())
    anchor, end = rec["motion_start_ns"], rec["motion_end_ns"]
    floor = anchor+CAL_S*NS
    if rec.get("command_prelude_s") != 32 or end-anchor != 42*NS:
        raise ValueError("wrong frozen capture window")
    wheels, pairs, clocks = read_events(a.events.read_text())
    traces, health = replay(wheels, pairs, clocks)
    stamps, labels = labels_from_capture(a.native)
    start = anchor+32*NS
    picked = [(s,l) for s,l in zip(stamps,labels) if start <= s < end]
    if not picked or picked[0][0]-start >= STEP or end-picked[-1][0] > STEP:
        raise ValueError("native and recorder clock overlap insufficient")
    episodes = []
    for t, label in picked:
        if label is not True:
            continue
        if episodes and t == episodes[-1][-1]+STEP:
            episodes[-1][1] = t
        else:
            episodes.append([t,t])
    result = dict(capture_anchor_ns=anchor, frozen_floor_ns=floor, command_start_ns=start,
                  capture_end_ns=end, material_step_ns=STEP,
                  truth_ticks=dict(Counter(str(l) for _,l in picked)), material_episodes=len(episodes),
                  sources={})
    for k in LIDARS:
        joined = list(associate(traces[k], floor))
        in_route = [r for r in joined if start <= r[1] < r[2] <= end and r[0] <= end]
        if not in_route:
            raise ValueError("missing route emissions for "+k)
        interval, clock = Counter(), Counter()
        alarm_intervals = []
        positive_coverage = []
        alarms_emitted = []
        for now, lo, hi, value, alarm in in_route:
            real = label_interval(stamps, labels, lo, hi)
            update(interval, real, alarm)
            if alarm is not None:
                positive_coverage.append((lo,hi))
            if alarm:
                alarm_intervals.append((lo,hi))
                alarms_emitted.append(now)
        times = [r[0] for r in joined]
        for t in clocks:
            if not start <= t < end:
                continue
            pi = bisect_right(times,t)-1
            s = bisect_left(stamps,t)
            real = labels[s] if s<len(stamps) and stamps[s]==t else None
            alarm = joined[pi][4] if pi>=0 and t-joined[pi][2]<=PAIR_MAX_NS else None
            update(clock, real, alarm)
        overlaps = lambda window, intervals: any(lo < window[1]+STEP and hi >= window[0] for lo,hi in intervals)
        result["sources"][k] = dict(physical_pairs=len(pairs[k]), wheel_samples=len(wheels),
                                    clock_health_all=health[k], interval_counts=dict(interval),
                                    clock_counts=dict(clock),
                                    overlap_alarm_episodes=sum(overlaps(w,alarm_intervals) for w in episodes),
                                    overlap_usable_episodes=sum(overlaps(w,positive_coverage) for w in episodes),
                                    alarm_pair_emissions=len(alarms_emitted),
                                    max_pair_end_to_emission_ns=max(now-hi for now,_,hi,_,_ in in_route),
                                    first_pair_start_ns=in_route[0][1], last_pair_end_ns=in_route[-1][2])
    a.output.write_text(json.dumps(result, indent=2)+"\n")
    print(a.output.read_text())


if __name__ == "__main__":
    main()
