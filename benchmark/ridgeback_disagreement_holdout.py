"""Score the frozen #110 detector on an independent measured Gazebo route."""
import argparse
import bisect
import hashlib
import json
from pathlib import Path

from ridgeback_lateral_disagreement import (
    CAL_S, LIDARS, NS, PAIR_MAX_NS, read_events, replay, score,
)
from ridgeback_lateral_fault import inject

# Obtained on calibration_arena/cross_loop seed 3 before this holdout.
THRESHOLD_MPS = .02
RECORDING_SHA = "3be21fdb5f3cc4ab1f84dc894dca5c08b81b828a1aaec58b41d1bfb0e4452d3d"
EVENTS_SHA = "3877b26316a160e912f63a0a1776fd5d5fda646a8c75b7e825c29896e0e471b7"


def change_lidar(pairs, src, lo, hi, bias=None):
    """Edit only the nominated RF2O twist component, or remove overlapping pairs."""
    data = pairs[src]
    if bias is None:
        edited = [p for p in data if not (p.start < hi and p.end > lo)]
    else:
        edited = [p._replace(vy=p.vy+bias) if lo <= p.start < p.end <= hi else p for p in data]
    return {**pairs, src: edited}


def common_rows(nominal, modified):
    """Exact matched publication/start/end and usable in both, no time interpolation."""
    usable = {r[:3]: r for r in modified if r[3] is not None}
    same = [r for r in nominal if r[3] is not None and r[:3] in usable]
    return same, [usable[r[:3]] for r in same]


def gap_counts(rows, ticks, lo, hi):
    """Clock-level coverage from original #110 age semantics; no synthetic zero."""
    published = [r[0] for r in rows]
    available = unavailable = 0
    first = None
    for now in ticks[bisect.bisect_left(ticks, lo):bisect.bisect_left(ticks, hi)]:
        idx = bisect.bisect_right(published, now)-1
        if idx >= 0 and rows[idx][3] is not None and now-rows[idx][2] <= PAIR_MAX_NS:
            available += 1
        else:
            unavailable += 1
            if first is None:
                first = (now-lo)/NS
    recovery = next(((r[0]-hi)/NS for r in rows if r[0] >= hi and r[3] is not None), None)
    return dict(available_ticks=available, unavailable_ticks=unavailable,
                first_unavailable_s=first, first_usable_pair_after_gap_s=recovery)


def run(raw, anchor):
    wheels, pairs, ticks = read_events(raw)
    base, base_health = replay(wheels, pairs, ticks)
    if any(not base[k] for k in LIDARS):
        raise ValueError("holdout lacks either signed physical RF2O stream")
    at = lambda seconds: anchor + seconds*NS
    floor = at(CAL_S)
    wheel_windows = [(at(40), at(45), .2), (at(65), at(70), -.2)]
    biased, counts = inject(raw, wheel_windows)
    fw, fp, ft = read_events(biased)
    if (fp, ft) != (pairs, ticks):
        raise ValueError("wheel injection changed LiDAR intervals or the clock")
    report = dict(threshold_mps=THRESHOLD_MPS, score_floor_ns=floor,
                  wheel_injected_samples=counts, cases={})

    def evaluate(name, replayed, health, windows=(), gaps=None):
        case = report["cases"][name] = {}
        for src in LIDARS:
            modified = replayed[src]
            reference, paired = common_rows(base[src], modified)
            if not paired:
                raise ValueError(f"no common intervals: {name} {src}")
            # Score original complete traces first so a dropped pair never disappears
            # from the streak semantics; common pairs are for paired residual stats.
            full = score(modified, THRESHOLD_MPS, windows, floor)
            item = dict(score=full, health=health[src], common_usable_pairs=len(paired))
            for i, (lo, hi, _) in enumerate(windows):
                deltas = [m[3]-n[3] for n, m in zip(reference, paired)
                          if lo <= m[1] < m[2] <= hi and m[0] < hi]
                if not deltas:
                    raise ValueError(f"empty common fault window: {name} {src}")
                full["faults"][i]["exact_common_interior_pairs"] = len(deltas)
                full["faults"][i]["mean_paired_residual_change_mps"] = sum(deltas)/len(deltas)
            if gaps:
                item["gap_health"] = gap_counts(modified, ticks, *gaps)
            case[src] = item

    evaluate("nominal", base, base_health)
    evaluate("wheel_vy_bias", *replay(fw, fp, ft), wheel_windows)
    for src in LIDARS:
        # Same fixed challenge magnitudes; corrupt one measured sensor at a time.
        windows = [(at(100), at(105), .2), (at(125), at(130), -.2)]
        stressed = pairs
        for lo, hi, bias in windows:
            stressed = change_lidar(stressed, src, lo, hi, bias)
        evaluate(f"{src}_vy_bias", *replay(wheels, stressed, ticks), windows)
        gap = (at(150), at(153))
        stressed = change_lidar(pairs, src, *gap)
        if len(stressed[src]) == len(pairs[src]):
            raise ValueError("gap injection did not remove a measured pair")
        evaluate(f"{src}_gap", *replay(wheels, stressed, ticks), gaps=gap)
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("capture", "replay_archive", "output"):
        p.add_argument(name, type=Path)
    a = p.parse_args()
    manifest, = a.capture.rglob("recording.json")
    events, = a.replay_archive.rglob("events.json")
    recording, meta = [json.loads(f.read_text()) for f in (manifest, events)]
    event_csv = events.with_suffix(".csv")
    sha = lambda f: hashlib.sha256(f.read_bytes()).hexdigest()
    if (sha(manifest) != RECORDING_SHA or sha(event_csv) != EVENTS_SHA
            or meta["recording_sha256"] != RECORDING_SHA or meta["events_sha256"] != EVENTS_SHA
            or recording["robot"] != "ridgeback" or meta["robot"] != "ridgeback"
            or recording["seed"] != 2 or meta["seed"] != 2):
        raise ValueError("wrong holdout capture/replay provenance")
    if len({meta["sources"][k]["physical_id"] for k in ("wheel", *LIDARS)}) != 3:
        raise ValueError("wheel and RF2O must come from distinct physical sources")
    report = run(event_csv.read_text(), recording["motion_start_ns"])
    report.update(route="warehouse/serpentine", seed=2, capture_run=46896529743,
                  capture_job=144365820695, recording_sha256=RECORDING_SHA,
                  events_sha256=EVENTS_SHA, motion_anchor_ns=recording["motion_start_ns"])
    result = json.dumps(report, indent=2, allow_nan=False) + "\n"
    a.output.write_text(result)
    print(result, end="")


if __name__ == "__main__":
    main()
