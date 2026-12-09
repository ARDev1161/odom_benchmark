"""Offline SE(2) attribution using same-stamped axle twists and separate truth."""
import argparse
from bisect import bisect_right
import json
import math
import statistics
from pathlib import Path

from evaluator import load, validate, yaw


def index_twists(rows):
    result = {}
    previous = None
    for row in rows:
        stamp = row["stamp_ns"]
        if type(stamp) is not int or (previous is not None and stamp <= previous):
            raise ValueError("twist timestamps must strictly increase")
        if type(row.get("valid")) is not bool:
            raise ValueError("twist validity required")
        if row["valid"] and not all(math.isfinite(row[k]) for k in ("vx", "vy", "yaw_rad")):
            raise ValueError("non-finite valid twist or heading")
        result[stamp] = row
        previous = stamp
    return result


def world_velocity(row, heading):
    c, s = math.cos(heading), math.sin(heading)
    return c * row["vx"] - s * row["vy"], s * row["vx"] + c * row["vy"]


def audit(truth, estimates, max_gap_ns):
    validate(truth, truth=True)
    if len(truth) < 2 or len(estimates) < 2 or max_gap_ns <= 0:
        raise ValueError("need two or more truth samples and estimates, and a positive gap bound")
    modes = {name: index_twists(rows) for name, rows in estimates.items()}
    results = {}
    grid = [r["stamp_ns"] for r in truth]
    invalid = {n: [t for t, row in rows.items() if not row["valid"]]
               for n, rows in modes.items()}
    for name, rows in modes.items():
        valid = [stamp for stamp, row in rows.items()
                 if grid[0] <= stamp <= grid[-1] and row["valid"]]
        results[name] = dict(valid_grid_samples=sum(t in rows and rows[t]["valid"] for t in grid),
                             max_valid_gap_ns=max((b - a for a, b in zip(valid, valid[1:])), default=None),
                             distance_m=0.0, forward_error_m=0.0,
                             squared={"own_heading": [], "shared_heading": []})
    segments, supported_ns, intervals, distance = 0, 0, 0, 0.0
    accum = None
    for left, right in zip(truth, truth[1:]):
        a, b = left["stamp_ns"], right["stamp_ns"]
        dt_ns = b - a
        if dt_ns > max_gap_ns or any(
            a not in stream or b not in stream or not stream[a]["valid"] or not stream[b]["valid"]
            for stream in modes.values()
        ):
            accum = None
            continue
        # Do not bridge invalid ticks even when they are off the truth grid.
        if any(bisect_right(stamps, a) < bisect_right(stamps, b) for stamps in invalid.values()):
            accum = None
            continue
        if accum is None:
            segments += 1
            accum = {name: {"own_heading": (0., 0.), "shared_heading": (0., 0.)}
                     for name in modes}
        supported_ns += dt_ns
        intervals += 1
        dt = dt_ns * 1e-9
        ta, tb = left["xyz"][:2], right["xyz"][:2]
        truth_delta = tuple(y - x for x, y in zip(ta, tb))
        distance += math.hypot(*truth_delta)
        yaw_a, yaw_b = yaw(left["quat_xyzw"]), yaw(right["quat_xyzw"])
        delta_yaw = math.atan2(math.sin(yaw_b - yaw_a), math.cos(yaw_b - yaw_a))
        mid_yaw = yaw_a + delta_yaw / 2
        forward_truth = math.cos(mid_yaw) * truth_delta[0] + math.sin(mid_yaw) * truth_delta[1]
        for name, stream in modes.items():
            ra, rb = stream[a], stream[b]
            stats = results[name]
            speed_a, speed_b = math.hypot(ra["vx"], ra["vy"]), math.hypot(rb["vx"], rb["vy"])
            stats["distance_m"] += dt / 2 * (speed_a + speed_b)
            stats["forward_error_m"] += dt / 2 * (ra["vx"] + rb["vx"]) - forward_truth
            for label, ya, yb in (("own_heading", ra["yaw_rad"], rb["yaw_rad"]),
                                  ("shared_heading", yaw_a, yaw_b)):
                va, vb = world_velocity(ra, ya), world_velocity(rb, yb)
                error = tuple(e + dt / 2 * (v + w) - d
                              for e, v, w, d in zip(accum[name][label], va, vb, truth_delta))
                accum[name][label] = error
                stats["squared"][label].append(sum(e * e for e in error))
    for stats in results.values():
        if not intervals:
            stats["forward_error_m"] = None
        stats["distance_error_m"] = stats.pop("distance_m") - distance if intervals else None
        for label, sq in stats.pop("squared").items():
            stats[f"{label}_rmse_m"] = math.sqrt(statistics.fmean(sq)) if sq else None
    return dict(common_intervals=intervals, segment_count=segments,
                support_fraction=supported_ns / (truth[-1]["stamp_ns"] - truth[0]["stamp_ns"]),
                truth_distance_m=distance, modes=results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--truth", type=Path, required=True)
    parser.add_argument("--estimate", metavar="NAME=PATH", action="append", required=True)
    parser.add_argument("--max-gap-ns", type=int, required=True)
    args = parser.parse_args()
    estimates = {}
    try:
        for item in args.estimate:
            name, path = item.split("=", 1)
            if not name or name in estimates:
                raise ValueError("estimate names must be nonempty and unique")
            estimates[name] = load(Path(path))
        print(json.dumps(audit(load(args.truth), estimates, args.max_gap_ns), indent=2, allow_nan=False))
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
