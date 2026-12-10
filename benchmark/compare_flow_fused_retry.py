"""Score paired Waffle replays on the same acquisition clock and fixed gauge."""
import argparse
import json
from pathlib import Path

from evaluate_flow import trajectory
from evaluator import load, validate


def longest_invalid(rows):
    start, longest = None, 0
    for row in rows:
        t = row["stamp_ns"]
        if not row["valid"] and start is None:
            start = t
        if row["valid"] and start is not None:
            longest = max(longest, t - start)
            start = None
    return max(longest, rows[-1]["stamp_ns"] - start) if start is not None else longest


def compare(baseline, candidate, truth, clock):
    validate(baseline)
    validate(candidate)
    if [r["stamp_ns"] for r in baseline] != clock or [r["stamp_ns"] for r in candidate] != clock:
        raise ValueError("output changed acquisition clock")
    common = [a["valid"] and b["valid"] for a, b in zip(baseline, candidate)]
    report = {}
    for key, rows in (("baseline", baseline), ("candidate", candidate)):
        report[key] = dict(
            all_valid=trajectory(truth, rows),
            common_valid=trajectory(truth, [dict(row, valid=valid) for row, valid in zip(rows, common)]),
            longest_invalid_ns=longest_invalid(rows),
        )
    report["ticks"] = len(clock)
    report["valid_both"] = sum(common)
    report["valid_only_baseline"] = sum(a["valid"] and not b["valid"] for a, b in zip(baseline, candidate))
    report["valid_only_candidate"] = sum(b["valid"] and not a["valid"] for a, b in zip(baseline, candidate))
    return report


def main():
    import csv
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("baseline", "candidate", "clock-csv", "truth", "output"):
        parser.add_argument("--" + key, type=Path, required=True)
    args = parser.parse_args()
    with args.clock_csv.open() as file:
        clock = [int(row["stamp_ns"]) for row in csv.DictReader(file) if row["kind"] == "clock"]
    result = compare(load(args.baseline), load(args.candidate), load(args.truth), clock)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print("M11_FLOW_FUSED_RETRY", json.dumps(result, allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
