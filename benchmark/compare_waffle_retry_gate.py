"""Compare all three decoded Waffle replay trajectories on the exact same support."""
import argparse
import csv
import json
from pathlib import Path

from compare_flow_fused_retry import longest_invalid
from evaluate_flow import trajectory
from evaluator import load, validate


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    names = ("ordinary", "retry", "conditioned")
    for key in (*names, "clock-csv", "truth", "output"):
        parser.add_argument("--"+key, type=Path, required=True)
    args = parser.parse_args()
    with args.clock_csv.open() as handle:
        clock = [int(row["stamp_ns"]) for row in csv.DictReader(handle) if row["kind"] == "clock"]
    truth = load(args.truth)
    arms = {name: load(getattr(args, name)) for name in names}
    for rows in arms.values():
        validate(rows)
        if [row["stamp_ns"] for row in rows] != clock:
            raise ValueError("output changed acquisition clock")
    common = [all(row["valid"] for row in group) for group in zip(*arms.values())]
    if not any(common):
        raise ValueError("no three-arm common valid support")
    valid = {name: sum(row["valid"] for row in rows) for name, rows in arms.items()}
    result = dict(ticks=len(clock), common_valid_ticks=sum(common), arms={})
    for name, rows in arms.items():
        result["arms"][name] = dict(
            valid_ticks=valid[name],
            valid_fraction=valid[name]/len(clock),
            valid_lost_from_ordinary=sum(a["valid"] and not b["valid"]
                                         for a, b in zip(arms["ordinary"], rows)),
            longest_invalid_ns=longest_invalid(rows),
            on_all_three=trajectory(truth, [dict(row, valid=mask) for row, mask in zip(rows, common)]))
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
    print("M11_WAFFLE_RETRY_GATE", json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    main()
