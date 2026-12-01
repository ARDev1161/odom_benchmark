"""Evaluator-only paired AHRS vs gyro-coast comparison across physical recordings."""
import argparse
import json
from pathlib import Path

from evaluate_bridge import HORIZONS, summarize
from evaluator import load

CAPTURES = ("dry-0", "dry-1", "low-0", "low-1", "asymmetric-0", "asymmetric-1")
ATTITUDES = ("ahrs", "gyro_coast")
KINDS = ("rolling", "dropout")


def index(rows):
    result = {}
    for row in rows:
        key = (row["kind"], row["anchor_ns"], row["horizon_ns"])
        if (key in result or key[0] not in KINDS or key[2] not in HORIZONS
                or row["stamp_ns"] != key[1] + key[2]):
            raise ValueError("invalid or duplicate prediction identity")
        result[key] = row
    return result


def matched(row):
    return row["valid"] and row["reference"] is not None and row["wheel"] is not None


def compare_capture(ahrs, gyro_coast):
    first, second = index(ahrs), index(gyro_coast)
    if first.keys() != second.keys():
        raise ValueError("attitude variants do not share requested anchors")
    pairs = []
    for key in sorted(first):
        a, g = first[key], second[key]
        for field in ("reference", "wheel", "hold", "stamp_ns"):
            if a[field] != g[field]:
                raise ValueError("attitude variants do not share evaluation inputs")
        pairs.append((a, g))
    return pairs


def grouped(pairs):
    out = {}
    for kind in KINDS:
        out[kind] = {}
        for horizon in HORIZONS:
            selected = [(a, g) for a, g in pairs
                        if a["kind"] == kind and a["horizon_ns"] == horizon]
            common = [(a, g) for a, g in selected if matched(a) and matched(g)]
            out[kind][str(horizon)] = {
                "requested": len(selected),
                "common_matched": len(common),
                "common_fraction": len(common) / len(selected) if selected else None,
                "all_support": {
                    name: summarize([p[i] for p in selected])
                    for i, name in enumerate(ATTITUDES)
                },
                "common_support": {
                    name: summarize([p[i] for p in common])
                    for i, name in enumerate(ATTITUDES)
                },
            }
    return out


def aggregate(captures):
    if set(captures) != set(CAPTURES):
        raise ValueError("expected exactly six physical captures")
    paired = {name: compare_capture(*captures[name]) for name in CAPTURES}
    for name, pairs in paired.items():
        if not any(matched(a) and matched(g) and a["kind"] == "rolling" for a, g in pairs):
            raise ValueError(f"{name}: no common rolling support")
    return {
        "scope": "six Gazebo contact captures; descriptive sample-weighted RMSE; not calibrated uncertainty or hardware performance",
        "captures": {name: grouped(pairs) for name, pairs in paired.items()},
        "treatments": {
            treatment: grouped([p for name, pairs in paired.items()
                                if name.rsplit("-", 1)[0] == treatment for p in pairs])
            for treatment in ("dry", "low", "asymmetric")
        },
        "pooled": grouped([p for pairs in paired.values() for p in pairs]),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    captures = {
        name: tuple(load(args.root / f"bridge-{name}" / f"{mode}.metrics.jsonl")
                    for mode in ATTITUDES)
        for name in CAPTURES
    }
    result = aggregate(captures)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print("BRIDGE_POOLED", json.dumps(result["pooled"], allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
