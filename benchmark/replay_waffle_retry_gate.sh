#!/usr/bin/env bash
# Compare a single frozen capture; no refitting or access to truth before scoring.
set -euo pipefail
root=${1:?capture root}
replay=${2:?flow_replay path}
base="$root/result/baseline/raw.csv"
retry="$root/result/candidate/raw.csv"
d="$root/result/replay-gate"
mkdir -p "$d"
python3 benchmark/gate_waffle_retry.py --baseline "$base" --candidate "$retry" \
    --diagnostic "$root/result/candidate/raw.flow.jsonl" --output "$d/conditioned.csv" | tee "$d/gate.json"
for backend in mherb.ekf mherb.ukf; do
    "$replay" "$base" all "$backend" "$d/$backend.ordinary.jsonl"
    "$replay" "$retry" all "$backend" "$d/$backend.retry.jsonl"
    "$replay" "$d/conditioned.csv" all "$backend" "$d/$backend.conditioned.jsonl"
    python3 benchmark/compare_waffle_retry_gate.py --clock-csv "$base" --truth "$root/flow-output/truth.jsonl" \
        --ordinary "$d/$backend.ordinary.jsonl" --retry "$d/$backend.retry.jsonl" \
        --conditioned "$d/$backend.conditioned.jsonl" --output "$d/$backend.comparison.json"
done
