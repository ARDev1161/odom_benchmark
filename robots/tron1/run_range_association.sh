#!/usr/bin/env bash
# Simulation only. Usage: run_range_association.sh MODEL POLICY OUTPUT
set -euo pipefail
[[ $# -eq 3 ]] || { echo "usage: $0 MODEL POLICY OUTPUT" >&2; exit 2; }
sources=$(dirname "$(realpath "$0")")
model=$(realpath "$1"); policy=$(realpath "$2"); out=$(realpath -m "$3")
py=${PYTHON:-python3}
tmp=$(mktemp -d); trap 'rm -rf "$tmp"' EXIT
cp "$sources/"*.py "$tmp/"
(
 cd "$tmp"
 "$py" -B prepare_association_capture.py
)
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir "$out"
function capture() {
 local fault=() profile=()
 if [[ $1 == slip ]]; then fault=(--fault-eval both_low_traction); fi
 if [[ $2 != stock ]]; then profile=(--range-profile "association_$2"); fi
 "$py" -B "$tmp/capture_association.py" "$model" "$policy" "$out/$1-$2" --wheel-support-eval --holdout-trajectory "${fault[@]}" "${profile[@]}"
}
export -f capture
export py tmp model policy out
printf '%s\n' nominal:stock nominal:wall nominal:panel slip:stock slip:wall |
xargs -P 3 -I{} bash -c 'a=${1%:*}; b=${1#*:}; capture "$a" "$b" > "$out/$a-$b.log" 2>&1' _ '{}'
for entry in nominal:wall nominal:panel slip:wall; do
 a=${entry%:*}; b=${entry#*:}
 for stream in sensors truth wheel_support_eval; do cmp "$out/$a-stock/$stream.jsonl" "$out/$a-$b/$stream.jsonl"; done
 "$py" -B "$tmp/wheel_kinematics.py" "$model" "$out/$a-$b"
done
"$py" -B "$tmp/test_association.py"
"$py" -B "$tmp/score_association.py" "$out" > "$out/report.json"
