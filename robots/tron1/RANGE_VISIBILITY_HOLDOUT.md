# TRON1 surveyed-plane visibility under a second route
Offline benchmark on d5d766f994c55f014042543a71d4f7ab35f94d7a, vendor commits and dependency versions from its range workflow. Frozen setup uses a different command profile (0.19 m/s from 2.8–8.6 s, command yaw −0.23 rad/s from 3.2–6.8 s), one surveyed face (17°, 4.3 m), a 6 ms capture phase at 100 Hz and horizontal versus +24° beams. Actual nominal heading increased 10.96° from 3.5 to 5 s; the command sign is not a claim about measured yaw direction. The same deterministic low-traction intervention is reused; this is not a statistical replicate or a hardware result. Model, controller, thresholds and estimator defaults are unchanged. Stock and both beam variants have byte-identical joint/IMU, truth and contact tapes for each run. No truth is used by the range comparator. No gate or fusion is enabled.

- Nominal: both beams valid on every interval from 3.5–5 s; zero flags across 750 baseline-admitted wheel ticks (500 Hz).
- Low traction [4, 4.25) s: 17/25 horizontal and 25/25 raised range comparisons.
- Release [4.25, 5) s: 1/75 horizontal and 6/75 raised. Neither has a usable pair for any of the nine baseline-admitted high-slip or other-than-supported-low-slip ticks (4.404–4.420 s). Thus the higher beam adds samples without improving verdict coverage where needed. The release rapidly departs the upright regime; the base up cosine falls from 0.916 at 4.25 s to 0.646 at 4.40 s.
- The sole horizontal accepted comparison in release (4.266 s) includes two measured ranges matching the computed distance to the floor, not the surveyed face, within 1e-9 m. The accepted wall-normal position is wrong by +2.245 m and differencing reports 13.99 m/s. The unchanged wheel dwell rejects this tick already. This is offline attribution using the independent truth tape. Two parallel beams agreeing does not establish target association; a future prototype needs a positive association cue, not just looser incidence/consistency thresholds.

Repeat both captures twice and compare the JSON/JSONL and evaluator result byte-for-byte. Run from the repo root with the workflow environment and verified clean vendor checkouts:
```sh
for case in nominal slip; do
  fault=()
  [[ "$case" != slip ]] || fault=(--fault-eval both_low_traction)
  for mode in stock holdout_flat holdout_raised; do
    opt=()
    [[ "$mode" == stock ]] || opt=(--range-profile "$mode")
    dir="capture/$case-$mode"
    python -B robots/tron1/headless.py "$MODEL" "$POLICY" "$dir" --wheel-support-eval --holdout-trajectory "${fault[@]}" "${opt[@]}"
    if [[ "$mode" != stock ]]; then
      python -B robots/tron1/wheel_kinematics.py "$MODEL" "$dir"
      python -B robots/tron1/passive_range.py "$dir" "$mode"
      for stream in sensors truth wheel_support_eval; do
        cmp "capture/$case-stock/$stream.jsonl" "$dir/$stream.jsonl"
      done
    fi
  done
done
python -B robots/tron1/test_headless.py capture/nominal-stock
python -B robots/tron1/audit_range_holdout.py capture > report.json
```
