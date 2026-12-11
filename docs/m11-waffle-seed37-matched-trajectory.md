# Waffle Pi: seed 37 matched recovered-flow trajectory replay

This is a **single Gazebo Waffle Pi capture**, not a real robot, ROS node, or Nav2 evaluation. The warehouse serpentine completed (80.912 m traveled / 82 m planned). The experiment adds the already-recorded corner-retry measurements to the ordinary floor flow; neither covariance nor thresholds were fit on this run. The normalized wheel/IMU/clock and ordinary flow remain identical. Ground truth is evaluator-only.

## Frozen inputs

- [Capture draft #136](https://github.com/ARDev1161/odom_benchmark/pull/136), head `e464276cb5555b3af2f9884cb5b93a4e4229ba2f`, [run 48776214522](https://github.com/ARDev1161/odom_benchmark/actions/runs/48776214522), attempt 1.
- [ZIP artifact 16519658690](https://github.com/ARDev1161/odom_benchmark/actions/runs/48776214522/artifacts/16519658690), SHA-256 `40a66775b57f2616a6fbfe6f4e1eba86f7a8e61afc4f155c29b8454af6eedb6c`.
- `truth.jsonl` SHA-256 `a51de02d752cd786238405d0f44d2bd58b1365fb02f3f9c9188334447f39b184` matches capture provenance; it is never passed to the C++ replayer. The original image MCAP is not required for this comparison of already-exported flows.
- Raw replay ordinary/baseline CSV SHA-256 `c6d6801ebfa52000193fa3142e56ac1612138dbd0643e109e5d0214abfa98039`; candidate CSV SHA-256 `f39e2edf730cef146e1e227e8a6b35d7609e8303e663a91045389a5ca90d0738`.
- `libodom` `db342075f18622782e7d81c15d06bf6eef229229`, mherb/kalman `9f40c2f7bedb08e964297a00a2b9360036590896`. Replayed the direct core EKF/UKF with `all` (wheel + gyro + floor flow); `odom_ros2` was **not** used. Local build used GNU C++ 14.2.0, Eigen 3.4.0, CMake 3.31.10.

The baseline and ordinary CSVs matched byte-for-byte. Removing exactly the 676 independently tagged retry events from the candidate left all baseline rows unchanged, including CSV event order and values. The tagged candidate at explicit variance scale 1 had byte-identical output trajectories to the untagged candidate on both backends. This comparison is add-only, not ordinary-only versus recovered-only (disjoint measurement populations).

## Matched results

The comparison requires the identical ordered acquisition clock in both outputs (19,974 ticks, nominally 50 Hz) and masks both with the same joint validity before scoring. The starting reference defines one fixed SE(2) gauge; there is no fitted trajectory alignment. ATE uses time-matched truth with interpolation bounded to a 100 ms bracket; missing reference ticks do not enter RMSE. Coverage below counts estimator clock ticks, independently of ATE support.

| Metric | Ordinary | Ordinary + retry |
| --- | ---: | ---: |
| Valid acquisition ticks, either backend | 15,536 / 19,974 (77.78%) | 18,172 / 19,974 (90.98%) |
| Longest invalid stretch, either backend | 2.06 s | 1.46 s |
| EKF XY ATE RMSE, same 15,535 truth-supported ticks | 4.1851 cm | 5.3976 cm |
| UKF XY ATE RMSE, same 15,535 truth-supported ticks | 4.1851 cm | 5.3964 cm |
| EKF yaw RMSE, same ticks | 0.16927° | 0.16927° |
| UKF yaw RMSE, same ticks | 0.16927° | 0.16927° |

All 676 recovered observations were accepted by both filters. They added 2,636 valid clock ticks with no valid ticks lost. Both backends show **better continuity but about 29% worse XY ATE on the same samples**. Keep retry opt-in; this route does not justify a new tuning choice, a claim about causal inlier geometry, or a default change. Full local benchmark suite: 162 passed.

## Reproduce from the archived ZIP

Use the exact capture checkout and dependency pins above, then run from the benchmark repository root with NumPy, Eigen and CMake installed. Substitute absolute paths to the extracted ZIP and the two pinned dependency checkouts.

```bash
set -euo pipefail
R=/absolute/path/to/extracted/artifact
LIBODOM=/absolute/path/to/libodom
KALMAN=/absolute/path/to/kalman
test "$(git rev-parse HEAD)" = e464276cb5555b3af2f9884cb5b93a4e4229ba2f
test "$(git -C "$LIBODOM" rev-parse HEAD)" = db342075f18622782e7d81c15d06bf6eef229229
test "$(git -C "$KALMAN" rev-parse HEAD)" = 9f40c2f7bedb08e964297a00a2b9360036590896
cmp "$R/result/ordinary/raw.csv" "$R/result/baseline/raw.csv"
printf '%s  %s\n' a51de02d752cd786238405d0f44d2bd58b1365fb02f3f9c9188334447f39b184 \
    "$R/flow-output/truth.jsonl" | sha256sum -c -
mkdir -p "$R/replay"
python3 benchmark/mark_recovered_flow.py \
  --baseline "$R/result/baseline/raw.csv" --candidate "$R/result/candidate/raw.csv" \
  --diagnostic "$R/result/candidate/raw.flow.jsonl" --output "$R/replay/marked.csv"
cmake -S replay -B "$R/build" -DCMAKE_BUILD_TYPE=Release \
  -DLIBODOM_SOURCE="$LIBODOM" -DLIBODOM_KALMAN_INCLUDE_DIR="$KALMAN/include" \
  -DFETCHCONTENT_FULLY_DISCONNECTED=ON
cmake --build "$R/build" --target flow_replay -j2
for backend in mherb.ekf mherb.ukf; do
  "$R/build/flow_replay" "$R/result/baseline/raw.csv" all "$backend" "$R/replay/$backend.ordinary.jsonl"
  "$R/build/flow_replay" "$R/result/candidate/raw.csv" all "$backend" "$R/replay/$backend.retry.jsonl"
  "$R/build/flow_replay" "$R/replay/marked.csv" all "$backend" "$R/replay/$backend.tagged.jsonl" 1
  cmp "$R/replay/$backend.retry.jsonl" "$R/replay/$backend.tagged.jsonl"
  python3 benchmark/compare_flow_fused_retry.py \
    --baseline "$R/replay/$backend.ordinary.jsonl" --candidate "$R/replay/$backend.retry.jsonl" \
    --clock-csv "$R/result/baseline/raw.csv" --truth "$R/flow-output/truth.jsonl" \
    --output "$R/replay/$backend.comparison.json"
done
```

Comparison JSON SHA-256 in the stated toolchain:

- EKF: `55589b48803c0e2a20b07d5538934ec12e1f8a7897a789243737c814e3ea8617`
- UKF: `35ad173f5efda29a70de0870502bc738355b968d825e0d4c8a5cff337be04e4c`
