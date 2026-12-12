# X500 exact dense projection replay

This experiment retains the stride-4 source grid, all destination pixels,
all candidates and their original iteration order, the capped residual,
NumPy reduction order, thresholds, and temporal admission/reanchoring.
Rather than speculate about which candidates can be dropped, the optional
Linux x86-64 SSE4.1 kernel groups the independent pixel-coordinate divisions
and rounds the lanes with the same current-mode ties-to-even behavior under
the normal floating-point mode. It does not use reciprocal approximations,
fast-math, or fused operations. The scalar baseline remains the default.
The packed arm requires SSE4.1 and the native float32-depth path; it fails
explicitly if those prerequisites aren't met.

The CLI runs the frozen temporal loop with real registrations (no result
cache). It alternates arm order over two warmed repeats and requires exact
equality of every untimed row, not just the final position. This includes
rejection, gauges, search evaluation/sample counts and lateral margin.
Truth is unsealed for scoring only after all estimates are fixed. Timing
covers registration and the offline sequence, not Gazebo rendering, ROS
transport, bridge/camera latency, or a flight pipeline.

## Reproduce

Use the #145 and #137 captures/digests in
[m11-x500-depth-sparse-ab.md](m11-x500-depth-sparse-ab.md), then verify the
[#155 holdout artifact](https://nightly.link/ARDev1161/odom_benchmark/actions/artifacts/16605323785.zip)
with SHA-256
`2eb0d386d92571505e5bc32ef90e564eb6ec6eef162fb4f205a884d62a244d8d`.
The inner `holdout-inputs.zip` manifest gives
`e5bb21eabe85e7c12a684d7cfb3540c0640c2bdf1978a1ba34738dd302a18fc9`.
The evaluator requires the pinned model blobs at PX4-gazebo-models
`e05f4312d3f28aa621157610584a4870406cb6d3`.

```sh
export OPENBLAS_NUM_THREADS=1 PYTHONPATH=benchmark
python -m unittest discover -s benchmark/tests -p 'test_x500_depth*.py'
python benchmark/x500_depth_packed_replay.py --models /path/to/pinned/models \
  --output development.json --develop moving.zip stopped.zip
python benchmark/x500_depth_packed_replay.py --models /path/to/pinned/models \
  --output holdout.json --holdout holdout-inputs.zip \
  --sha256 "$(cut -d' ' -f1 holdout-inputs.sha256)"
```

## Local x86-64 replay

AMD EPYC 9V74, Debian GCC 14.2, Python 3.12.16, NumPy 2.3.5.
Both arms accepted every attempted pair. The staged gap retained a missing
image and two temporal anchors. Each table row is two actual estimator
passes per arm; all output was exactly equal except for timing.

| Capture | Accepted / attempted | Process CPU, scalar → packed | Per-pair wall p95, scalar → packed | Trajectory XY / yaw RMSE (both) |
|---|---:|---:|---:|---:|
| #145 moving, fixed ≥200 ms | 12/12 | 8.09 → 7.18 s | 399 → 332 ms | 2.287 cm / 0.424° |
| #137 staged, nominal | 6/6 | 3.84 → 3.63 s | 342 → 318 ms | 0.965 cm / 0.061° |
| #137 staged, gap | 4/4 | 2.55 → 2.28 s | 348 → 296 ms | 0.222 cm / 0.061° |
| #155 sealed moving holdout, fixed ≥200 ms | 33/33 | 22.29 → 21.12 s | 384 → 389 ms | 1.925 cm / 0.131° |

Holdout pair increment RMSE was 2.442 mm / 0.030° in each arm.
Offline holdout sequence wall times were 11.07 and 11.28 s scalar vs
10.13 and 11.06 s packed. This is a modest 5.3% holdout CPU reduction,
not a demonstrated wall-p95 improvement (the measured p95 was higher),
and not enough to establish that registration can keep up at 200 ms.
Do not change defaults or infer results for ARM, ROS, PX4 flight or the
real vehicle.
