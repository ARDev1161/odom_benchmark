# X500: fixed-cadence AVX2 replay, 200–600 ms

The estimator is unchanged from `ca96e22f97d22acffc9a729149507a6b058f35ad`.
This is another experiment on the pinned #155 continuous Gazebo tape, not a new
simulation. Two warmed trials reversed arm order and produced the same estimates
and temporal rows. Selection used only native acquisition stamps (193 images,
no actual missing scan). Each arm chose the first image at or after its frozen
minimum interval, with one common first anchor. The estimator did not open
truth until all outputs were fixed. No change to ROS, PX4, TF, fusion or defaults.

| Minimum acquisition interval | Estimates | CPU per trace mean of 2 | Same-time position RMSE (200 ms → arm) | Same-time yaw RMSE (200 ms → arm) |
|---|---:|---:|---:|---:|
| 200 ms | 33/33 | 7.56 s | 1.925 cm | 0.131° |
| 300 ms | 21/21 | 4.71 s | 1.256 → 1.284 cm (5 matches) | 0.068 → 0.100° |
| 400 ms | 16/16 | 3.53 s | 1.936 → 0.775 cm (16 matches) | 0.133 → 0.147° |
| 600 ms | 11/11 | 2.39 s | 1.947 → 0.923 cm (11 matches) | 0.124 → 0.063° |

With the measured wall callback spacing, a single-worker FIFO model incurs no
wait at 300–600 ms on this tape. At 400 ms, response p95 is 233–238 ms and every
one of 32 combined registrations completes within 400 ms; none within 200 ms.
At 200 ms, 32/33 pairs wait in each run, response p95 is 622–1,288 ms, and none
finish within 200 ms. This is a forecast from offline service timings, not
a live ROS queue. The 400 ms arm saves about 53% CPU but halves the pose update
rate and slightly increases yaw RMSE. This is a candidate for a fresh scene, not
evidence to change the default. It does not establish fidelity between updates.

## Reproduce

Verify the #155 ZIP and inner archive and obtain the pinned model files as in
[m11-x500-depth-packed-replay.md](m11-x500-depth-packed-replay.md). Extract this
branch's script before running the exact parent source in a separate checkout:

```sh
git show HEAD:benchmark/x500_depth_cadence_ab.py > /tmp/x500_depth_cadence_ab.py
git worktree add --detach /tmp/x500-scheduler-source ca96e22f97d22acffc9a729149507a6b058f35ad
cd /tmp/x500-scheduler-source
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONPATH=benchmark
python /tmp/x500_depth_cadence_ab.py /absolute/holdout-inputs.zip /absolute/models /tmp/report.json
```

23 focused existing tests passed on the estimator checkout. Local timed JSON
SHA-256: `1c4863c275cb2584eae409c7454a77092627d4cb2f3c8e65f7719e025235cf3b`.
Timing is host-dependent. No hardware, ARM, flight, or onboard energy claims.
