# X500 depth: what a single worker accumulates at 5 Hz

This read-only scheduling audit uses the existing #155 rendered holdout from
#161, not a new simulation. It runs the unchanged estimator on the 34
selected depth frames (33 accepted pairs), four order-balanced trials per arm.
Registration results and temporal decisions matched exactly across all trials,
excluding timings. Simulator ground truth is not opened by this audit; it does not
re-estimate accuracy or measure coverage after dropping pairs.

Pair readiness is the later of the image and CameraInfo callback for both
endpoints. Inter-ready intervals from Gazebo's recorded wall-clock callback
trace had median 204.4 ms; the corresponding simulator acquisition timestamps
are spaced exactly 200 ms. Each service duration is a separate fresh
stopwatch measurement of registration on x86-64 AMD EPYC 9V74, NumPy 2.3.5.
We combine elapsed intervals, not absolute timestamps. A non-preemptive FIFO
starts each pair as soon as both inputs and the worker are ready. No extra
runtime overhead is included; equivalently, this is an optimistic forecast
for a worker with these service timings, not a live ROS path or flight test.

| Input clock | Arm | Within 200 ms of ready | Maximum wait, four runs | Last result after ready |
|---|---|---:|---:|---:|
| Recorded callbacks | SSE4.1 | 0/132 | 2.95–3.49 s | 3.26–3.78 s |
| Recorded callbacks | AVX2 | 0/132 | 0.70–1.18 s | 0.95–1.39 s |
| Exact 5 Hz (also acquisition intervals at 1x) | SSE4.1 | 0/132 | 3.09–3.64 s | 3.40–3.93 s |
| Exact 5 Hz (also acquisition intervals at 1x) | AVX2 | 0/132 | 0.85–1.33 s | 1.09–1.54 s |

Each trial queued 32/33 pairs. On this host none of the measured registrations
fit 200 ms even without waiting; do not treat this as universal. Before
considering 5 Hz deployment, measure the target host and test alternative
cadence or a bounded queue with explicit temporal reset, comparing coverage
and accuracy from actual replay rather than assuming dropped pairs are free.
No scheduler, fusion, configuration or runtime defaults changed.

Reproduce with the same verified inner ZIP as [the vector-pixels replay](m11-x500-depth-vector-pixels.md):

```sh
OPENBLAS_NUM_THREADS=1 python benchmark/x500_depth_scheduler.py holdout-inputs.zip queue.json
PYTHONPATH=benchmark python -m unittest discover -s benchmark/tests -p 'test_x500_depth*.py'
```

The local audit JSON SHA-256 was
`dc1f784089c2e8c445e4f4d88196f5a25c8bc85816805cefa8c179d71fc8e68e`;
timing noise means a fresh run will produce a different digest. Local timing
was collected on the #161 parent with the audit script in the isolated checkout;
the report embeds the script SHA to disambiguate.
