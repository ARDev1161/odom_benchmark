# X500 depth registration with sparser residual sampling

Benchmark-only follow-up to #147. Test the same fixed search with depth
residuals accumulated on the existing stride-4 grid versus one sample per
8 or 16 source pixels along each axis. The destination raster, cost cap,
search grid, refinement and rejection thresholds are unchanged. Stride 4
remains the default. If the sparse lattice sees less than the existing
minimum valid-pixel fraction, retry with stride 4 instead of certifying
poorly supported geometry. This experiment does not add a fast geometry
precheck, modify the queue, change the filter or claim real-time flight.

## Reproduce

Use the exact #145 moving simulator capture and #137 independent staged
stop/turn capture (with nominal and missing-depth observations). The runner
validates both ZIP SHA-256 digests, CRCs and the exact two evaluator model
blobs from upstream PX4-gazebo-models commit
`e05f4312d3f28aa621157610584a4870406cb6d3`.

- Moving: [CI 48839925559, artifact 16554540796](https://github.com/ARDev1161/odom_benchmark/actions/runs/48839925559/artifacts/16554540796),
  SHA-256 `3dcb59eaf69804165e728d1bfa4a3e635e5d46189fb7812fa514e08bf18ff30c`.
- Stopped: [CI 48795065964, artifact 16527518075](https://github.com/ARDev1161/odom_benchmark/actions/runs/48795065964/artifacts/16527518075),
  SHA-256 `201a53cc30f286d671b1cfcc39e931b17d16b563a2c657c7d853574c16c668ea`.

```sh
OPENBLAS_NUM_THREADS=1 python benchmark/x500_depth_sparse_ab.py \
    moving.zip stopped.zip /path/to/pinned/models sparse-ab.json
PYTHONPATH=benchmark X500_TEMPORAL_ARTIFACT=stopped.zip \
    python -m unittest discover -s benchmark -p 'test_x500_depth_search_cache.py'
PYTHONPATH=benchmark python -m unittest discover -s benchmark/tests -p 'test_x500_depth*.py'
```

Each arm receives the exact same adjacent usable pair set. For the moving
capture, evaluate both all 77 native frames and a fixed ≥200 ms cadence
selected on acquisition stamps only. An explicitly missing image breaks a
segment. Wall and process-CPU times measure registration only, after
warmup/compilation, with the arm order rotated across pairs. An additional
replay uses the actual frozen temporal reject/reanchor logic and cached
identical-pair results; compare its errors only at equal accepted timestamps
and gauge anchors. Truth is used only after registration. The stopped
archive's reference only covers its original gauge anchors; unmatched
temporal outputs cannot establish a trajectory error comparison. No SDK
workload, ROS transport, scheduling, device power, or hardware timings
are included. Report wall time, CPU time, coverage and error together.

## Measured results

One local x86-64 cloud host (AMD EPYC 9V74; Python 3.12.16, NumPy 2.3.5),
single-process registration. Two actual solver calls per stride/pair.
Each row below compares identical attempts; all arms agreed on coverage.
Reported errors are temporal accumulated-position and yaw RMSE, only on
common timestamps with the same anchor.

| Input | Stride | Accepted / measured pairs | Wall p95 | Total process CPU (two repeats) | Common-gauge XY / yaw RMSE |
|---|---:|---:|---:|---:|---:|
| Moving, native cadence | 4 | 76/76 | 354.5 ms | 48.88 s | 4.49 cm / 0.467° |
| Moving, native cadence | 8 | 76/76 | 142.4 ms | 18.84 s | 5.65 cm / 0.573° |
| Moving, native cadence | 16 | 76/76 | 85.4 ms | 11.07 s | 6.61 cm / 0.318° |
| Moving, ≥200 ms fixed | 4 | 12/12 | 340.5 ms | 7.78 s | 2.29 cm / 0.424° |
| Moving, ≥200 ms fixed | 8 | 12/12 | 148.2 ms | 3.07 s | 1.89 cm / 0.179° |
| Moving, ≥200 ms fixed | 16 | 12/12 | 76.2 ms | 1.73 s | 0.92 cm / 0.068° |
| Stopped turn, nominal | 4 | 6/6 | 328.1 ms | 3.77 s | 0.965 cm / 0.061° |
| Stopped turn, nominal | 8 | 6/6 | 137.0 ms | 1.48 s | 0.694 cm / 0.054° |
| Stopped turn, nominal | 16 | 6/6 | 72.7 ms | 0.84 s | 0.449 cm / 0.186° |
| Stopped turn, missing image | 4 | 4/4 | 335.6 ms | 2.60 s | 0.222 cm / 0.061° |
| Stopped turn, missing image | 8 | 4/4 | 139.3 ms | 1.02 s | 0.190 cm / <0.001° |
| Stopped turn, missing image | 16 | 4/4 | 72.8 ms | 0.56 s | 0.291 cm / 0.164° |

Stride 8 used 2,850 source samples rather than 11,300; stride 16 used 725.
No sparse run showed a dense-sized sample count. At native cadence,
stride 8 cut process CPU about 61% with unchanged coverage, but accumulated
position RMSE grew about 26%. On equal adjacent pairs, native translation /
yaw increment RMSE was 3.00 mm / 0.035° dense vs 3.83 mm / 0.036° stride 8
and 5.11 mm / 0.039° stride 16. On the fixed 200 ms schedule it was
4.63 mm / 0.062° vs 2.75 mm / 0.033° and 7.66 mm / 0.021°, respectively.
Favorable integrated error is therefore not the same as each pair improving.

Flat wall still rejects lateral estimates at both sparse strides; a
deliberately aliased input with sparse support missing falls back to the
identical original result. The archival missing-depth control retained
2 anchors with no registration across the gap. These are paired results
from two short archives, not a statistical multi-scene or vehicle test.
Keep stride 4 by default. Stride 8 at fixed 200 ms is the first profile
worth checking on an independent continuous route; stride 16 is a stress
arm, especially given its stopped-turn yaw regression.
