# Go2: thin D455 registration input after normal estimation

This is an offline compute/quality ablation, not a new physical or simulation
capture. Pair solver, geometry masks, thresholds, clocks and normal estimation
remain the same; no estimator, ROS or hardware configuration is modified.

Use exact released Go2 Gazebo D455 archives, three geometries/captures:
straight corridor #151 (degenerate lateral control), independent turn/strafe
#156, and the later wall-paced/outage scene (nominal native pairs only). Validate
official ZIP digest, CRC and supplied manifests before computing. Use exact
same pose fitting, normal estimation, gating and calibration. Thin each valid
cloud AFTER normal estimation by taking every second co-indexed point/normal
in row-major surviving point order, test both fixed parity phases separately
(no point duplication, calibration/timestep changes, or choosing a phase by
reference). Nominal unthinned compared on identical consecutive depth pairs.
All predicts frozen before loading truth. Report path/phase masks,
accepted/lost/gained stock pairs, common-valid XY and yaw RMSE, and any
spuriously admitted planar pairs in the degenerate corridor. Comparator rank
thresholds are unchanged. For viable thinning, demand >=95% stock coverage
on both active holdouts per phase, <=10% inflation in both common XY/yaw error
and no new planar estimates on the straight input. CPU is single-threaded pair
fit only (two solves, excludes decode/unproject/ROS/transport); time in the
same per-pair A/B round-robin and attribute no deadline guarantee or robot
performance. Repeat exact predictions, separate timing. No promotion or
changes to production, robot, Nav2 or TF.

## Reproduction

Use the [corridor archive](https://github.com/ARDev1161/odom_benchmark/actions/runs/48915437333/artifacts/16589309283),
[independent strafe archive](https://github.com/ARDev1161/odom_benchmark/actions/runs/48948597409/artifacts/16606380448),
and [wall-paced archive](https://github.com/ARDev1161/odom_benchmark/actions/runs/49154982016/artifacts/16692599216);
save as corridor.zip, strafe.zip and outage.zip. The wall-paced archive was
used here **without digital camera outages**, i.e. its native pairs only.
The runner verifies all outer digests, ZIP CRC and input entries against
the supplied manifests where present. Use a single thread and the same one
core per archive across repetition. Scoring reads poses only after predictions
from the independently registered depth frames.

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -m unittest discover -s robots/go2 -p 'test_*.py'
for c in corridor strafe outage; do
  python3 robots/go2/depth_thin.py "$c" "$c.zip" checked
  python3 robots/go2/depth_thin.py "$c" "$c.zip" repeat --reverse
  cmp "checked/$c-numeric.json" "repeat/$c-numeric.json"
done
```

## Results

The two rounds used the opposite fit order and produced byte-identical numeric
reports over all 266 pairs (three density modes per pair). Single-thread fit
CPU total fell **51.0–56.9%**, including the degenerate control. On the
two moving recordings, p95 fit CPU went from **108.5–126.3 ms to 47.8–55.1
ms** (ranges across both acquisitions, both parity variants and repeats).
For the corridor, p95 was 44.5–47.5 ms stock and 20.9–22.2 ms thin.
CPU measurement includes both fits and excludes reading, unprojection,
sensor transport, thread wakeups and any ROS/fusion work. These figures are
from local x86-64 AMD EPYC cloud replay, not hardware latency or a robot frame
deadline.

| Capture / available pairs | Stock planar | Even: shared / lost / gained | Odd: shared / lost / gained |
|---|---:|---:|---:|
| Corridor / 83 | 0 | 0 / 0 / 0 | 0 / 0 / 0 |
| Strafe / 83 | 65 | 65 / 0 / 4 | 63 / 2 / 4 |
| Wall-paced / 100 | 98 | 97 / 1 / 2 | 96 / 2 / 2 |

Common-valid XY RMSE ranged from 1.77–1.92 mm stock to 1.84–1.94 mm
thin, with a paired worst increase of 4.0%; yaw paired worst increase
was 4.9%. Newly admitted pairs alone scored at most 2.22 mm XY and
0.059° yaw (per-pair absolute errors). They had a stock fit failure
in at least one direction (no axes given joint geometry support);
the mask changes are not all latency wins. On the corridor all three
modes had 34/83 forward-and-yaw-supported pairs and **no** full planar update.
Both phases satisfy the predeclared continuity and common-axis error criteria
on these fixtures. No claim of equal estimates or complete preservation of
the admitted mask, and no change to deployed defaults.

Numeric SHA-256 (same in both local runs, NumPy 2.3.5, SciPy 1.17.0):
- corridor `45d63a21c6d52da340b0cf95a7d3643c218151bf0635cec5e72f882028552702`
- strafe `4d46d3a372e2d524bcaef52188abd1975397c904e9e402ebd436a787c7af9063`
- wall-paced `9c8856b45d9c0d17ccbc17ec3e04643e6eebcdf045691f40c73388a6ab35b23f`
