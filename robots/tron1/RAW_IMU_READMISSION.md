# TRON1: incremental raw IMU evidence during wheel readmission

Simulation replay only. The three original archives from [#121 / CI 48654577651](https://github.com/ARDev1161/odom_benchmark/actions/runs/48654577651)
and exact #134 wheel-dwell definitions are reused. No control, source fusion, hardware
or defaults change. There are three correlated 12-second traces, not independent
repeat trials. Counts are per 2 ms tick.

## Frozen comparison

Use the Euclidean difference between each raw IMU vector now and 20 ms
before. The input has no simulator attitude, contact, force, reference
velocity, command or perturbation flag. Set one high-side threshold per
modality at nearest-rank P99.5 of the nominal [1, 3.5) s recording.
No selection from the scoring windows (including in the nominal trace).
Compare separate accelerometer, gyro and OR flags on top of the same 20 ms
wheel-agreement baseline. With a fixed clock, gate on the current flag only;
there is no extra dwell. As a comparator, apply the pre-existing #121
longitudinal residual flag on the same wheel baseline; only an explicit true
vetoes, an unavailable flag abstains. Inputs to the longitudinal monitor
are from the same measured tape and previous source build. The new raw
approach is distinct from the original 100 ms integrated residual and does
not depend on wheel velocity or a tracked body-up vector.

Nominal thresholds are **4.07891 m/s²** and **0.301296 rad/s**, not estimated
sensor calibration. Evaluator thresholds remain #134: positive dual load,
slip below 0.08 m/s, and planar error no more than 0.08 m/s for the safe class.
Decisions are computed before loading evaluator truth; eval uses centered
truth derivatives only for labels.

Post-release window [4.25, 5.0) s; first times relative to 4.25 s:

| Trace and policy | Admitted off-support | Admitted dual-support slip | Safe withheld | First safe (ms) |
| --- | ---: | ---: | ---: | ---: |
| Unloading: dwell | 6 | 7 | 14 | 300 |
| Unloading: +accelerometer | 6 | 3 | 14 | 300 |
| Unloading: +gyro | 3 | 6 | 26 | 466 |
| Unloading: +either | 3 | 2 | 26 | 466 |
| Unloading: +longitudinal | 1 | 0 | 26 | 466 |
| Bilateral low traction: dwell, +accelerometer, +gyro, +either | 13 | 2 | 7 | 104 |
| Bilateral low traction: +longitudinal | 13 | 2 | 41 | 172 |

No method altered nominal admission in [3.5, 5) s (750/750), or in the
pre-intervention window of the two perturbed recordings. During [4, 4.25) s,
adding acceleration vetoed all 4 already-admitted dual-support slipping
ticks under low traction, but vetoed all 3 safely admitted ticks, too.
All methods still admitted the 2 off-support unloading ticks. After release
the acceleration veto removed four slipping ticks in the unloading case but
no unsupported ticks. Gyro/either imposed added delay and the accelerometer
did not help bilateral low-traction release. No variant clears the pilot
criterion: fewer off-model admissions in **both** release traces, no added
safe loss in nominal, and no delay to the first safe tick. Not a candidate
for a hard gate. An inertial transient is useful context; it does not prove
support, stable slip-free rolling, or absolute speed. No result at steady
common-mode slip or on physical TRON1 should be inferred.

## Reproduce

Download the original unmodified ZIPs from CI above as
`nominal.zip` (16459817293), `left_unloaded.zip` (16458109484),
and `both_low_traction.zip` (16459797332). The CLI checks exact SHA-256s
and each stream's 6000 aligned stamps. No simulator dependency for replay.

```sh
python3 robots/tron1/raw_imu_readmission.py /path/to/zips > report.json
(cd robots/tron1 && python3 -m unittest test_raw_imu_readmission test_fault_support test_imu_delta test_wheel_kinematics test_wheel_support)
```
