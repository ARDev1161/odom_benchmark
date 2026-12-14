# Jackal: longitudinal wheel bias during LiDAR outage

This is a new **measurement-fault replay** on the previously recorded
warehouse/serpentine Gazebo route (seed 74), not a new run of the physics or a
physical test of tire slip. It tests whether the optional benchmark lateral
prior can retain a valid output while longitudinal wheel velocity is wrong.
It does not test the pinned ROS wrapper.

## Fixed protocol

Use acquired seed-74 Gazebo events (asset 16640628829), pinned exact replay and
unchanged core. Choose the three previously defined windows (strongest left/right
sensor-measured yaw and separate moving straight). Compare matched control,
wheel-vx gain 1.5, and yaw-disagreement control (+0.30 rad/s wheel yaw).
Each injection lasts exactly 800 ms, starting 600 ms into the outage; drop only
LiDAR events in the two-second window. This is an independent fault overlay,
not a new capture or dynamics/slip experiment. Do not change timestamps, other
fields, sensor order, truth, defaults or thresholds. Replay both existing policies
on both backends; also test wheel gain with LiDAR intact. Score matching ticks
and display risk using absolute position errors, not just validity rate.
Keep frozen data transformations independent of any truth; use truth only after
all replay results are collected. Check fault confinement, unchanged admission
of physical sources between policies, 20 ms grid, pre-injection equivalence,
deterministic replay, mode coverage and recovery. No hardware/ROS changes.

## Reproduction

- Replay base: `028d769e56747af89e95e0af41a2955be88e7343`; libodom
  `db342075f18622782e7d81c15d06bf6eef229229`; mherb/kalman
  `9f40c2f7bedb08e964297a00a2b9360036590896`.
- [Sensor archive 16640628829](https://github.com/ARDev1161/odom_benchmark/actions/runs/49029952339/artifacts/16640628829)
  SHA-256 `f5683ada269fcf7bbd6332c81e9bd520d11bdd7ad559509a10e3994a8aec86b6`;
  capture producer `314fc1ce153db13d5458c7cd2ac5ca246ca81345`; RF2O
  `997c5ea54d1db0e815a84177fba25f05e8502319`. Verify the download and extracted
  files before replay.
- Build `clearpath_replay` as in `.github/workflows/m11-jackal-warehouse-replay.yml`,
  with `-DBENCHMARK_WITH_JACKAL_FALLBACK=ON` and Eigen 3.4. Run:

```sh
bash benchmark/verify_jackal_wheel_fault.sh fixture build-replay/clearpath_replay /tmp/jackal-wheel-audit
```

The output directory must not exist. The script repeats the audit, compares
report bytes and prints the hash. The source events and replay are unmodified.

## Results

For each estimator, there were exactly 40 modified wheel events in each trial.
Numbers below compare the optional fallback against itself on matching timestamps,
with and without the wheel gain error and with the same two-second lidar dropout.
Position values are XY RMSE against independent Gazebo truth.

| Section | Valid fallback samples during gain fault, out of 40 | EKF RMSE in fault (cm) | EKF RMSE in first second after blackout (cm) | UKF RMSE in first second after blackout (cm) |
|---|---:|---:|---:|---:|
| Left | 37 | 1.93 → 1.88 | 0.51 → 2.10 | 0.42 → 1.94 |
| Right | 40 | 3.01 → 3.00 | 2.71 → 3.30 | 2.35 → 3.07 |
| Straight | 40 | 4.73 → 8.67 | 4.74 → 12.57 | 4.71 → 12.52 |

Validity did not change under longitudinal bias (97/100, 100/100, 100/100
across each entire blackout, on both filters); the strict profile produced no
valid outputs in the 800 ms injection window. Unlike longitudinal gain, the
positive yaw-disagreement control removed model support on all but the first
of those 40 ticks (58/100 valid across each entire dropout).
Physical support returned at 160/160/180 ms with each intervention; it did not
reset accumulated position error. Keeping lidar present maintained 40/40
validity, but the straight EKF post-window error still grew 4.74 → 12.39 cm.
This extra control matters: the weakness is **not caused only by the reserve**.
The current wheel/gyro consistency gate compares yaw and cannot independently
validate forward speed. In this case the lidar twist does not anchor absolute
position and only partially counteracts the wheel fault. The result does not
justify changing the yaw gate or any parameters on a real robot; a future
test should evaluate independent longitudinal evidence and false positives.
Ground truth was only used in scoring.

The two local runs produced identical 60 pose timelines and report SHA-256
`76332c1834da2d677c138f8286e385322d66e4abf26d4906c8871f9afe4f3376`.
Timing and RSS in the underlying executable's intermediate summaries are
not part of the deterministic proof and were not scored.
