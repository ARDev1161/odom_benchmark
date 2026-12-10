# Hexapod: offline contact-conditioned foot-center velocity spike

This is a replay of the native Gazebo sensor capture in [#112](https://github.com/ARDev1161/odom_benchmark/pull/112),
[run 48559822896](https://github.com/ARDev1161/odom_benchmark/actions/runs/48559822896), artifact 16412892838.
Its ZIP is SHA-256 checked; the physical model is Xacro-expanded from upstream commit
`b146f84d58123caabfcea8fe2a5e2a353acc33de`. Kinematic chains use the six stock sphere centers,
real XYZ/RPY and measured named revolute axes; the URDF defines coincident `base_link` and
`base_footprint`, and the gyro sensor is directly on `base_link`.

* Producer inputs: URDF, measured JointState positions and velocities, measured base-frame angular
  velocity, and named native pad–floor contact events. No command, gait phase, pose/twist truth or
  reference timestamps enter the producer. The fixed 50 Hz simulation-time grid uses the newest
  sample at or before each tick; joint, gyro and contact are each bounded to 20 ms. A recent
  zero-point/invalid event or silence means support is unknown, not that the foot is airborne.
* With at least two fresh positive pads, estimate the torso velocity implied by each stationary
  foot center, `-J(q) dq/dt - omega × p(q)`, reject nonfinite or >2 m/s foot candidates, and take
  the componentwise median. No estimate is generated when fewer than two admissible candidates remain.
* Separate score uses exact stamp matches against a 40 ms centered ground-truth pose slope,
  rotated into the body frame. Exclude phase-boundary derivative windows or missing timestamp neighbors.
  Report zero translation on the same ticks, not all reference ticks, as the baseline.

| Phase | Matched/reference | XY RMSE: zero → FK (m/s) | XY p95: zero → FK (m/s) |
|---|---:|---:|---:|
| Standing (includes settling) | 147/148 | 0.00072 → 0.00059 | 0.000074 → 0.000157 |
| Forward | 298/298 | 0.10546 → 0.01002 | 0.12273 → 0.01489 |
| Turn | 198/198 | 0.06160 → 0.00572 | 0.06976 → 0.00992 |
| Stop | 98/98 | 0.00936 → 0.00089 | 0.01136 → 0.00160 |

Maximum paired joint age is 6 ms in forward and 5 ms during the turn; the gyro has exact stamps
on these paired ticks. Forward is body −Y in this model, not +X. The turn row measures translation
of the body during turning; it does not measure yaw accuracy. Standing p95 is slightly worse than
zero; vertical RMSE including spawn settling is 0.04214 m/s (zero: 0.04236 m/s).

Positive contact is not calibrated force or proof of no slip; the 13 mm spheres may roll and shift
their centers. A common slipping bias is not observable from foot agreement. This is one recorded
simulation run, with simulation-stamp causality, not ROS receipt-order latency, terrain robustness,
full odometry, covariance calibration, an integrated estimator, or physical validation.
The replay workflow pins the artifact and may need a new verified capture when it expires.
No production packages, gait, defaults, robot hardware, TF, or Nav2 are changed.
