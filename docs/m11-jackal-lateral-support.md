# Jackal: lateral support and local validity (M11, simulation only)

## Finding from pinned records

Run [48433247578](https://github.com/ARDev1161/odom_benchmark/actions/runs/48433247578) replayed calibration_arena/cross_loop seed 3 (capture artifact 16343883747 from 48424653724). The exact candidate inputs are replay artifact 16346759745, events SHA256 `a20a6384d02426dabfb46ec5e605f6ca07ecd46a9c389ed79fa68e4ed2c01e97`, and core `db342075f18622782e7d81c15d06bf6eef229229`.

Jackal wheel + gyro accepted all 15,571 wheel and 15,631 gyro events on both EKF and UKF, initial gauge present, zero sticky trajectory gaps, and zero valid SE(2) ticks. It is an availability limitation, not an absent or rejected input. Adding recorded LiDAR gave 99.630% evaluator availability with 5.09 cm EKF / 5.14 cm UKF ATE RMSE under the uncalibrated pilot covariance. Those errors are on valid supported ticks in one simulation, not physical Jackal accuracy.

Jackal wheel source is differential (`wheel_twist`: vx, wz), while Ridgeback's captured mecanum wheel source is `wheel_planar_twist`: vx, vy, wz; gyro supplies wz only. libodom's `PlanarEstimator::observability` distinguishes physical and model-supported axes: `motion_valid` requires supported vx, vy and wz plus physical evidence; the reference-linear model also requires supported yaw. `make_estimate` adds freshness and absence of a sticky gap for `local_valid`. With no admitted lateral observation or explicit model support, Jackal's vy axis is unsupported. A skating/slipping differential base does not yield measured zero vy; never switch its producer to the mecanum model or interpret invalid full pose as zero longitudinal motion.

## Check

The dedicated workflow builds the real replay CLI pinned to the same core, verifies the upstream ZIP and events digests, and runs both backends using only recorded events. It checks wheel+gyro alone, actual LiDAR support, and deterministic two-second blackouts at three clock positions. It removes whole LiDAR intervals touching the blackout, retains every wheel/gyro event and clock tick, verifies lateral support and validity disappear in the interior and measures when they return. Ground truth is absent from this audit. Recovery means a newly validated estimate, not unchanged integration through the outage; post-outage pose error is not an acceptance metric here.

Use a genuinely independent lateral source such as scan matching to restore full-planar validity in this baseline. A future, distinctly labelled bounded nonholonomic fallback would require separate slip/accuracy and risk evidence; it is not included or implied. No core, producer, defaults, tolerance, TF, Nav2 or robot changes.
