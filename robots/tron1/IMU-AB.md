# WF_TRON1A IMU-only A/B

Both cores replay the same digest-verified artifact from successful CPU MuJoCo
capture [48112158451](https://github.com/ARDev1161/odom_benchmark/actions/runs/48112158451),
not a new simulation. The simulated gyro (rad/s) and specific force (m/s²) come
from the body-aligned IMU site and contiguous 500 Hz simulation stamps.

Both runs use the predeclared upright zero-velocity fixture reset, known
z=0.90782 m and gravity -9.81 m/s². Neither the balance transient nor later
zero-command intervals are assumed stationary. The reference pose rows are
never read by the input preparer or the estimator; they are used only by the
SE(3) evaluator. The time offset merely avoids an ambiguous stamp of zero.

The same disposable copy of the benchmark C++ replay driver for both cores
sets the correct spawn z/gravity, disables positioning sources, and otherwise
preserves the existing inertial interval and dropout behavior. It tests
nominal IMU-only propagation, withholding all IMU for 3–6 seconds (no false
validity beyond the gap), and withholding it from start (no valid output).
A/B compares common valid support separately from per-version validity and
maximum valid-pose gaps.

This is open-loop propagation under a declared simulator prior, not general
odometry accuracy acceptance or an estimator using wheels, contacts, cameras
or standing balance as an external correction. One trajectory and no
hardware evidence. Wheel/leg joint data in the capture are not fused here.
