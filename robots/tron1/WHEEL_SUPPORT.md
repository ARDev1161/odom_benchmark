# TRON1 wheel support audit (simulation only)

The historical IMU/joint-rate capture has no measured wheel support, slip,
or recorded absolute attitude. The pinned WF_TRON1A
[model](https://github.com/limxdynamics/tron1-robot-description/blob/8e44031d1e7aebb54e493f100c9d10a6963d9855/pointfoot/WF_TRON1A/xml/robot.xml)
declares 0.127 m collision radii and local +Y axes for both named
wheel hinges. `radius × joint rate` therefore measures circumferential
speed relative to the moving lower leg, not base longitudinal speed.
Articulation, base rotation/tilt, contact and slip all affect that mapping.

The opt-in `--wheel-support-eval` capture adds a separate
`wheel_support_eval.jsonl` on the **same clock** as the unmodified sensor
records. It logs supported wheel-floor contacts (positive normal force),
maximum tangential material-point slip over each wheel's active contacts
(`mj_jac` and the simulator state), axle tilt, and base tilt. No support
means null, never a zero-slip or zero-velocity observation. Only the floor
plane counts as support. The reporter uses the learned controller's existing
12-second stand, straight, turn and stop fixture, with no policy changes. It
reports per-phase contact fractions, dual-support slip p95/max, tilt, and a
separately named encoder spin-speed magnitude. CI verifies sample pairing
and fixture coverage; it does not set hardware slip or tilt thresholds.

The evaluator stream uses privileged simulator state and is **not an
estimator input**. A later candidate should transform measured gyro and
joint position/rates with articulated geometry and verify a separate contact
measurement or confidence gate before producing a body velocity. It must
validate loss of contact and slip on separate recordings and use simulator
truth only for scoring. No robot commands, base twist, ROS changes, or
production rollout are part of this PR.
