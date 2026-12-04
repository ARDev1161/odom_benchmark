# LimX TRON1 Wheel-Foot — шестая платформа M11

01.12.2026. Selected candidate, bring-up pending. Preserve original four-robot acceptance and separate Go2 extension (#47). Do not count planned runs as actual measurements.

## Pinned upstream
- Official [model](https://github.com/limxdynamics/tron1-robot-description/tree/8e44031d1e7aebb54e493f100c9d10a6963d9855), Apache-2.0, revision 8e44031d1e7aebb54e493f100c9d10a6963d9855. Select WF_TRON1A (8 actuated DoF, two powered wheels, articulated legs); WF_TRON1B not a separate platform in the matrix.
- Official [Gazebo simulator](https://github.com/limxdynamics/tron1-gazebo-ros2/tree/6948d1ec2d661f939f2432dc74c9274c711c17bf), Apache-2.0, revision 6948d1ec2d661f939f2432dc74c9274c711c17bf. SDK-based joint and IMU state, upstream ROS 2 Iron and gazebo_ros2_control (Classic); not a verified Jazzy/Harmonic implementation. Prebuilt SDK redistribution/ABI review required.
- Official [controller and pretrained policies](https://github.com/limxdynamics/tron1-rl-deploy-ros2/tree/19e604c10fa720a8fc509f270e704641e07a81d5), Apache-2.0 repository, revision 19e604c10fa720a8fc509f270e704641e07a81d5. WheelfootController, WF_TRON1A ONNX policy and encoder, cmd_vel. Verify model-weight and binary terms and pin one existing policy. CPU ONNX inference candidate; do not train new policy merely for benchmark.
- Fallback investigation [Sndcooper/Bipedal-Gazebo](https://github.com/Sndcooper/Bipedal-Gazebo/tree/b41a9fccd1a8e2d0154e19cf9f9aa298677f49c6), MIT, revision b41a9fccd1a8e2d0154e19cf9f9aa298677f49c6. Actual launch describes pitch-only controller and old Fortress dependencies despite broader README claims; not a verified long-route controller. Do not silently substitute.

## Why it matters
Self-balancing wheeled articulated base, significant changing pitch/roll, varying sensor height and wheel-to-body lever arm, contact changes and slip. Unlike fixed differential chassis, body angular motion and leg motion affect sensor-origin velocity. Wheel rotation does not directly measure body displacement. Use full rigid-body/kinematic transform and SE(3) where required; compare SE(2) projection only in compatible conditions. Gravity/tilt handling, frame transport, motion-model uncertainty, wheel slip, contact loss and camera scale are key tests. A fixed sensor height or mandatory zero lateral velocity must not enter the common fusion.

## Acceptance
1. Audit licensing of assets, policies, SDK. Adapt controller interface/model for Jazzy/Harmonic or explicitly document a separate simulator adapter (no silent physics substitution). Do not copy unverified binaries. Local-only simulation, no hardware control.
2. Headless upright readiness and sustained controlled stand/drive/turn/brake, no fall or artificial support. Use existing balance controller independent of evaluated estimator. Disable hardware network path, isolate any controller-only references. Capture actual wheel and leg joint states, IMU specific force and angular rates, optional camera/LiDAR/contact measurements after verifying model and rates. Ground truth evaluator-only; don't count policy output or simulator contact label as independent physical observation.
3. Common route footprint and slope clearance; 12 routes × 5 seeds = 60 planned nominal captures. No test claim until artifacts/coverage gates pass. Preserve exact calibration, route, controller/model hashes and source lineage.
4. Test additional posture changes (stationary articulation, starts/stops, turn, tilt, dynamic camera height), physical slip, sensor ablation and recovery; compare algorithms without changing general thresholds on held-out data. Metrics: SE3/SE2, ATE/RPE, observability, validity, false isolation, CPU/RSS/tail latency.

No build, simulation or production code change in this selection note.
