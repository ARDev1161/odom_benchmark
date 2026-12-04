# Hexapod ROS 2 — седьмая платформа M11

01.12.2026. Selected candidate: ariegweomamerie/hexapod_ros2. Bring-up pending, separate from four original platforms and Go2/TRON1. Do not equate source repository demo with our measured results.

## Pinned upstream and alternatives
- [hexapod_ros2](https://github.com/ariegweomamerie/hexapod_ros2/tree/b146f84d58123caabfcea8fe2a5e2a353acc33de), revision b146f84d58123caabfcea8fe2a5e2a353acc33de. MIT root and gait package; description package has TODO license declaration, inherited asset attribution must be reviewed. ROS 2 Jazzy, Gazebo Sim 8, 18 leg joints + 2 camera pan/tilt joints, tripod gait, cmd_vel, IMU and RGB-D. README describes foot-contact state; verify whether measured contacts or commanded gait labels. Launch inspected: headless:=true, custom world, spawn pose and ordered ros2_control spawners. Need actual readiness and capture. Camera on movable head is particularly useful for timestamped extrinsics. Do not use its upstream SLAM or texture fixes as estimator ground truth.
- [Tiffany](https://github.com/SENAI4LIFE/tiffany_gazebo/tree/65979b3c8ae390047e58625709bf303ddbcd5c17), revision 65979b3c8ae390047e58625709bf303ddbcd5c17. Jazzy/Harmonic, gait and Nav2, attractive alternative; no root license identified at review, no copying until clarified.
- [RumbleX Nox](https://github.com/SteinRobotics/ros2_hexapod_rumblex/tree/2a29ca4f2430389fdafdbcd06eceae3bac63dc05), revision 2a29ca4f2430389fdafdbcd06eceae3bac63dc05. MIT, Gazebo Harmonic; development status and sensor/locomotion readiness require check.

## Why it matters
Unlike quadruped, more simultaneous supports and changing contact groups allow robust per-contact consistency, but shared body pose, calibration, IMU and correlated floor slip mean six legs are not six independent full pose sensors. Distinguish contact measurements, estimated contact, stance command and actual foot motion. Kinematic source may estimate relative motion from support geometry; slipping stance foot must not become a hard zero-velocity observation. Head-mounted camera adds time-varying TF and nontrivial lever-arm correction. IMU vibration and gait-induced periodic accelerations challenge stationary/gravity heuristics.

## Acceptance
1. License chain and dependency review; pin and build minimal simulator/gait, headless Gazebo common arena. Verify all real publisher identities and actual sensed joint positions (not command/visualization publisher). Sensor rates, time stamps, frames, calibration, lineage. Contact sensor only if physically modeled and independently published; no truth/command fed into estimator.
2. Sustained standing/walking/turning, finite body orientation, actual displacement; no fall, no ideal kinematic teleport. Test gait timing and readiness. Capture raw joint/IMU/RGB-D plus independent evaluator-only truth; optional LiDAR only with actual verified sensor and documented variant.
3. Shared 12 routes × five seeds = 60 planned nominal recordings after clearance and walking-control feasibility. Same geometry across applicable platforms, no silent skip or route tuning to algorithm. Separate controller-only references.
4. Compare contact/kinematic estimation and independent visual/inertial sources with single-leg/contact-group slip, contact ambiguity, motion of head camera, dropouts, noise and recovery. Test SE3 and compatible SE2 projection; report coverage, ATE/RPE, false isolation, CPU/RSS/latency. Use held-out data for generalization, no automatic production promotion.

No build or simulation claimed. Keep simulation dependencies outside libodom/odom_ros2.
