# Go2 native D455 depth capture for an independent motion anchor

The modeled D455 and the L1 GPU LiDAR are both present in upstream
`Quad-Kinematics/unitree-go2-ros2-gazebo` at
`3f25da71c59a37c96ab7631855962f76d02eff9c`. The ordinary headless scenario
intentionally removes both sensors and the Gazebo rendering system. The new,
isolated workflow preserves only the existing 640 × 480, 15 Hz D455 RGBD
sensor alongside the existing IMU. No modeled mount, camera setting, room,
controller, or previously captured route is altered.

The independent listener records metric depth and exact-stamp camera
intrinsics via ROS; it never subscribes to truth, contact, joint, or odometry
topics. The archived samples are every fourth native pixel in each axis,
with full-resolution K; pixel `(i,j)` was sampled at `(4i,4j)`. Missing or
duplicate depth stamps and inconsistent intrinsics are not repaired. The
standalone motion logger still captures Gazebo pose **for evaluation only**.
The capture declares a minimum travel of 0.25 m and requires temporally
paired nontrivial rendered depth during the command window. Depth image
change can be caused by translation, rotation, and occlusion; it is not a
velocity or trajectory error metric.

This is a transport/availability gate for an **independent simulated
measurement source**, not a body-translation estimate, a remedy for slip, or
a validation of actual Go2 hardware. Next measure geometry-constrained
relative motion on these archives and an independent turn/slip fixture;
score against simulator truth only after generating estimates.
