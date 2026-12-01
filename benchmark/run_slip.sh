#!/usr/bin/env bash
set -euo pipefail
upstream="${1:?pinned upstream}"; out="${2:?output}"
profile="${3:?friction profile}"; seed="${4:-0}"
mkdir -p "$out"
test "$(git -C "$upstream" rev-parse HEAD)" = 45633014a14e8f438495b532a723e4ad45cbbd31
python3 benchmark/slip_world.py --upstream "$upstream" --output "$out/world.sdf" --profile "$profile" --seed "$seed"
export GZ_SIM_RESOURCE_PATH="$upstream/turtlebot3_gazebo/models:${GZ_SIM_RESOURCE_PATH:-}"
export GZ_PARTITION=m11_flow GZ_IP=127.0.0.1 ROS_DOMAIN_ID=87 LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=2
unset DISPLAY
pids=()
cleanup(){ for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done; sleep 2; for pid in "${pids[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done; }
trap cleanup EXIT
setsid gz sim -s -r --headless-rendering -v 3 --seed "$seed" "$out/world.sdf" >"$out/gazebo.log" 2>&1 &
pids+=("$!")
setsid ros2 run ros_gz_bridge parameter_bridge \
 '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
 '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model' \
 '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU' \
 '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' \
 '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image' \
 '/down_flow/image@sensor_msgs/msg/Image[gz.msgs.Image' \
 '/model/turtlebot3_waffle_pi/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' \
 '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' \
 --ros-args -r /model/turtlebot3_waffle_pi/pose:=/benchmark/truth >"$out/bridge.log" 2>&1 &
pids+=("$!")
if ! python3 benchmark/slip_record.py --output "$out" --seed "$seed" --seconds 24; then
  tail -n 80 "$out/gazebo.log" "$out/bridge.log" || true
  exit 1
fi
