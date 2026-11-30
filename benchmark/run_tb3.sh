#!/usr/bin/env bash
set -euo pipefail
world="${1:?world}"
upstream="${2:?upstream checkout}"
output="${3:?output directory}"
seed="${4:-0}"
route="${5:-}"
mkdir -p "$output"
test "$(git -C "$upstream" rev-parse HEAD)" = 45633014a14e8f438495b532a723e4ad45cbbd31
python3 benchmark/turtlebot3.py --upstream "$upstream" --world "$world" --output "$output/world.sdf"
export GZ_SIM_RESOURCE_PATH="$upstream/turtlebot3_gazebo/models:${GZ_SIM_RESOURCE_PATH:-}"
export LIBGL_ALWAYS_SOFTWARE=1
export ROS_DOMAIN_ID=84
export GZ_PARTITION="m11_tb3_$world"
unset DISPLAY
gz sim -s -r --headless-rendering -v 3 --seed "$seed" "$output/world.sdf" >"$output/gazebo.log" 2>&1 &
gz_pid=$!
ros2 run ros_gz_bridge parameter_bridge \
 '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
 '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model' \
 '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU' \
 '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' \
 '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image' \
 '/model/turtlebot3_waffle_pi/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' \
 '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' \
 --ros-args -r /model/turtlebot3_waffle_pi/pose:=/benchmark/truth >"$output/bridge.log" 2>&1 &
bridge_pid=$!
pids=("$gz_pid" "$bridge_pid")
cleanup(){ kill "${pids[@]}" 2>/dev/null || true; wait "${pids[@]}" 2>/dev/null || true; }
trap cleanup EXIT
if [[ -n "$route" ]]; then
  ros2 run nav2_controller controller_server --ros-args --params-file robots/nav2/turtlebot3.yaml >"$output/nav2.log" 2>&1 &
  pids+=("$!")
  python3 benchmark/nav2_route.py --world "$world" --route "$route" --output "$output" >"$output/route.log" 2>&1 &
  pids+=("$!")
  python3 benchmark/record_tb3.py --output "$output" --seed "$seed" --route-mode
else
  python3 benchmark/record_tb3.py --output "$output" --seed "$seed"
fi
