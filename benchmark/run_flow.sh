#!/usr/bin/env bash
set -euo pipefail
upstream="${1:?pinned upstream}"; out="${2:?output}"
world="${3:-calibration_arena}"; route="${4:-}"; seed="${5:-0}"
args=()
if [[ -n "$route" ]]; then args+=(--full-texture); fi
mkdir -p "$out"
test "$(git -C "$upstream" rev-parse HEAD)" = 45633014a14e8f438495b532a723e4ad45cbbd31
python3 benchmark/flow_world.py --upstream "$upstream" --output "$out/world.sdf" --world "$world" --texture-seed "$((311+seed))" "${args[@]}"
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
rec_args=(--output "$out" --seed "$seed")
if [[ -n "$route" ]]; then
  setsid ros2 run nav2_controller controller_server --ros-args --params-file robots/nav2/turtlebot3.yaml >"$out/nav2.log" 2>&1 &
  pids+=("$!")
  setsid python3 benchmark/nav2_route.py --world "$world" --route "$route" --output "$out" >"$out/route.log" 2>&1 &
  pids+=("$!")
  rec_args+=(--route-mode)
else
  rec_args+=(--seconds 12)
fi
if ! python3 benchmark/flow_record.py "${rec_args[@]}"; then
 cat "$out/route-result.json" 2>/dev/null || true
 tail -n 80 "$out/nav2.log" "$out/route.log" 2>/dev/null || true
 tail -n 80 "$out/gazebo.log" "$out/bridge.log" || true
 exit 1
fi
