#!/usr/bin/env bash
set -euo pipefail
px4="$(realpath "${1:?pinned PX4 checkout}")"
out="$(realpath -m "${2:?output}")"
venv="$(realpath "${3:?MAVSDK venv}")"
world="${4:-calibration_arena}"
route="${5:-}"; seed="${6:-0}"
flight_args=(--world "$world" --seed "$seed")
record_args=()
if [[ -n "$route" ]]; then flight_args+=(--route "$route"); record_args+=(--route-mode); fi
mkdir -p "$out"
test "$(git -C "$px4" rev-parse HEAD)" = 6ea3539157ca358c70a515878b77077af7d4611d
test "$(git -C "$px4/Tools/simulation/gz" rev-parse HEAD)" = e05f4312d3f28aa621157610584a4870406cb6d3
python3 benchmark/x500.py --world "$world" --model "$px4/Tools/simulation/gz/models/x500/model.sdf" --output "$out/world.sdf"
export GZ_SIM_RESOURCE_PATH="$px4/Tools/simulation/gz/models:${GZ_SIM_RESOURCE_PATH:-}"
export GZ_PARTITION=m11_x500
export GZ_IP=127.0.0.1
export LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=2 ROS_DOMAIN_ID=88 M11_SIM_ONLY=1 HEADLESS=1
unset DISPLAY
pids=()
cleanup(){ for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done; sleep 2; for pid in "${pids[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done; }
trap cleanup EXIT
setsid gz sim -s -r --headless-rendering --seed "$seed" -v 3 "$out/world.sdf" >"$out/gazebo.log" 2>&1 &
pids+=("$!")
for i in {1..30}; do if gz service -l | grep -q "/world/$world/scene/info"; then break; fi; sleep 1; done
gz service -l | grep "/world/$world/scene/info"
(
  cd "$px4/build/px4_sitl_default/rootfs"
  exec setsid env PX4_GZ_STANDALONE=1 PX4_GZ_MODEL_NAME=x500_0 PX4_SIM_MODEL=gz_x500 PX4_SYS_AUTOSTART=4001 PX4_GZ_WORLD="$world" ../bin/px4 -d
) >"$out/px4.log" 2>&1 &
pids+=("$!")
prefix="/world/$world/model/x500_0/link/base_link/sensor"
setsid ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
 "$prefix/imu_sensor/imu@sensor_msgs/msg/Imu[gz.msgs.IMU" "$prefix/navsat_sensor/navsat@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat" \
 '/model/x500_0/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' --ros-args \
 -r "$prefix/imu_sensor/imu:=/x500/imu" -r "$prefix/navsat_sensor/navsat:=/x500/gps" -r /model/x500_0/pose:=/benchmark/truth >"$out/bridge.log" 2>&1 &
pids+=("$!")
setsid "$venv/bin/python" benchmark/fly_x500.py --output "$out" "${flight_args[@]}" >"$out/flight.log" 2>&1 &
pids+=("$!")
if ! python3 benchmark/record_x500.py --output "$out" "${record_args[@]}"; then
  tail -n 70 "$out/px4.log" "$out/flight.log" "$out/bridge.log" || true
  gz topic -l || true
  exit 1
fi
cat "$out/flight-result.json"
