#!/usr/bin/env bash
set -euo pipefail
model="${1:?pinned PX4 Gazebo models checkout}"
out="${2:?output}"
seed="${3:?seed}"
test "$(git -C "$model" rev-parse HEAD)" = e05f4312d3f28aa621157610584a4870406cb6d3
mkdir -p "$out"
python3 benchmark/x500_static.py world "$model/models/x500_base/model.sdf" "$out/imu-world.sdf"
export GZ_PARTITION="m11-x500-static-${seed}-$$" GZ_IP=127.0.0.1 ROS_DOMAIN_ID=89 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
pids=()
cleanup() {
    for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
    for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
setsid gz sim -s -r --seed "$seed" -v 3 "$out/imu-world.sdf" > "$out/gazebo.log" 2>&1 &
pids+=("$!")
setsid ros2 run ros_gz_bridge parameter_bridge '/x500_stationary/imu@sensor_msgs/msg/Imu[gz.msgs.IMU' > "$out/bridge.log" 2>&1 &
pids+=("$!")
if ! python3 benchmark/x500_static.py capture "$out/imu.jsonl" | tee "$out/session.txt"; then
    tail -n 60 "$out/gazebo.log" "$out/bridge.log" || true
    exit 1
fi
