#!/usr/bin/env bash
set -euo pipefail
robot="${1:?robot}"
world="${2:?world}"
out="$(realpath -m "${3:?output}")"
mkdir -p "$out/setup"
cp "robots/clearpath/$robot.yaml" "$out/setup/robot.yaml"
python3 benchmark/worlds.py --output "$out/worlds"
# Add missing built-in IMU magnetometer system; world geometry unchanged.
python3 - "$out/worlds/$world.sdf" <<'PY'
import sys,xml.etree.ElementTree as ET
p=sys.argv[1];root=ET.parse(p)
ET.SubElement(root.getroot().find("world"),"plugin",filename="gz-sim-magnetometer-system",name="gz::sim::systems::Magnetometer")
root.write(p,encoding="utf-8",xml_declaration=True)
PY
export LIBGL_ALWAYS_SOFTWARE=1
export ROS_DOMAIN_ID=86
export GZ_PARTITION="m11_${robot}_${world}"
export GZ_SIM_RESOURCE_PATH="$(echo "$AMENT_PREFIX_PATH" | sed 's@:@/share:@g')/share:${GZ_SIM_RESOURCE_PATH:-}"
unset DISPLAY
pids=()
cleanup(){ for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done; sleep 2; for pid in "${pids[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done; }
trap cleanup EXIT
setsid gz sim -s -r --headless-rendering --seed 0 -v 3 "$out/worlds/$world.sdf" >"$out/gazebo.log" 2>&1 &
pids+=("$!")
for i in {1..30}; do if gz service -l | grep -q "/world/$world/create"; then break; fi; sleep 1; done
gz service -l | grep "/world/$world/create"
setsid ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' "/world/$world/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V" --ros-args -r "/world/$world/pose/info:=/benchmark/truth" >"$out/truth-bridge.log" 2>&1 &
pids+=("$!")
setsid ros2 launch clearpath_gz robot_spawn.launch.py "setup_path:=$out/setup/" "world:=$world" rviz:=false use_sim_time:=true z:=0.15 >"$out/spawn.log" 2>&1 &
pids+=("$!")
python3 benchmark/record_clearpath.py --robot "$robot" --output "$out"
