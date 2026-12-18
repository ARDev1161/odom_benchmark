#!/usr/bin/env bash
set -euo pipefail
robot="${1:?robot}"
world="${2:?world}"
out="$(realpath -m "${3:?output}")"
route="${4:-}"; seed="${5:-0}"
longitudinal="${M11_JACKAL_LONGITUDINAL_PROFILE:-}"
spawn_z=0.15
longitudinal_seed=87
if [[ "${M11_JACKAL_TURN_STOP_HOLDOUT:-0}" == 1 ]]; then
  [[ "$longitudinal" == flat || "$longitudinal" == downhill ]]
  longitudinal_seed="$(PYTHONPATH=benchmark python3 -c 'from jackal_turn_stop import SEED; print(SEED)')"
fi
if [[ -n "$longitudinal" ]]; then
  [[ "$robot" == jackal && "$world" == calibration_arena && -z "$route" &&
      "$seed" == "$longitudinal_seed" && ( "$longitudinal" == flat || "$longitudinal" == incline || "$longitudinal" == downhill ) ]]
  spawn_z="$(PYTHONPATH=benchmark python3 -c 'import sys; from jackal_longitudinal_course import spawn_z; print(spawn_z(sys.argv[1]))' "$longitudinal")"
fi
mkdir -p "$out/setup"
cp "robots/clearpath/$robot.yaml" "$out/setup/robot.yaml"
if [[ "$robot" == jackal ]]; then ns=j100_0000; else ns=r100_0000; fi
# Generate official description once, then add only a model-specific truth publisher.
ros2 run clearpath_generator_common generate_description -s "$out/setup/"
ros2 run clearpath_generator_common generate_semantic_description -s "$out/setup/"
ros2 run clearpath_generator_gz generate_launch -s "$out/setup/"
ros2 run clearpath_generator_gz generate_param -s "$out/setup/"
python3 - "$out/setup/robot.urdf.xacro" <<'PY'
import sys
from pathlib import Path
p=Path(sys.argv[1]);s=p.read_text()
assert s.count("</robot>")==1
plugin="""<gazebo><plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
<publish_link_pose>false</publish_link_pose><publish_visual_pose>false</publish_visual_pose>
<publish_collision_pose>false</publish_collision_pose><publish_sensor_pose>false</publish_sensor_pose>
<publish_model_pose>true</publish_model_pose><publish_nested_model_pose>false</publish_nested_model_pose>
<use_pose_vector_msg>true</use_pose_vector_msg><update_frequency>50</update_frequency><static_publisher>false</static_publisher>
</plugin></gazebo>"""
p.write_text(s.replace("</robot>",plugin+"\n</robot>"))
PY
python3 benchmark/worlds.py --output "$out/worlds"
if [[ -n "$longitudinal" ]]; then
  python3 benchmark/jackal_longitudinal_course.py "$longitudinal" "$out/worlds/$world.sdf"
fi
# Add missing built-in IMU magnetometer system; world geometry unchanged.
python3 - "$out/worlds/$world.sdf" <<'PY'
import sys,xml.etree.ElementTree as ET
p=sys.argv[1];root=ET.parse(p)
ET.SubElement(root.getroot().find("world"),"plugin",filename="gz-sim-magnetometer-system",name="gz::sim::systems::Magnetometer")
root.write(p,encoding="utf-8",xml_declaration=True)
PY
export LIBGL_ALWAYS_SOFTWARE=1
export LP_NUM_THREADS=2
export ROS_DOMAIN_ID=86
export GZ_PARTITION="m11_${robot}_${world}"
export GZ_SIM_RESOURCE_PATH="$(echo "$AMENT_PREFIX_PATH" | sed 's@:@/share:@g')/share:${GZ_SIM_RESOURCE_PATH:-}"
unset DISPLAY
pids=()
cleanup(){ for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done; sleep 2; for pid in "${pids[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done; }
trap cleanup EXIT
setsid gz sim -s -r --headless-rendering --seed "$seed" -v 3 "$out/worlds/$world.sdf" >"$out/gazebo.log" 2>&1 &
pids+=("$!")
for i in {1..30}; do if gz service -l | grep -q "/world/$world/create"; then break; fi; sleep 1; done
gz service -l | grep "/world/$world/create"
setsid ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' "/model/$ns/robot/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V" --ros-args -r "/model/$ns/robot/pose:=/benchmark/truth" >"$out/truth-bridge.log" 2>&1 &
pids+=("$!")
setsid ros2 launch clearpath_gz robot_spawn.launch.py "setup_path:=$out/setup/" "world:=$world" rviz:=false use_sim_time:=true generate:=false "z:=$spawn_z" >"$out/spawn.log" 2>&1 &
pids+=("$!")
python3 benchmark/wait_clearpath_controllers.py --namespace "$ns" | tee "$out/controller-gate.log"
if [[ "${M11_CAPTURE_STATIC_MOUNTS:-0}" == 1 ]]; then
  python3 benchmark/capture_clearpath_mounts.py --robot "$robot" --output "$out/static-mounts.jsonl"
fi
args=(--robot "$robot" --output "$out" --seed "$seed")
if [[ -n "$route" ]]; then
  python3 benchmark/clearpath_nav2_config.py --robot "$robot" --output "$out/controller.yaml"
  setsid ros2 run nav2_controller controller_server --ros-args --params-file "$out/controller.yaml" -r cmd_vel:="/$ns/cmd_vel" >"$out/nav2.log" 2>&1 &
  pids+=("$!")
  setsid python3 benchmark/nav2_route.py --robot "$robot" --world "$world" --route "$route" --output "$out" >"$out/route.log" 2>&1 &
  pids+=("$!")
  args+=(--route-mode)
fi
if ! python3 benchmark/record_clearpath.py "${args[@]}"; then
  cat "$out/route-result.json" 2>/dev/null || true
  tail -n 80 "$out/nav2.log" "$out/route.log" 2>/dev/null || true
  gz topic -l > "$out/gz-topics.txt" || true
  timeout 8 gz topic -e -n 1 -t "/model/$ns/robot/pose" > "$out/model-pose-sample.txt" 2>&1 || true
  tail -n 70 "$out/spawn.log" || true
  cat "$out/gz-topics.txt" "$out/model-pose-sample.txt" || true
  exit 1
fi
