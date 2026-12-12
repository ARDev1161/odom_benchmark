#!/usr/bin/env bash
set -e -o pipefail
if [ "${GITHUB_ACTIONS:-}" != true ]; then
  echo "Use the isolated hosted CI workflow for this simulated motion probe." >&2
  exit 2
fi
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=126
export GZ_PARTITION="m11_go2_${GITHUB_RUN_ID:-manual}_${GITHUB_RUN_ATTEMPT:-1}"
export LIBGL_ALWAYS_SOFTWARE=1
source /opt/ros/jazzy/setup.bash
source "${GO2_OVERLAY:?}/setup.bash"
script_dir="$(cd -- "$(dirname -- "$0")" && pwd)"
output="$(realpath -m "${1:-output/go2}")"
mkdir -p "$output"
desc="$(ros2 pkg prefix --share unitree_go2_description)"
model="$(ros2 pkg prefix --share unitree_go2_sim)"
xacro "$desc/urdf/unitree_go2_robot.xacro" \
  robot_controllers:="$model/config/ros_control/ros_control.yaml" >"$output/raw.urdf"
python3 "$script_dir/scenario.py" "$output" --prepare "$desc/worlds/default.sdf" "$output/raw.urdf"

pids=()
cleanup() {
  for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
  rm -f "$output/"{raw.urdf,go2.urdf,headless.sdf,champ-urdf.yaml,converted.sdf,go2-contact.sdf}
}
trap cleanup EXIT
bg() { local log="$1"; shift; setsid "$@" >"$output/$log.log" 2>&1 & pids+=("$!"); }

model_file="$output/go2.urdf"
contact_args=()
if [[ "${GO2_CONTACT_AUDIT:-0}" == 1 ]]; then
  gz sdf -p "$output/go2.urdf" >"$output/converted.sdf"
  python3 "$script_dir/contact_probe.py" instrument "$output"
  if [[ -n "${GO2_SLIP_PLUGIN:-}" ]]; then
    python3 "$script_dir/material_slip.py" "$output" --instrument
  fi
  model_file="$output/go2-contact.sdf"
  for leg in lf rf lh rh; do
    contact_args+=("/m11_go2_contact/$leg@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts")
  done
fi
depth_args=()
if [[ "${GO2_DEPTH_AUDIT:-0}" == 1 ]]; then
  depth_args+=('/d455/depth_image@sensor_msgs/msg/Image[gz.msgs.Image'
              '/d455/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo')
fi
bg gazebo gz sim -s -r -v 3 --headless-rendering "$output/headless.sdf"
ready=false
for i in {1..45}; do
  if timeout 3 gz service -l | grep -Fx /world/default/create >/dev/null; then
    ready=true
    break
  fi
  sleep 1
done
if [ "$ready" != true ]; then echo "Gazebo spawn service never appeared" >&2; exit 1; fi
bg state_publisher ros2 run robot_state_publisher robot_state_publisher "$output/go2.urdf" --ros-args -p use_sim_time:=true
bg bridge ros2 run ros_gz_bridge parameter_bridge \
  '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
  '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU' \
  '/m11_go2_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry' "${contact_args[@]}" "${depth_args[@]}" \
  --ros-args -r /m11_go2_truth:=/reference/go2_truth
timeout 50 ros2 run ros_gz_sim create -world default -name go2 -file "$model_file" -z 0.375 \
  >"$output/spawn.log" 2>&1
bg champ ros2 run champ_base quadruped_controller_node --ros-args \
  -p use_sim_time:=true -p gazebo:=true -p hardware_connected:=false \
  -p publish_joint_states:=false -p publish_joint_control:=true -p publish_foot_contacts:=false \
  -p close_loop_odom:=true \
  -p joint_controller_topic:=joint_group_effort_controller/joint_trajectory \
  --params-file "$output/champ-urdf.yaml" \
  --params-file "$model/config/joints/joints.yaml" \
  --params-file "$model/config/links/links.yaml" \
  --params-file "$model/config/gait/gait.yaml"
timeout 100 ros2 run controller_manager spawner joint_states_controller joint_group_effort_controller \
  --controller-manager-timeout 60 --switch-timeout 20 >"$output/controllers.log" 2>&1
timeout 45 ros2 control list_controllers >"$output/controller-state.log"
if [ "$(grep -c 'active' "$output/controller-state.log")" -ne 2 ] ||
  grep -Eq 'inactive|unconfigured' "$output/controller-state.log"; then
  echo "Both commanded controllers must be active" >&2; exit 1
fi
if [[ "${GO2_CONTACT_AUDIT:-0}" == 1 ]]; then
  rm -f "$output/"{contact-ready,contact-stop}
  bg contacts python3 "$script_dir/contact_probe.py" record "$output"
  contact_pid="${pids[-1]}"
  for i in {1..80}; do
    [[ -f "$output/contact-ready" ]] && break
    sleep .1
  done
  [[ -f "$output/contact-ready" ]] || { cat "$output/contacts.log"; exit 1; }
fi
if [[ "${GO2_DEPTH_AUDIT:-0}" == 1 ]]; then
  rm -f "$output/"{depth-ready,depth-stop}
  bg depth python3 "$script_dir/depth_probe.py" "$output"
  depth_pid="${pids[-1]}"
  for i in {1..300}; do
    [[ -f "$output/depth-ready" ]] && break
    kill -0 "$depth_pid" 2>/dev/null || break
    sleep .1
  done
  if [[ ! -f "$output/depth-ready" ]]; then
    timeout 5 gz topic -l | sort || true
    cat "$output/depth.log" || true
    exit 1
  fi
fi
scenario_status=0
PYTHONDONTWRITEBYTECODE=1 python3 "$script_dir/scenario.py" "$output" || scenario_status=$?
if [[ "${GO2_DEPTH_AUDIT:-0}" == 1 ]]; then
  touch "$output/depth-stop"
  depth_status=0
  wait "$depth_pid" || depth_status=$?
  cat "$output/depth.log"
  if [[ "$scenario_status" == 0 && "$depth_status" != 0 ]]; then exit "$depth_status"; fi
fi
if [[ "$scenario_status" != 0 ]]; then exit "$scenario_status"; fi
if [[ "${GO2_CONTACT_AUDIT:-0}" == 1 ]]; then
  touch "$output/contact-stop"
  wait "$contact_pid"
  python3 "$script_dir/contact_probe.py" report "$output"
fi
