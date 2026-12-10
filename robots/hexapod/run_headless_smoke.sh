#!/usr/bin/env bash
set -eo pipefail
if (( $# != 2 )); then
  echo "usage: $0 <built workspace> <result directory>" >&2
  exit 2
fi
workspace="$(realpath "$1")"
mkdir -p "$2"
results="$(realpath "$2")"
smoke_dir="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/jazzy/setup.bash
source "$workspace/install/setup.bash"
set -u
export M11_HEXAPOD_SIM=1 ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="m11-hexapod-$UID-$$"
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
sim_pid=''
gait_pid=''
cleanup() {
  for pid in "$gait_pid" "$sim_pid"; do
    [[ -z "$pid" ]] || kill -INT -- "-$pid" 2>/dev/null || true
  done
  for _ in {1..30}; do
    local alive=0
    for pid in "$gait_pid" "$sim_pid"; do
      if [[ -n "$pid" ]] && kill -0 -- "-$pid" 2>/dev/null; then alive=1; fi
    done
    (( alive )) || break
    sleep 0.2
  done
  for pid in "$gait_pid" "$sim_pid"; do
    [[ -z "$pid" ]] || kill -TERM -- "-$pid" 2>/dev/null || true
    [[ -z "$pid" ]] || wait "$pid" || true
  done
}
trap cleanup EXIT
world_arg=()
if [[ -n "${M11_HEXAPOD_WORLD:-}" ]]; then
  world_arg=("world:=${M11_HEXAPOD_WORLD}")
fi
setsid xvfb-run -a -s '-screen 0 1280x720x24'   ros2 launch Hexapod_Robot_description gazebo.launch.py headless:=true "${world_arg[@]}"   >"$results/simulator.log" 2>&1 &
sim_pid=$!
setsid ros2 launch hexapod_gait gait.launch.py >"$results/gait.log" 2>&1 &
gait_pid=$!
rc=0
python3 "$smoke_dir/headless_smoke.py" --output "$results" --route "${M11_HEXAPOD_ROUTE:-nominal}" || rc=$?
timeout 12 ros2 topic list -t --no-daemon --spin-time 2 >"$results/topic-inventory.txt" 2>&1 || true
if [[ -f "$results/report.json" ]]; then cat "$results/report.json"; fi
exit "$rc"
