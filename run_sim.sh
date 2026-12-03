#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
[[ -f g1_nav.sdf ]] || { echo '请先执行 bash setup.sh'; exit 1; }
export GAZEBO_MODEL_DATABASE_URI=''
ros2 launch "$PWD/sim.launch.py" &
pid=$!
trap 'kill -INT "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true' EXIT
/usr/bin/python3 tools/visual_bridge.py --ros-args -p use_sim_time:=true
