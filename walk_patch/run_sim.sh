#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source ./env.sh
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1
[[ -s g1_walk.sdf && -s walk_patch/build/libg1_walk_mirror.so ]] || { echo 'Run bash walk_patch/install.sh first'; exit 1; }
export GAZEBO_MODEL_DATABASE_URI=''
export G1_GUIDE_ROOT="$(cat walk_patch/guide_path)"
PYBIN="$(cat walk_patch/python_path)"
pids=()
cleanup(){ trap - EXIT INT TERM; for p in "${pids[@]}"; do kill -TERM "$p" 2>/dev/null || true; done; for p in "${pids[@]}"; do wait "$p" 2>/dev/null || true; done; }
trap cleanup EXIT
trap 'exit 130' INT TERM
# Keep MuJoCo isolated from ROS Python paths.
env -u PYTHONPATH -u PYTHONHOME "$PYBIN" walk_patch/engine.py & pids+=("$!")
ros2 launch "$PWD/sim_walk.launch.py" & pids+=("$!")
/usr/bin/python3 tools/visual_bridge.py --ros-args -p use_sim_time:=true & pids+=("$!")
/usr/bin/python3 walk_patch/bridge.py & pids+=("$!")
wait -n "${pids[@]}"
