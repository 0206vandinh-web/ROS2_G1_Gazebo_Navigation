#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
ROOT="${G1_GUIDE_ROOT:-$HOME/A3/G1_Guide}"
export G1_GUIDE_ROOT="$ROOT"
for f in guide_keys.py policy_net.py policy/g1.yaml policy/weights.npz arm_walk/g1_23dof_rev_1_0.xml; do
  [[ -f "$ROOT/$f" ]] || { echo "Missing original file: $ROOT/$f"; exit 1; }
done
for f in g1_nav.sdf g1_nav.urdf nav2.yaml hall.rviz sim.launch.py large_hall.world; do
  [[ -s "$f" ]] || { echo "Missing Gazebo file: $f"; exit 1; }
done
# Reuse the original MuJoCo environment, without installing a second copy.
PYBIN="${G1_MUJOCO_PYTHON:-}"
if [[ -z "$PYBIN" ]]; then
  while IFS= read -r candidate; do
    if env -u PYTHONPATH -u PYTHONHOME "$candidate" -c 'import mujoco,numpy,yaml' >/dev/null 2>&1; then PYBIN="$candidate"; break; fi
  done < <(printf '%s\n' "$ROOT/.venv/bin/python" "$ROOT/venv/bin/python"; find "$ROOT" -maxdepth 4 \( -type f -o -type l \) -path '*/bin/python*' 2>/dev/null; command -v python3)
fi
[[ -n "$PYBIN" ]] || { echo 'Set G1_MUJOCO_PYTHON to the Python used by G1_Guide/run_keys.sh'; exit 1; }
env -u PYTHONPATH -u PYTHONHOME "$PYBIN" -c 'import mujoco,numpy,yaml; print("MuJoCo:",mujoco.__version__)'
printf '%s\n' "$PYBIN" > walk_patch/python_path
printf '%s\n' "$ROOT" > walk_patch/guide_path
env -u PYTHONPATH -u PYTHONHOME "$PYBIN" walk_patch/engine.py --export
unset PYTHONHOME PYTHONPATH
source /opt/ros/humble/setup.bash
/usr/bin/python3 -c 'import rclpy,numpy,scipy,yaml; print("PASS ROS Python")'
sudo apt install -y ros-humble-gazebo-dev ros-humble-gazebo-ros ros-humble-ament-cmake cmake build-essential
cmake -S walk_patch -B walk_patch/build -DCMAKE_BUILD_TYPE=Release
cmake --build walk_patch/build -j2
/usr/bin/python3 walk_patch/generate.py
/usr/bin/python3 -m py_compile walk_patch/bridge.py walk_patch/engine.py sim_walk.launch.py
[[ -s walk_patch/build/libg1_walk_mirror.so ]]
echo 'PASS: walking patch installed; original sim files unchanged.'
