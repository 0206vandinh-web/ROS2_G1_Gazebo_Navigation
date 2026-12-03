#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y git python3-numpy python3-scipy python3-yaml ros-humble-gazebo-ros-pkgs ros-humble-gazebo-plugins ros-humble-robot-state-publisher ros-humble-slam-toolbox ros-humble-nav2-bringup ros-humble-navigation2 ros-humble-rviz2 ros-humble-teleop-twist-keyboard
if [[ ! -f vendor/unitree_ros/robots/g1_description/g1_29dof.urdf ]]; then
  mkdir -p vendor
  git clone --depth 1 --filter=blob:none --sparse https://github.com/unitreerobotics/unitree_ros.git vendor/unitree_ros
  git -C vendor/unitree_ros sparse-checkout set robots/g1_description
fi
/usr/bin/python3 tools/prepare.py vendor/unitree_ros/robots/g1_description/g1_29dof.urdf
