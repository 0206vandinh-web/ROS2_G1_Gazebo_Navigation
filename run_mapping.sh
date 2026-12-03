#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
exec ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true slam_params_file:="$PWD/slam.yaml"
