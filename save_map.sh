#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
mkdir -p maps
ros2 run nav2_map_server map_saver_cli -f "$PWD/maps/scanned_hall" --ros-args -p use_sim_time:=true
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$PWD/maps/scanned_hall'}"
