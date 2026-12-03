#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
exec rviz2 -d "$PWD/hall.rviz" --ros-args -p use_sim_time:=true
