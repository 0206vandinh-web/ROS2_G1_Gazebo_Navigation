#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source ./env.sh
exec rviz2 -d "$PWD/hall_walk.rviz" --ros-args -p use_sim_time:=true
