#!/usr/bin/env bash
set -eo pipefail

source "$(dirname "$0")/env.sh"

map="${1:-$PWD/maps/large_hall.yaml}"

exec ros2 launch nav2_bringup bringup_launch.py \
use_sim_time:=True \
slam:=False \
map:="$map" \
params_file:="$PWD/nav2.yaml" \
autostart:=True \
use_composition:=False
