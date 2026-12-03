#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source ./env.sh
exec /usr/bin/python3 walk_patch/patrol.py --ros-args -p use_sim_time:=true
