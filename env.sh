#!/usr/bin/env bash

unset PYTHONHOME
unset PYTHONPATH

export PATH="/usr/bin:/bin:/usr/local/bin:$PATH"

source /opt/ros/humble/setup.bash

export ROS_DOMAIN_ID=53
export ROS_LOCALHOST_ONLY=1

cd "$(dirname "${BASH_SOURCE[0]}")"
