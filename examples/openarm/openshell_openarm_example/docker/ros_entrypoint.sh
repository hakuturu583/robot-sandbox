#!/bin/bash
# Activate ROS 2 (apt or RoboStack base) and the workspace, then run the command.
set -e
# shellcheck disable=SC1090
source "${RSB_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
# shellcheck disable=SC1091
source "${RSB_WS:-/opt/rsb/ws}/install/setup.bash"
exec "$@"
