#!/bin/bash
# Runs a command on the VM with ROS 2 Lyrical and the bungy workspaces sourced.
# Used by the systemd units in systemd/ (ExecStart=/bin/bash .../tools/vm_run.sh ros2 launch ...).
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/lyrical/setup.bash
source "$REPO/core_ws/install/setup.bash"
source "$REPO/robot_ws/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"  # must match the robot
exec "$@"
