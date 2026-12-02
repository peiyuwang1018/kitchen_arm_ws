#!/bin/bash
# Play the friction sweep in MoveIt with fake hardware and check every state.
# Start first, with the arm NOT driven:  ros2 launch kitchen_arm_moveit_config demo.launch.py
#   bash scripts/sweep_preview.sh --joints joint3,joint4
#   bash scripts/sweep_preview.sh --check-only
set -e
source /opt/ros/humble/setup.bash
source "${KITCHEN_WS_SETUP:-$HOME/kitchen_arm_ws/install/setup.bash}"
exec /usr/bin/python3 "$(dirname "$0")/sweep_preview.py" "$@"
