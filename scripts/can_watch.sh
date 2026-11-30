#!/bin/bash
# Watch CAN health through md_node; drives stay disabled. Example:
#   ./scripts/can_watch.sh            # IDs 11-15
#   ./scripts/can_watch.sh 11 12      # selected IDs
set -e
source /opt/ros/humble/setup.bash
source "${REMIBOT_MOTOR_WS:-$HOME/motor_test_ws}/install/setup.bash"
exec python3 "$(dirname "$0")/can_watch.py" "$@"
