#!/bin/bash
# One-command single-joint test. Example:
#   ./scripts/joint_step_test.sh joint2 0.4 --min 0 --max 0.6
# Options: --hold SEC (3), --speed RAD_S (0.3), --abort-effort NM (10), --compare-id ID
# Output: ~/joint_tests/<time>_<joint>_<goal>.{csv,txt} and the md_node log.
set -e
source /opt/ros/humble/setup.bash
source "${REMIBOT_MOTOR_WS:-$HOME/motor_test_ws}/install/setup.bash"
exec python3 "$(dirname "$0")/joint_step_test.py" "$@"
