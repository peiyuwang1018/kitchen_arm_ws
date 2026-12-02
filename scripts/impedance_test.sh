#!/bin/bash
# First impedance test: stage A checks the gravity feedforward with a stiff spring,
# stage B floats the arm for drag teaching (K = 0, gravity + friction feedforward).
#   bash scripts/impedance_test.sh --dry-run     # gains and model torques only
#   bash scripts/impedance_test.sh --hold-only   # stage A only
#   bash scripts/impedance_test.sh               # stage A, then B after a prompt
# Output: ~/joint_tests/<time>_impedance.{csv,txt} and the md_node log.
set -e
source /opt/ros/humble/setup.bash
source "${REMIBOT_MOTOR_WS:-$HOME/motor_test_ws}/install/setup.bash"
exec python3 "$(dirname "$0")/impedance_test.py" "$@"
