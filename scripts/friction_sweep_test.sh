#!/bin/bash
# One-command friction identification: zero at home, go to the base pose in
# scripts/friction_sweep.yaml, sweep each joint up and down at several speeds,
# fit Coulomb + viscous friction and estimate the reversal travel (backlash).
#   bash scripts/friction_sweep_test.sh                  # all joints
#   bash scripts/friction_sweep_test.sh --joints joint1  # one joint
#   bash scripts/friction_sweep_test.sh --dry-run        # plan and duration only
# Output: ~/joint_tests/<time>_friction_sweep.{csv,txt} and the md_node log.
set -e
source /opt/ros/humble/setup.bash
source "${REMIBOT_MOTOR_WS:-$HOME/motor_test_ws}/install/setup.bash"
exec python3 "$(dirname "$0")/friction_sweep_test.py" "$@"
