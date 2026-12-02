#!/bin/bash
# One-command holding-torque test: zero at home, visit the poses in
# scripts/gravity_hold_poses.yaml, compare measured torque with the URDF model.
#   bash scripts/gravity_hold_test.sh             # run on the arm
#   bash scripts/gravity_hold_test.sh --dry-run   # route and model torques only
# Output: ~/joint_tests/<time>_gravity_hold.{csv,txt} and the md_node log.
set -e
source /opt/ros/humble/setup.bash
source "${REMIBOT_MOTOR_WS:-$HOME/motor_test_ws}/install/setup.bash"
exec python3 "$(dirname "$0")/gravity_hold_test.py" "$@"
