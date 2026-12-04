#!/bin/bash
# Stop the kitchen_arm tmux session and every ROS process it may have left
# behind. Background children such as rsp.launch.py and robot_state_publisher
# survive a plain tmux kill and keep the CANdle or topics busy.
#   bash scripts/stop_kitchen_arm.sh
SESSION="kitchen_arm"
tmux kill-session -t "${SESSION}" 2>/dev/null || true

PATTERNS=(
    "launch kitchen_arm_moveit_config"
    "robot_state_publisher/robot_state_publisher"
    "tf2_ros/static_transform_publisher"
    "moveit_ros_move_group/move_group"
    "rviz2/rviz2"
    "candle_container"
    "scripts/motor_init.py"
    "scripts/arm_feedback_bridge.py"
    "scripts/trajectory_bridge.py"
    "scripts/arm_joint_mapper"
    "scripts/teach_controller.py"
    "scripts/mock_drives.py"
    "scripts/joy_arm_control.py"
    "scripts/kitchen_scene.py"
    "joy/joy_node"
    "remibot_console/system_state_manager"
    "remibot_console/data_recorder"
    "remibot_console/kitchen_arm_gui"
    "remibot_console/visualization_renderer"
    "remibot_console/rviz_capture_renderer"
)
for pattern in "${PATTERNS[@]}"; do
    pkill -INT -f "${pattern}" 2>/dev/null || true
done
sleep 2
left=0
for pattern in "${PATTERNS[@]}"; do
    if pgrep -f "${pattern}" >/dev/null 2>&1; then
        pkill -9 -f "${pattern}" 2>/dev/null || true
        left=1
    fi
done
[[ "${left}" == "1" ]] && sleep 1
still=""
for pattern in "${PATTERNS[@]}"; do
    still+="$(pgrep -fa "${pattern}" 2>/dev/null || true)"
done
if [[ -n "${still}" ]]; then
    echo "Still running:"
    echo "${still}"
    exit 1
fi
echo "kitchen_arm stopped; no leftover ROS processes."
