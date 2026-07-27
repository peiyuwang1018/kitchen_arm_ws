#!/bin/bash
# 一键Terminator多窗格启动
#
# 打开一个Terminator窗口，自动分成2x2四格：
#   左上：运行 start_j1j5_test.sh（主启动流程，交互式）
#   右上：实时看 md_node 的日志
#   左下：实时看 arm_joint_mapper_filtered 的日志
#   右下：实时监听最终发给电机的原始指令 /md/motion_command（调试J2/J3很有用）
#
# 用法：
#   ./start_terminator_layout.sh

SCRIPTS_DIR=~/kitchen_arm_ws/scripts
WS_SETUP=~/motor_test_ws/install/setup.bash

LAYOUT_CONFIG=$(mktemp /tmp/terminator_layout_XXXX.conf)

cat > "$LAYOUT_CONFIG" << EOF
[global_config]
[keybindings]
[profiles]
  [[default]]
[layouts]
  [[kitchen_arm]]
    [[[window0]]]
      type = Window
      parent = ""
      order = 0
      position = 50:50
      maximised = True
      fullscreen = False
      size = 1400, 900
      title = kitchen_arm
    [[[child0]]]
      type = HPaned
      parent = window0
      order = 0
      position = 700
    [[[child1]]]
      type = VPaned
      parent = child0
      order = 0
      position = 450
    [[[child2]]]
      type = VPaned
      parent = child0
      order = 1
      position = 450
    [[[terminal0]]]
      type = Terminal
      parent = child1
      order = 0
      profile = default
      command = bash -c "cd $SCRIPTS_DIR && source /opt/ros/humble/setup.bash && source $WS_SETUP && ./start_j1j5_test.sh; exec bash"
    [[[terminal1]]]
      type = Terminal
      parent = child1
      order = 1
      profile = default
      command = bash -c "sleep 5; tail -f /tmp/mapper_filtered.log; exec bash"
    [[[terminal2]]]
      type = Terminal
      parent = child2
      order = 0
      profile = default
      command = bash -c "sleep 5; tail -f /tmp/md_node.log; exec bash"
    [[[terminal3]]]
      type = Terminal
      parent = child2
      order = 1
      profile = default
      command = bash -c "sleep 8; source /opt/ros/humble/setup.bash && source $WS_SETUP && ros2 topic echo /md/motion_command; exec bash"
EOF

terminator -g "$LAYOUT_CONFIG" -l kitchen_arm

# 如果上面这行没能正确弹出四格窗口（不同Terminator版本对layout格式支持略有差异），
# 用这个更简单可靠的备用方案：直接开4个独立窗口，不追求分格美观，但一定能用。
# 取消下面的注释即可切换：
#
# terminator -e "bash -c 'cd $SCRIPTS_DIR && source /opt/ros/humble/setup.bash && source $WS_SETUP && ./start_j1j5_test.sh; exec bash'" &
# sleep 5
# terminator -e "bash -c 'tail -f /tmp/md_node.log; exec bash'" &
# terminator -e "bash -c 'tail -f /tmp/mapper_filtered.log; exec bash'" &
# terminator -e "bash -c 'source /opt/ros/humble/setup.bash && source $WS_SETUP && ros2 topic echo /md/motion_command; exec bash'" &
