#!/bin/bash
SESSION="kitchen_arm"
WS=~/kitchen_arm_ws
MOTOR_WS=~/motor_test_ws
PYTHON=/usr/bin/python3

tmux kill-session -t $SESSION 2>/dev/null
tmux new-session -d -s $SESSION -x 220 -y 50

# 窗格0 左上：MoveIt
tmux send-keys -t $SESSION "source /opt/ros/humble/setup.bash && source $WS/install/setup.bash && echo '[1/6] 启动 MoveIt...' && ros2 launch kitchen_arm_moveit_config demo.launch.py" Enter

# 窗格1 右上：CANdle
tmux split-window -h -t $SESSION
tmux send-keys -t $SESSION "source /opt/ros/humble/setup.bash && source $MOTOR_WS/install/setup.bash && echo '[2/6] 启动 CANdle...' && ros2 run candle_ros2 candle_container" Enter

# 窗格2 左中：Joy node
tmux select-pane -t 0
tmux split-window -v -t $SESSION
tmux send-keys -t $SESSION "source /opt/ros/humble/setup.bash && sleep 9 && echo '[3/6] 启动手柄节点...' && ros2 run joy joy_node --ros-args -p device_id:=0" Enter

# 窗格3 右中：Joint4 mapper
tmux select-pane -t 1
tmux split-window -v -t $SESSION
tmux send-keys -t $SESSION "source /opt/ros/humble/setup.bash && source $WS/install/setup.bash && source $MOTOR_WS/install/setup.bash && sleep 12 && echo '[4/6] 启动 Joint4 映射...' && $PYTHON $WS/scripts/joint4_motor_mapper.py" Enter

# 窗格4 左下：Joy arm control
tmux select-pane -t 2
tmux split-window -v -t $SESSION
tmux send-keys -t $SESSION "source /opt/ros/humble/setup.bash && source $WS/install/setup.bash && sleep 10 && echo '[5/6] 启动手柄控制...' && $PYTHON $WS/scripts/joy_arm_control.py" Enter

# 窗格5 右下：Kitchen Scene
tmux select-pane -t 3
tmux split-window -v -t $SESSION
tmux send-keys -t $SESSION "source /opt/ros/humble/setup.bash && source $WS/install/setup.bash && sleep 8 && echo '[6/6] 加载厨房场景...' && $PYTHON $WS/scripts/kitchen_scene.py" Enter

echo "========================================="
echo "   Kitchen Arm 启动中（tmux session）"
echo "   窗格布局："
echo "   [MoveIt      ] [CANdle      ]"
echo "   [Joy node    ] [Joint4 map  ]"
echo "   [Joy arm ctrl] [Kitchen scene]"
echo "   Ctrl+B 方向键 切换窗格"
echo "   Ctrl+B D      退出但保持运行"
echo "========================================="
tmux attach-session -t $SESSION