#!/bin/bash
SESSION="kitchen_arm"
WS=~/kitchen_arm_ws
MOTOR_WS=~/motor_test_ws
PYTHON=/usr/bin/python3

tmux kill-session -t $SESSION 2>/dev/null
tmux new-session -d -s $SESSION -x 220 -y 50

# 窗格0 左上：MoveIt
tmux send-keys -t $SESSION "source /opt/ros/humble/setup.bash && source $WS/install/setup.bash && echo '[1/8] 启动 MoveIt...' && ros2 launch kitchen_arm_moveit_config demo.launch.py" Enter

# 窗格1 右上：CANdle
tmux split-window -h -t $SESSION
tmux send-keys -t $SESSION "source /opt/ros/humble/setup.bash && source $MOTOR_WS/install/setup.bash && echo '[2/8] 启动 CANdle...' && ros2 run candle_ros2 candle_container" Enter

# 窗格2 左中：Joy node
tmux select-pane -t 0
tmux split-window -v -t $SESSION
tmux send-keys -t $SESSION "source /opt/ros/humble/setup.bash && sleep 9 && echo '[3/8] 启动手柄节点...' && ros2 run joy joy_node --ros-args -p device_id:=0" Enter

# 窗格3 右中：Arm mapper (filtered)
tmux select-pane -t 1
tmux split-window -v -t $SESSION
tmux send-keys -t $SESSION "source /opt/ros/humble/setup.bash && source $WS/install/setup.bash && source $MOTOR_WS/install/setup.bash && sleep 12 && echo '[4/8] 启动 Arm mapper (filtered)...' && $PYTHON $WS/scripts/arm_joint_mapper_filtered.py" Enter

# 窗格4 左下：Joy arm control
tmux select-pane -t 2
tmux split-window -v -t $SESSION
tmux send-keys -t $SESSION "source /opt/ros/humble/setup.bash && source $WS/install/setup.bash && sleep 10 && echo '[5/8] 启动手柄控制...' && $PYTHON $WS/scripts/joy_arm_control.py" Enter

# 窗格5 右下：Kitchen Scene
tmux select-pane -t 3
tmux split-window -v -t $SESSION
tmux send-keys -t $SESSION "source /opt/ros/humble/setup.bash && source $WS/install/setup.bash && sleep 8 && echo '[6/8] 加载厨房场景...' && $PYTHON $WS/scripts/kitchen_scene.py" Enter

# 窗格6 右下：GUI
tmux split-window -v -t $SESSION
tmux send-keys -t $SESSION "source /opt/ros/humble/setup.bash && source $WS/install/setup.bash && sleep 10 && echo '[7/8] 启动操作台 GUI...' && ros2 run remibot_console kitchen_arm_gui --backend ros2" Enter

# 窗格7 右下：Data recorder
tmux split-window -v -t $SESSION
tmux send-keys -t $SESSION "source /opt/ros/humble/setup.bash && source $WS/install/setup.bash && sleep 2 && echo '[8/8] 启动数据记录器...' && ros2 run remibot_console data_recorder --ros-args -p output_dir:=$WS/data/recordings" Enter

echo "========================================="
echo "   Kitchen Arm 启动中（tmux session）"
echo "   窗格布局："
echo "   [MoveIt      ] [CANdle       ]"
echo "   [Joy node    ] [Arm map (flt)]"
echo "   [Joy arm ctrl] [Kitchen scene]"
echo "   [            ] [GUI          ]"
echo "   [            ] [Data recorder]"
echo "   Ctrl+B 方向键 切换窗格"
echo "   Ctrl+B D      退出但保持运行"
echo "========================================="
tmux attach-session -t $SESSION
