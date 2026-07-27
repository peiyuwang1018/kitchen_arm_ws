#!/bin/bash
# 一键启动 J1/J5 隔离映射测试
#
# 依次启动：md_node → motor_init.py → arm_joint_mapper_filtered.py
#          → trajectory_bridge.py → joy_node → joy_arm_control.py
#
# 用法：
#   ./start_j1j5_test.sh
#
# Ctrl+C 会自动清理全部启动的后台进程。

WS_SETUP=~/motor_test_ws/install/setup.bash   # ⚠️ 确认路径和你实际一致
KITCHEN_WS_SETUP=~/kitchen_arm_ws/install/setup.bash   # ⚠️ MoveIt配置所在的workspace
SCRIPTS_DIR=~/kitchen_arm_ws/scripts

# ⚠️ 改成你实际的MoveIt2配置包名和launch文件名
MOVEIT_PKG="kitchen_arm_moveit_config"
MOVEIT_LAUNCH="demo.launch.py"

PIDS=()

cleanup() {
    echo ""
    echo "正在清理所有后台进程..."
    for pid in "${PIDS[@]}"; do
        kill "$pid" 2>/dev/null
    done
    pkill -9 -f "candle_container" 2>/dev/null
    pkill -9 -f "arm_joint_mapper_filtered" 2>/dev/null
    pkill -9 -f "trajectory_bridge" 2>/dev/null
    pkill -9 -f "joy_node" 2>/dev/null
    pkill -9 -f "joy_arm_control" 2>/dev/null
    pkill -9 -f "move_group" 2>/dev/null
    pkill -9 -f "rviz2" 2>/dev/null
}
trap cleanup EXIT INT TERM

source /opt/ros/humble/setup.bash
source "$WS_SETUP"
cd "$SCRIPTS_DIR"

# 防止conda环境污染系统Python的rclpy，强制切到系统python3
if command -v conda &> /dev/null; then
    conda deactivate 2>/dev/null
    conda deactivate 2>/dev/null   # 多层嵌套环境，deactivate两次保险
fi
export PATH="/usr/bin:$PATH"
echo "当前python3路径: $(which python3)"

echo "=== 1. 启动 md_node ==="
ros2 launch candle_ros2 md_node_launch.py > /tmp/md_node.log 2>&1 &
PIDS+=($!)
sleep 4

echo ""
echo "!!! 请确认机械臂（J1~J5，尤其J4）已摆放到零位姿态 !!!"
read -p "确认后按回车继续（motor_init开始后请勿触碰，会静置检测5秒）..."

echo "=== 2. 运行电机初始化 ==="
python3 motor_init.py &
PIDS+=($!)

echo "等待 /arm/motors_ready ..."
if ! timeout 30 ros2 topic echo /arm/motors_ready --once > /tmp/motors_ready.log 2>&1; then
    echo "初始化超时或失败！请检查上面 motor_init.py 的输出定位问题。"
    exit 1
fi
echo "电机初始化完成！"

echo "=== 3. 启动过滤版映射节点（仅J1/J5）==="
python3 arm_joint_mapper_filtered.py > /tmp/mapper_filtered.log 2>&1 &
PIDS+=($!)
sleep 1

echo "=== 4. 启动轨迹桥接节点 ==="
python3 trajectory_bridge.py > /tmp/trajectory_bridge.log 2>&1 &
PIDS+=($!)
sleep 1

echo "=== 5. 启动 MoveIt2 (move_group + RViz) ==="
bash -c "source /opt/ros/humble/setup.bash && source '$KITCHEN_WS_SETUP' && ros2 launch '$MOVEIT_PKG' '$MOVEIT_LAUNCH'" > /tmp/moveit.log 2>&1 &
PIDS+=($!)
echo "等待 move_group 就绪..."
sleep 8

echo "=== 6. 加载厨房场景障碍物（炉灶/锅具等）==="
python3 kitchen_scene.py
sleep 1

echo "=== 7. 启动手柄驱动 ==="
ros2 run joy joy_node > /tmp/joy_node.log 2>&1 &
PIDS+=($!)
sleep 1

echo "=== 8. 启动手柄控制节点 ==="
echo "全部就绪！"
echo "  IDLE模式: ×=Home  △=安全高度  □=去锅上方"
echo "  ○ 切换到MANUAL模式，推左摇杆左右=J1，右摇杆左右=J5"
echo "  按 Ctrl+C 随时安全退出并清理全部进程"
python3 joy_arm_control.py