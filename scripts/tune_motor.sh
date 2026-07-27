#!/bin/bash
# 一键调参+测试脚本
#
# 用法：
#   ./tune_motor.sh <电机ID> <寄存器设置|-> <模式> <目标值> [测试时长秒，默认4] [最小值] [最大值]
#
# 最后两个可选参数是安全范围（motor-side rad）：如果传了，脚本会在发送前检查
# 目标值是否落在 [最小值, 最大值] 区间内，不在区间内直接拒绝执行，不会发送任何指令。
# 强烈建议给零位单侧有硬限位的关节（比如J2、J3）加上这个保护，例如已知安全区间
# 是 [0, 1.0]，测试时永远带上这两个参数，防止手滑打错符号。
#
# 示例（J2零位单侧有限位，只允许在 0~1.0 之间测试）：
#   ./tune_motor.sh 12 "motorVelPidKp=15.0" VELOCITY_PID 0.1 5 0 1.0
#
# 示例：
#   只改一个寄存器再测试位置：
#   ./tune_motor.sh 12 "motorVelPidKp=15.0" POSITION_PID 0.3
#
#   改两个寄存器再测试速度：
#   ./tune_motor.sh 12 "motorVelPidKp=15.0,motorVelPidKi=0" VELOCITY_PID 0.1
#
#   不改寄存器，只是想再测一次当前参数下走到某个位置：
#   ./tune_motor.sh 12 - POSITION_PID 0.5 6
#
# 脚本会自动：清理残留进程 → (可选)写寄存器 → 启动md_node → 注册/使能/设模式
#           → 持续发送目标 → 打印最终状态 → 关闭md_node，保持每次都是干净状态

set -e

ID=$1
REGS=$2
MODE=$3
TARGET=$4
DURATION=${5:-4}
SAFE_MIN=$6
SAFE_MAX=$7

if [ -z "$ID" ] || [ -z "$REGS" ] || [ -z "$MODE" ] || [ -z "$TARGET" ]; then
    echo "用法: ./tune_motor.sh <电机ID> <寄存器设置|-> <POSITION_PID|VELOCITY_PID> <目标值> [时长秒] [最小值] [最大值]"
    exit 1
fi

# 安全范围检查：只要传了最小/最大值，就强制校验，越界直接拒绝，不发任何指令
if [ -n "$SAFE_MIN" ] && [ -n "$SAFE_MAX" ]; then
    IN_RANGE=$(python3 -c "print(1 if $SAFE_MIN <= $TARGET <= $SAFE_MAX else 0)")
    if [ "$IN_RANGE" != "1" ]; then
        echo "❌ 目标值 $TARGET 超出安全范围 [$SAFE_MIN, $SAFE_MAX]，已拒绝执行，不会发送任何指令。"
        exit 1
    fi
    echo "✅ 目标值 $TARGET 在安全范围 [$SAFE_MIN, $SAFE_MAX] 内，继续执行。"
fi

WS_SETUP=~/motor_test_ws/install/setup.bash   # ⚠️ 改成你实际workspace路径

source /opt/ros/humble/setup.bash
source "$WS_SETUP"

echo "=== 清理残留进程 ==="
pkill -9 -f "md_node_launch" 2>/dev/null || true
pkill -9 -f "candle_container" 2>/dev/null || true
sleep 1

if [ "$REGS" != "-" ]; then
    echo "=== 清错误状态 + 写入寄存器: $REGS ==="
    candletool md -i "$ID" clear
    IFS=',' read -ra PAIRS <<< "$REGS"
    for pair in "${PAIRS[@]}"; do
        reg="${pair%%=*}"
        val="${pair##*=}"
        echo "  写入 $reg = $val"
        candletool md -i "$ID" register write "$reg" "$val"
    done
else
    echo "=== 跳过寄存器写入，仅测试当前参数 ==="
    candletool md -i "$ID" clear
fi

echo "=== 启动 md_node ==="
ros2 launch candle_ros2 md_node_launch.py > /tmp/md_node_tune.log 2>&1 &
MD_PID=$!
sleep 4

echo "=== 注册设备 ==="
ros2 service call /md/add_mds candle_ros2/srv/AddDevices "{device_ids: [$ID]}"

echo "=== 使能 ==="
ros2 service call /md/enable candle_ros2/srv/Generic "{device_ids: [$ID]}"

echo "=== 设置模式: $MODE ==="
ros2 service call /md/set_mode candle_ros2/srv/SetMode "{device_ids: [$ID], mode: ['$MODE']}"

echo "=== 发送目标 $TARGET，最长持续 ${DURATION}s（有安全范围时会实时监控，越界立即停止）==="
# 用timeout给发布进程本身加硬性兜底上限（多给2秒缓冲，避免监控进程启动延迟导致实际运行时间超出预期）
HARD_LIMIT=$((DURATION + 2))
if [ "$MODE" == "VELOCITY_PID" ]; then
    timeout "$HARD_LIMIT" ros2 topic pub -r 20 /md/motion_command candle_ros2/msg/MotionCmd \
      "{device_ids: [$ID], target_position: [0.0], target_velocity: [$TARGET], target_torque: [0.0]}" > /dev/null 2>&1 &
else
    timeout "$HARD_LIMIT" ros2 topic pub -r 20 /md/motion_command candle_ros2/msg/MotionCmd \
      "{device_ids: [$ID], target_position: [$TARGET], target_velocity: [0.0], target_torque: [0.0]}" > /dev/null 2>&1 &
fi
PUB_PID=$!

if [ -n "$SAFE_MIN" ] && [ -n "$SAFE_MAX" ]; then
    # 实时监控：测试期间持续读取实际位置，一旦越界立刻发送停止指令并结束，不等duration
    python3 - <<PYEOF
import rclpy, time
from rclpy.node import Node
from sensor_msgs.msg import JointState
from candle_ros2.msg import MotionCmd

ID = $ID
SAFE_MIN = $SAFE_MIN
SAFE_MAX = $SAFE_MAX
DURATION = $DURATION

rclpy.init()
node = Node('safety_monitor')
pub = node.create_publisher(MotionCmd, '/md/motion_command', 10)
state = {'tripped': False, 'pos': None}

def cb(msg):
    target_name = f'Joint {ID}'
    for name, pos in zip(msg.name, msg.position):
        if name == target_name:
            state['pos'] = pos
            if pos < SAFE_MIN or pos > SAFE_MAX:
                state['tripped'] = True
            break

node.create_subscription(JointState, '/md/joint_states', cb, 10)

t0 = time.time()
while time.time() - t0 < DURATION and not state['tripped']:
    rclpy.spin_once(node, timeout_sec=0.05)

if state['tripped']:
    print(f"❌ 安全越界！位置到达 {state['pos']:.4f}，超出 [{SAFE_MIN}, {SAFE_MAX}]，立即刹停")
    stop = MotionCmd()
    stop.device_ids = [ID]
    stop.target_position = [state['pos'] if state['pos'] is not None else 0.0]
    stop.target_velocity = [0.0]
    stop.target_torque = [0.0]
    for _ in range(15):
        pub.publish(stop)
        time.sleep(0.03)
else:
    print(f"✅ 测试期间位置始终在安全范围内（最后读数 {state['pos']}）")

rclpy.shutdown()
PYEOF
else
    sleep "$DURATION"
fi

kill $PUB_PID 2>/dev/null || true
wait $PUB_PID 2>/dev/null || true
# 上面kill有时杀不干净底层真正的发布进程（比如ros2内部又fork了一层），
# 这里再用pkill按特征兜底强杀一次，确保指令流真正停止，不会带病继续跑
pkill -9 -f "ros2 topic pub.*MotionCmd.*device_ids: \[$ID\]" 2>/dev/null || true
sleep 0.3

echo "=== 最终状态 ==="
ros2 topic echo /md/joint_states --once

echo "=== 关闭 md_node，恢复干净状态 ==="
kill -9 $MD_PID 2>/dev/null || true
pkill -9 -f "candle_container" 2>/dev/null || true

echo ""
echo "本轮测试完成。满意这组参数的话，记得单独执行:"
echo "  candletool md -i $ID save"