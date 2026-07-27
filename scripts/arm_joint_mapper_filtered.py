#!/usr/bin/env python3
"""
过滤版 joint_states → 电机指令映射节点（仅J1、J5）

用途：隔离测试，只转发 joint1、joint5 的指令给电机，其余关节（joint2/3/4）
      完全不转发任何新指令——它们会继续停留在 motor_init.py 设置的zero位置，
      靠自己的 POSITION_PID 保持住（这些关节已经调过参数，能稳定持位），
      不会因为手柄/MoveIt的联动指令被卷入这次的隔离测试。

其余逻辑（限位裁剪、方向/减速比换算）跟 arm_joint_mapper.py 完全一致，
等这两个轴验证没问题后，再切回完整版 arm_joint_mapper.py 覆盖全部关节。
"""

import math
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from candle_ros2.msg import MotionCmd

CONFIG_PATH = '/home/peiyu/kitchen_arm_ws/scripts/motor_config.yaml'

# ⚠️ 只有这个白名单里的关节会被转发，其余的即使出现在 /joint_states 里也会被忽略
# 当前阶段：全部五轴已验证，J4今天单独确认过PID/固件限位状态正常，正式加入
JOINTS_TO_FORWARD = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']

READY_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

# 必须与 joy_arm_control.py 里的定义保持一致，改了记得同步
JOINT_LIMITS = {
    'joint1': (-math.pi,   math.pi),
    'joint2': (0.0,        2.618),
    'joint3': (0.0,        2.182),
    'joint4': (-1.833,     1.222),
    'joint5': (-2 * math.pi, 2 * math.pi),
}


class FilteredArmJointMapper(Node):
    def __init__(self):
        super().__init__('arm_joint_mapper_filtered')
        with open(CONFIG_PATH) as f:
            self.config = yaml.safe_load(f)['motors']

        skipped = set(self.config.keys()) - set(JOINTS_TO_FORWARD)
        self.get_logger().warn(
            f'隔离测试模式：只转发 {JOINTS_TO_FORWARD}，'
            f'以下关节不会收到任何新指令（保持motor_init.py设置的zero位置）: {skipped}')

        self.cmd_pub = self.create_publisher(MotionCmd, '/md/motion_command', 10)
        self._ready = False
        self.create_subscription(Bool, '/arm/motors_ready', self._ready_cb, READY_QOS)
        self.create_subscription(JointState, '/joint_states', self._joint_state_cb, 10)

        self.get_logger().info('等待 /arm/motors_ready ...')

    def _ready_cb(self, msg: Bool):
        if msg.data and not self._ready:
            self._ready = True
            self.get_logger().info('电机就绪，开始映射（仅J1/J5）joint_states → 电机指令')

    def _joint_state_cb(self, msg: JointState):
        if not self._ready:
            return

        device_ids = []
        target_positions = []
        target_velocities = []
        target_torques = []

        for joint_name, m in self.config.items():
            if joint_name not in JOINTS_TO_FORWARD:
                continue  # 白名单之外的关节，直接跳过，不生成任何指令
            if joint_name not in msg.name:
                continue
            idx = msg.name.index(joint_name)
            joint_pos = msg.position[idx]
            joint_vel = msg.velocity[idx] if len(msg.velocity) > idx else 0.0

            lo, hi = JOINT_LIMITS[joint_name]
            if joint_pos < lo or joint_pos > hi:
                self.get_logger().warn(
                    f'{joint_name} 目标 {joint_pos:.3f} 超出限位[{lo:.3f}, {hi:.3f}]，已裁剪')
                joint_pos = max(lo, min(hi, joint_pos))

            sign = m.get('direction', 1)
            gear_ratio = m.get('gear_ratio', 1.0)

            # ⚠️ 今天实测确认：电机侧转动幅度 < 输出侧转动幅度
            # （大齿轮在电机侧、小齿轮在输出侧），所以是除法，不是乘法！
            motor_pos = sign * joint_pos / gear_ratio
            motor_vel = sign * joint_vel / gear_ratio

            device_ids.append(m['id'])
            target_positions.append(float(motor_pos))
            target_velocities.append(float(motor_vel))
            target_torques.append(0.0)

        if not device_ids:
            return

        cmd = MotionCmd()
        cmd.device_ids      = device_ids
        cmd.target_position = target_positions
        cmd.target_velocity = target_velocities
        cmd.target_torque   = target_torques
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = FilteredArmJointMapper()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()