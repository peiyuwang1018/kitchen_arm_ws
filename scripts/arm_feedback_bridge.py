#!/usr/bin/env python3
"""Publish complete, fresh arm feedback from CANdle as ROS joint states.

This is the hardware feedback path.  Command targets use
``/arm/joint_targets`` and must never be reflected back as measured state.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import re
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
import yaml


CONFIG_PATH = str(Path(__file__).with_name("motor_config.yaml"))
FEEDBACK_TOPIC = "/md/joint_states"
JOINT_STATE_TOPIC = "/joint_states"
PUBLISH_RATE_HZ = 20.0
STALE_TIMEOUT_SEC = 0.5
WARNING_REPEAT_SEC = 2.0
EXPECTED_JOINTS = tuple(f"joint{index}" for index in range(1, 6))


@dataclass(frozen=True)
class JointFeedback:
    position: float
    velocity: float
    received_at: float


def feedback_motor_id(name: str) -> int | None:
    """Parse CANdle's ``Joint <id>`` feedback name."""

    match = re.fullmatch(r"Joint\s+(\d+)", str(name).strip(), re.IGNORECASE)
    return int(match.group(1)) if match else None


def load_motor_mapping(config_path: str) -> dict[int, dict]:
    with open(config_path, encoding="utf-8") as config_file:
        motors = yaml.safe_load(config_file)["motors"]

    mapping = {}
    for joint_name, motor in motors.items():
        if joint_name not in EXPECTED_JOINTS:
            continue
        mapping[int(motor["id"])] = {
            "joint_name": joint_name,
            "direction": float(motor.get("direction", 1.0)),
            "gear_ratio": float(motor.get("gear_ratio", 1.0)),
        }

    mapped_joints = {item["joint_name"] for item in mapping.values()}
    missing = sorted(set(EXPECTED_JOINTS) - mapped_joints)
    if missing:
        raise ValueError(f"motor_config 缺少机械臂反馈映射: {missing}")
    return mapping


class FeedbackCache:
    """ROS-independent cache and conversion logic for deterministic tests."""

    def __init__(self, motor_mapping: dict[int, dict]):
        self.motor_mapping = motor_mapping
        self.samples: dict[str, JointFeedback] = {}

    def ingest(self, names, positions, velocities, received_at: float) -> None:
        # candle_ros2 may repeat a device name in one frame; consistently use
        # the first occurrence, matching the existing passive-check tooling.
        seen_motor_ids = set()
        for index, (name, motor_position) in enumerate(zip(names, positions)):
            motor_id = feedback_motor_id(name)
            if (
                motor_id is None
                or motor_id not in self.motor_mapping
                or motor_id in seen_motor_ids
            ):
                continue
            seen_motor_ids.add(motor_id)
            motor = self.motor_mapping[motor_id]
            scale = motor["direction"] * motor["gear_ratio"]
            motor_velocity = velocities[index] if index < len(velocities) else 0.0
            self.samples[motor["joint_name"]] = JointFeedback(
                position=float(motor_position) * scale,
                velocity=float(motor_velocity) * scale,
                received_at=received_at,
            )

    def complete_state(self, now: float):
        missing = [name for name in EXPECTED_JOINTS if name not in self.samples]
        stale = [
            name
            for name in EXPECTED_JOINTS
            if name in self.samples
            and now - self.samples[name].received_at > STALE_TIMEOUT_SEC
        ]
        if missing or stale:
            reasons = []
            if missing:
                reasons.append(f"缺失={missing}")
            if stale:
                reasons.append(f"超时>{STALE_TIMEOUT_SEC:.1f}s={stale}")
            return None, "，".join(reasons)

        return (
            (
                list(EXPECTED_JOINTS),
                [self.samples[name].position for name in EXPECTED_JOINTS],
                [self.samples[name].velocity for name in EXPECTED_JOINTS],
            ),
            "",
        )


class ArmFeedbackBridge(Node):
    def __init__(self):
        super().__init__("arm_feedback_bridge")
        self.declare_parameter("config_path", CONFIG_PATH)
        config_path = str(self.get_parameter("config_path").value)
        self._cache = FeedbackCache(load_motor_mapping(config_path))
        self._lock = threading.Lock()
        self._last_warning = ""
        self._last_warning_at = float("-inf")
        self._feedback_was_valid = False

        self._publisher = self.create_publisher(JointState, JOINT_STATE_TOPIC, 10)
        self.create_subscription(
            JointState, FEEDBACK_TOPIC, self._feedback_callback, 10
        )
        self.create_timer(1.0 / PUBLISH_RATE_HZ, self._publish_if_complete)
        self.get_logger().info(
            f"机械臂反馈桥就绪: {FEEDBACK_TOPIC} -> {JOINT_STATE_TOPIC} "
            f"({PUBLISH_RATE_HZ:.0f} Hz, stale={STALE_TIMEOUT_SEC:.1f}s)"
        )

    def _feedback_callback(self, msg: JointState) -> None:
        with self._lock:
            self._cache.ingest(
                msg.name, msg.position, msg.velocity, time.monotonic()
            )

    def _publish_if_complete(self) -> None:
        now = time.monotonic()
        with self._lock:
            state, reason = self._cache.complete_state(now)

        if state is None:
            if (
                reason != self._last_warning
                or now - self._last_warning_at >= WARNING_REPEAT_SEC
            ):
                self.get_logger().warn(
                    "停止发布 /joint_states：五轴真实反馈不完整或已陈旧；" + reason
                )
                self._last_warning = reason
                self._last_warning_at = now
            self._feedback_was_valid = False
            return

        if not self._feedback_was_valid:
            self.get_logger().info("五轴真实反馈完整且新鲜，开始持续发布 /joint_states")
        self._feedback_was_valid = True
        self._last_warning = ""

        names, positions, velocities = state
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = names
        message.position = positions
        message.velocity = velocities
        self._publisher.publish(message)


def main():
    rclpy.init()
    node = ArmFeedbackBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
