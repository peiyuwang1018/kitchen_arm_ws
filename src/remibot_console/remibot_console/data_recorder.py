"""Event-driven MCAP and Parquet recorder for kitchen-arm runs."""

from __future__ import annotations

import gc
import subprocess
import time
import uuid
from datetime import datetime
from pathlib import Path
from typing import Any

import pandas as pd
import rclpy
import rosbag2_py
import yaml
from action_msgs.msg import GoalStatus, GoalStatusArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import serialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from remibot_console.recording_table import SegmentJointTable


ACTION_STATUS_TOPIC = "/arm_controller/follow_joint_trajectory/_action/status"
JOINT_STATE_TOPIC = "/joint_states"
TARGET_TOPIC = "/arm/joint_targets"
JOY_TOPIC = "/joy"
MOTORS_READY_TOPIC = "/arm/motors_ready"
# Logs and state needed to explain an incident afterwards (2026-11-30: a stir
# planning failure could not be diagnosed because none of these were recorded).
EXTRA_RECORDED_TOPICS = {
    "/rosout",
    "/remibot/system_state",
    "/remibot/transition_cmd",
    "/remibot/transition_result",
    "/arm/feedback_status",
}
JOY_IDLE_SEC = 2.0
ACTIVE_GOAL_STATUSES = {
    GoalStatus.STATUS_ACCEPTED,
    GoalStatus.STATUS_EXECUTING,
    GoalStatus.STATUS_CANCELING,
}
TERMINAL_GOAL_STATUSES = {
    GoalStatus.STATUS_SUCCEEDED,
    GoalStatus.STATUS_CANCELED,
    GoalStatus.STATUS_ABORTED,
}


class DataRecorder(Node):
    """Write one MCAP and one Parquet file for each activity segment."""

    def __init__(self) -> None:
        super().__init__("remibot_data_recorder")
        default_output = str(Path("~/kitchen_arm_ws/data/recordings").expanduser())
        self.declare_parameter("output_dir", default_output)
        self.output_dir = Path(
            self.get_parameter("output_dir").get_parameter_value().string_value
        ).expanduser()
        self.output_dir.mkdir(parents=True, exist_ok=True)

        self.git_sha = self._read_git_sha()
        self.motors_ready = False
        self.last_joy_activity_ns: int | None = None

        self.writer: rosbag2_py.SequentialWriter | None = None
        self.segment_dir: Path | None = None
        self.segment_id: str | None = None
        self.segment_trigger: str | None = None
        self.segment_start_ns: int | None = None
        self.segment_start_iso: str | None = None
        self.segment_motors_ready_at_start = False
        self.motors_ready_transitions: list[dict[str, Any]] = []
        self.topics_seen: set[str] = set()
        self.joint_table = SegmentJointTable(self.declare_parameter("arm_dof", 5).value)
        self.registered_bag_topics: set[str] = set()
        self.active_trajectory_goal_id: bytes | None = None

        reliable_qos = QoSProfile(
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        ready_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.joint_state_sub = self.create_subscription(
            JointState,
            JOINT_STATE_TOPIC,
            self._joint_state_callback,
            reliable_qos,
        )
        self.target_sub = self.create_subscription(
            JointState, TARGET_TOPIC, self._target_callback, reliable_qos
        )
        self.action_status_sub = self.create_subscription(
            GoalStatusArray,
            ACTION_STATUS_TOPIC,
            self._action_status_callback,
            reliable_qos,
        )
        self.joy_sub = self.create_subscription(
            Joy,
            JOY_TOPIC,
            self._joy_callback,
            reliable_qos,
        )
        self.motors_ready_sub = self.create_subscription(
            Bool,
            MOTORS_READY_TOPIC,
            self._motors_ready_callback,
            ready_qos,
        )

        self.dynamic_subscriptions: dict[str, Any] = {}
        self.dynamic_topic_types: dict[str, str] = {}
        self.discovery_timer = self.create_timer(1.0, self._discover_md_topics)
        self.segment_timer = self.create_timer(0.1, self._check_joy_idle)
        self.start_segment_service = self.create_service(
            Trigger,
            "/remibot/recording/start_segment",
            self._manual_start_callback,
        )
        self.end_segment_service = self.create_service(
            Trigger,
            "/remibot/recording/end_segment",
            self._manual_end_callback,
        )
        self._discover_md_topics()
        self.get_logger().info(f"Event-driven recorder ready: {self.output_dir}")

    def _read_git_sha(self) -> str:
        workspace = Path("~/kitchen_arm_ws").expanduser()
        try:
            completed = subprocess.run(
                ["git", "-C", str(workspace), "rev-parse", "HEAD"],
                check=True,
                capture_output=True,
                text=True,
                timeout=2.0,
            )
            return completed.stdout.strip() or "unknown"
        except (OSError, subprocess.SubprocessError):
            return "unknown"

    def _discover_md_topics(self) -> None:
        for topic_name, topic_types in self.get_topic_names_and_types():
            if topic_name in self.dynamic_subscriptions:
                continue
            if not (topic_name.startswith("/md/") or topic_name in EXTRA_RECORDED_TOPICS):
                continue
            if not topic_types:
                continue
            type_name = topic_types[0]
            try:
                message_type = get_message(type_name)
                subscription = self.create_subscription(
                    message_type,
                    topic_name,
                    lambda msg, topic=topic_name, msg_type=type_name: self._md_callback(
                        topic, msg_type, msg
                    ),
                    QoSProfile(
                        depth=100,
                        reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.VOLATILE,
                    ),
                )
            except (AttributeError, ModuleNotFoundError, RuntimeError, ValueError) as exc:
                self.get_logger().warning(
                    f"Cannot subscribe to discovered topic {topic_name} "
                    f"({type_name}): {exc}"
                )
                continue
            self.dynamic_subscriptions[topic_name] = subscription
            self.dynamic_topic_types[topic_name] = type_name
            self.get_logger().info(
                f"Discovered topic for recording: {topic_name} ({type_name})"
            )

    def _action_status_callback(self, msg: GoalStatusArray) -> None:
        if self.writer is None:
            active = next(
                (
                    status
                    for status in msg.status_list
                    if status.status in ACTIVE_GOAL_STATUSES
                ),
                None,
            )
            if active is not None:
                self._start_segment(
                    "trajectory_action",
                    bytes(active.goal_info.goal_id.uuid),
                )

        self._record_message(ACTION_STATUS_TOPIC, "action_msgs/msg/GoalStatusArray", msg)

        if self.writer is None or self.segment_trigger != "trajectory_action":
            return
        for status in msg.status_list:
            goal_id = bytes(status.goal_info.goal_id.uuid)
            if (
                goal_id == self.active_trajectory_goal_id
                and status.status in TERMINAL_GOAL_STATUSES
            ):
                self._finish_segment()
                return

    def _joy_callback(self, msg: Joy) -> None:
        now_ns = time.time_ns()
        active = any(abs(value) > 0.05 for value in msg.axes) or any(
            bool(value) for value in msg.buttons
        )
        if active:
            began_after_idle = (
                self.last_joy_activity_ns is None
                or (now_ns - self.last_joy_activity_ns) / 1e9 > JOY_IDLE_SEC
            )
            self.last_joy_activity_ns = now_ns
            if began_after_idle and self.writer is None:
                self._start_segment("joy_activity")
        self._record_message(JOY_TOPIC, "sensor_msgs/msg/Joy", msg, now_ns)

    def _check_joy_idle(self) -> None:
        if (
            self.writer is None
            or self.segment_trigger != "joy_activity"
            or self.last_joy_activity_ns is None
        ):
            return
        if (time.time_ns() - self.last_joy_activity_ns) / 1e9 > JOY_IDLE_SEC:
            self._finish_segment()

    def _motors_ready_callback(self, msg: Bool) -> None:
        new_value = bool(msg.data)
        if self.writer is not None and new_value != self.motors_ready:
            self.motors_ready_transitions.append(
                {
                    "time_offset_sec": self._time_offset(time.time_ns()),
                    "value": new_value,
                }
            )
        self.motors_ready = new_value
        self._record_message(MOTORS_READY_TOPIC, "std_msgs/msg/Bool", msg)

    def _joint_state_callback(self, msg: JointState) -> None:
        if self.writer is None:
            return
        now_ns = time.time_ns()
        self._record_message(
            JOINT_STATE_TOPIC,
            "sensor_msgs/msg/JointState",
            msg,
            now_ns,
        )
        self.joint_table.observe_state(self._time_offset(now_ns), self.motors_ready, msg)

    def _target_callback(self, msg: JointState) -> None:
        if self.writer is None:
            return
        self._record_message(TARGET_TOPIC, "sensor_msgs/msg/JointState", msg)
        self.joint_table.observe_command(msg.name, msg.position)

    def _md_callback(self, topic_name: str, type_name: str, msg: Any) -> None:
        self._record_message(topic_name, type_name, msg)

    def _manual_start_callback(
        self,
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        if self.writer is not None:
            response.success = False
            response.message = (
                f"Segment already active ({self.segment_trigger}: {self.segment_id})"
            )
            return response
        self._start_segment("manual")
        response.success = True
        response.message = f"Started segment {self.segment_id}"
        return response

    def _manual_end_callback(
        self,
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        if self.writer is None:
            response.success = False
            response.message = "No active segment"
            return response
        segment_id = self.segment_id
        self._finish_segment()
        response.success = True
        response.message = f"Finished segment {segment_id}"
        return response

    def _start_segment(
        self,
        trigger: str,
        trajectory_goal_id: bytes | None = None,
    ) -> None:
        if self.writer is not None:
            return
        now = datetime.now().astimezone()
        segment_id = str(uuid.uuid4())
        trigger_label = {
            "trajectory_action": "traj",
            "joy_activity": "joy",
            "manual": "manual",
        }[trigger]
        directory_name = (
            f"{now.strftime('%Y-%m-%dT%H-%M-%S')}_{trigger_label}_{segment_id}"
        )
        segment_dir = self.output_dir / directory_name
        segment_dir.mkdir(parents=True, exist_ok=False)

        writer = rosbag2_py.SequentialWriter()
        writer.open(
            rosbag2_py.StorageOptions(
                uri=str(segment_dir / ".rosbag2"),
                storage_id="mcap",
            ),
            rosbag2_py.ConverterOptions("", ""),
        )

        self.writer = writer
        self.segment_dir = segment_dir
        self.segment_id = segment_id
        self.segment_trigger = trigger
        self.segment_start_ns = time.time_ns()
        self.segment_start_iso = now.isoformat(timespec="milliseconds")
        self.segment_motors_ready_at_start = self.motors_ready
        self.motors_ready_transitions = []
        self.topics_seen = set()
        self.joint_table.clear()
        self.registered_bag_topics = set()
        self.active_trajectory_goal_id = trajectory_goal_id
        self.get_logger().info(
            f"Recording segment {segment_id} ({trigger}) to {segment_dir}"
        )

    def _record_message(
        self,
        topic_name: str,
        type_name: str,
        msg: Any,
        timestamp_ns: int | None = None,
    ) -> None:
        if self.writer is None:
            return
        if topic_name not in self.registered_bag_topics:
            self.writer.create_topic(
                rosbag2_py.TopicMetadata(
                    name=topic_name,
                    type=type_name,
                    serialization_format="cdr",
                )
            )
            self.registered_bag_topics.add(topic_name)
        self.writer.write(
            topic_name,
            serialize_message(msg),
            timestamp_ns if timestamp_ns is not None else time.time_ns(),
        )
        self.topics_seen.add(topic_name)

    def _time_offset(self, timestamp_ns: int) -> float:
        if self.segment_start_ns is None:
            return 0.0
        return max(0.0, (timestamp_ns - self.segment_start_ns) / 1e9)

    def _finish_segment(self) -> None:
        if (
            self.writer is None
            or self.segment_dir is None
            or self.segment_start_ns is None
            or self.segment_start_iso is None
            or self.segment_id is None
            or self.segment_trigger is None
        ):
            return

        end_ns = time.time_ns()
        end_time = datetime.now().astimezone()
        segment_dir = self.segment_dir
        metadata = {
            "segment_id": self.segment_id,
            "start_time_iso": self.segment_start_iso,
            "end_time_iso": end_time.isoformat(timespec="milliseconds"),
            "duration_sec": max(0.0, (end_ns - self.segment_start_ns) / 1e9),
            "trigger": self.segment_trigger,
            "motors_ready_at_start": self.segment_motors_ready_at_start,
            "motors_ready_transitions": list(self.motors_ready_transitions),
            "joint_names": list(self.joint_table.joints),
            "topics_recorded": sorted(self.topics_seen),
            "git_sha": self.git_sha,
            "notes": "",
        }

        writer = self.writer
        self.writer = None
        del writer
        gc.collect()

        temporary_bag_dir = segment_dir / ".rosbag2"
        mcap_files = list(temporary_bag_dir.glob("*.mcap"))
        if len(mcap_files) != 1:
            raise RuntimeError(
                f"Expected one MCAP file in {temporary_bag_dir}, found {len(mcap_files)}"
            )
        mcap_files[0].replace(segment_dir / "segment.mcap")
        rosbag_metadata = temporary_bag_dir / "metadata.yaml"
        if rosbag_metadata.exists():
            rosbag_metadata.unlink()
        temporary_bag_dir.rmdir()

        dataframe = pd.DataFrame(self.joint_table.rows, columns=self.joint_table.columns)
        dataframe.to_parquet(segment_dir / "segment.parquet", index=False)
        (segment_dir / "metadata.yaml").write_text(
            yaml.safe_dump(metadata, sort_keys=False),
            encoding="utf-8",
        )
        self.get_logger().info(
            f"Finished segment {self.segment_id}: "
            f"{metadata['duration_sec']:.3f}s, "
            f"{len(self.joint_table.rows)} joint samples"
        )

        self.segment_dir = None
        self.segment_id = None
        self.segment_trigger = None
        self.segment_start_ns = None
        self.segment_start_iso = None
        self.motors_ready_transitions = []
        self.topics_seen = set()
        self.joint_table.clear()
        self.registered_bag_topics = set()
        self.active_trajectory_goal_id = None

    def finish_active_segment(self) -> None:
        if self.writer is not None:
            self._finish_segment()


def main() -> None:
    rclpy.init()
    node = DataRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.finish_active_segment()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
