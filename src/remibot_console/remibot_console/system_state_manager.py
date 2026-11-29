"""Authoritative demo state machine and ROS 2 hardware orchestration node."""

from __future__ import annotations

import json
import math
import time
from collections import OrderedDict
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional, Sequence

import yaml

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest
from moveit_msgs.srv import GetCartesianPath, GetPositionIK
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import Trigger


LAYER2_STABLE_STATES = {"WAITING_MANUAL_INIT", "LIFT_UNKNOWN", "STOWED", "READY"}
JOINT_NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5")
LAYER2_TRANSITIONAL_STATES = {
    "CALIBRATING",
    "CHECK_LIFT_STATE",
    "HOMING_LIFT",
    "MOVING_TO_SAFE_LIFTING",
    "LIFTING_UP",
    "LIFTING_DOWN",
    "MOVING_TO_HOME",
}
LAYER3_STABLE_STATES = {"IDLE", "PREP_POSE", "OVER_POT"}
MODE_TOGGLE_LAYER2_STATES = {"STOWED", "LIFT_UNKNOWN", "READY"}
MODE_TOGGLE_READY_LAYER3_STATES = {
    "IDLE",
    "PREP_POSE",
    "OVER_POT",
    "HOLDING_TOOL",
}
LIFT_POSITION_MAX = 77000
UNSUPPORTED_DEMO_STATES = {
    "HOLDING_TOOL",
    "APPROACHING_TOOL_1",
    "APPROACHING_TOOL_2",
    "APPROACHING_TOOL_3",
    "DOCKING",
    "UNDOCKING",
}
MANUAL_JOINT_LIMITS = (
    (-math.pi, math.pi),
    (0.0, 2.618),
    (0.0, 2.182),
    (-1.833, 1.222),
    (-2.0 * math.pi, 2.0 * math.pi),
)
MANUAL_JOINT_STEP_RAD = 0.024
MANUAL_JOYSTICK_DEADZONE = 0.1


def lift_state_is_trusted_bottom(lift_state: Optional[Mapping[str, Any]]) -> bool:
    """Require both homing trust and physical bottom-limit confirmation."""
    return bool(
        lift_state
        and lift_state.get("homed", False)
        and lift_state.get("limit_triggered", False)
    )


def manual_joint_target_from_axes(
    current: Sequence[float],
    axes: Sequence[float],
    *,
    step: float = MANUAL_JOINT_STEP_RAD,
    deadzone: float = MANUAL_JOYSTICK_DEADZONE,
) -> tuple[tuple[float, ...], bool]:
    """Apply the hardware-verified legacy PS4 mapping to a joint target."""
    if len(current) != len(JOINT_NAMES) or len(axes) <= 5:
        return tuple(float(value) for value in current), False

    from kitchen_qt.joy_mapping import (
        AXIS_L2,
        AXIS_LEFT_LR,
        AXIS_LEFT_UD,
        AXIS_R2,
        AXIS_RIGHT_LR,
        AXIS_RIGHT_UD,
    )

    def dz(value: float) -> float:
        value = float(value)
        return value if abs(value) > deadzone else 0.0

    deltas = (
        dz(axes[AXIS_LEFT_LR]),
        dz(axes[AXIS_LEFT_UD]),
        dz(axes[AXIS_RIGHT_UD]),
        dz((float(axes[AXIS_R2]) - float(axes[AXIS_L2])) / 2.0),
        dz(axes[AXIS_RIGHT_LR]),
    )
    active = any(delta != 0.0 for delta in deltas)
    target = tuple(
        max(lower, min(upper, float(value) + delta * step))
        for value, delta, (lower, upper) in zip(
            current, deltas, MANUAL_JOINT_LIMITS
        )
    )
    return target, active


@dataclass(frozen=True)
class Effect:
    """Side effect requested by the pure state machine core."""

    name: str
    data: Mapping[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class TransitionResult:
    accepted: bool
    reason: str
    effects: tuple[Effect, ...] = ()


@dataclass(frozen=True)
class PoseConfiguration:
    poses: Mapping[str, tuple[float, ...]]
    descriptions: Mapping[str, str]
    safe_lifting_calibrated: bool
    lift_up_position: int
    lift_down_position: int
    lift_timeout_sec: float


class PoseConfigurationError(ValueError):
    """Raised when the hardware pose file is absent or unsafe."""


def _joint_vector(value: Any, key: str) -> tuple[float, ...]:
    if not isinstance(value, list) or len(value) != 5:
        raise PoseConfigurationError(f"poses.{key}.joints must contain exactly 5 values")
    if any(isinstance(item, bool) or not isinstance(item, (int, float)) for item in value):
        raise PoseConfigurationError(f"poses.{key}.joints must contain only numeric values")
    joints = tuple(float(item) for item in value)
    if not all(math.isfinite(item) for item in joints):
        raise PoseConfigurationError(f"poses.{key}.joints must be finite")
    return joints


def load_pose_configuration(
    path: str | Path,
    *,
    allow_uncalibrated: bool = False,
) -> PoseConfiguration:
    """Load and validate poses.yaml, including the safe-lifting safety latch."""

    pose_path = Path(path).expanduser()
    if not pose_path.is_file():
        raise PoseConfigurationError(f"pose configuration not found: {pose_path}")
    try:
        document = yaml.safe_load(pose_path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise PoseConfigurationError(f"cannot read pose configuration: {exc}") from exc
    if not isinstance(document, dict):
        raise PoseConfigurationError("pose configuration root must be a mapping")

    pose_nodes = document.get("poses")
    lift_node = document.get("lift")
    if not isinstance(pose_nodes, dict) or not isinstance(lift_node, dict):
        raise PoseConfigurationError("pose configuration requires poses and lift mappings")

    required_pose_keys = ("home", "safe_lifting", "prep", "over_pot")
    poses: dict[str, tuple[float, ...]] = {}
    descriptions: dict[str, str] = {}
    for key in required_pose_keys:
        node = pose_nodes.get(key)
        if not isinstance(node, dict):
            raise PoseConfigurationError(f"poses.{key} must be a mapping")
        poses[key] = _joint_vector(node.get("joints"), key)
        description = node.get("description")
        if not isinstance(description, str) or not description.strip():
            raise PoseConfigurationError(f"poses.{key}.description must be a non-empty string")
        descriptions[key] = description.strip()

    safe_node = pose_nodes["safe_lifting"]
    calibrated = safe_node.get("calibrated")
    if not isinstance(calibrated, bool):
        raise PoseConfigurationError("poses.safe_lifting.calibrated must be true or false")
    if not calibrated and not allow_uncalibrated:
        raise PoseConfigurationError(
            "safe_lifting is not calibrated; measure the dedicated lift stow pose, "
            "set calibrated: true, or explicitly set allow_uncalibrated:=true for dry-run testing"
        )

    up_position = lift_node.get("up_position")
    down_position = lift_node.get("down_position")
    timeout_sec = lift_node.get("timeout_sec")
    if (
        isinstance(up_position, bool)
        or not isinstance(up_position, int)
        or not 0 <= up_position <= LIFT_POSITION_MAX
    ):
        raise PoseConfigurationError(
            f"lift.up_position must be an integer in [0, {LIFT_POSITION_MAX}]"
        )
    if (
        isinstance(down_position, bool)
        or not isinstance(down_position, int)
        or not 0 <= down_position <= LIFT_POSITION_MAX
    ):
        raise PoseConfigurationError(
            f"lift.down_position must be an integer in [0, {LIFT_POSITION_MAX}]"
        )
    if up_position <= down_position:
        raise PoseConfigurationError("lift.up_position must be greater than down_position")
    if (
        isinstance(timeout_sec, bool)
        or not isinstance(timeout_sec, (int, float))
        or not math.isfinite(float(timeout_sec))
        or float(timeout_sec) <= 0.0
    ):
        raise PoseConfigurationError("lift.timeout_sec must be a positive finite number")

    # These are intentionally independent keys.  In particular, prep is the
    # legacy safe_height pose and must never silently substitute safe_lifting.
    return PoseConfiguration(
        poses=poses,
        descriptions=descriptions,
        safe_lifting_calibrated=calibrated,
        lift_up_position=up_position,
        lift_down_position=down_position,
        lift_timeout_sec=float(timeout_sec),
    )


class DemoStateMachine:
    """Pure, table-driven Layer 2/Layer 3 state machine for Iteration 3b."""

    # The table defines which user requests are legal. Completion callbacks
    # below advance transitional states only after the hardware reports done.
    LAYER2_REQUEST_TABLE: Mapping[tuple[str, str], str] = {
        ("WAITING_MANUAL_INIT", "CALIBRATING"): "CALIBRATE",
        ("LIFT_UNKNOWN", "STOWED"): "DECLARE_DOWN",
        ("LIFT_UNKNOWN", "READY"): "DECLARE_UP",
        ("LIFT_UNKNOWN", "MOVING_TO_SAFE_LIFTING"): "HOMING",
        ("LIFT_UNKNOWN", "HOMING_LIFT"): "HOMING",
        ("STOWED", "READY"): "RAISE",
        ("STOWED", "MOVING_TO_SAFE_LIFTING"): "RAISE",
        ("READY", "STOWED"): "STOW",
        ("READY", "MOVING_TO_SAFE_LIFTING"): "STOW",
    }
    LAYER3_REQUEST_TABLE: Mapping[tuple[str, str], tuple[str, str]] = {
        ("IDLE", "PREP_POSE"): ("MOVE_POSE", "prep"),
        ("PREP_POSE", "IDLE"): ("MOVE_POSE", "home"),
        ("PREP_POSE", "OVER_POT"): ("MOVE_POSE", "over_pot"),
        ("OVER_POT", "PREP_POSE"): ("MOVE_POSE", "prep"),
        ("OVER_POT", "IDLE"): ("MOVE_POSE", "home"),
    }
    SAFE_LIFT_SUCCESSORS: Mapping[str, tuple[str, str]] = {
        "HOMING": ("HOMING_LIFT", "LIFT_HOME"),
        "RAISE": ("LIFTING_UP", "LIFT_GOTO_UP"),
        "STOW": ("LIFTING_DOWN", "LIFT_GOTO_DOWN"),
    }
    HOME_SUCCESSORS: Mapping[str, str] = {
        "TO_STOWED": "STOWED",
        "TO_READY": "READY",
    }

    def __init__(self, *, safe_lifting_available: bool) -> None:
        self.layer2_state = "BOOT"
        self.layer3_state: Optional[str] = None
        self.current_tool = 0
        self.mode = "AUTO"
        self.next_action = ""
        self.estop_reason = ""
        self._safe_lifting_available = bool(safe_lifting_available)
        self._motors_ready_once = False
        self._pending_layer3_source: Optional[str] = None
        self._pending_layer3_target: Optional[str] = None
        self._stir_stop_requested = False
        self._stir_direction = "CW"
        self._stow_after_stir = False
        self._declare_up_pending = False
        self._declare_up_arm_home = False
        self._declare_up_confirmed = False

    def snapshot(self) -> dict[str, Any]:
        return {
            "layer2_state": self.layer2_state,
            "layer3_state": self.layer3_state,
            "current_tool": self.current_tool,
            "mode": self.mode,
            "next_action": self.next_action,
            "stir_direction": self._stir_direction,
            "estop_latched": self.layer2_state == "EMERGENCY_STOP",
            "estop_reason": self.estop_reason,
            "limited_demo": True,
        }

    def _accept(self, reason: str, *effects: Effect) -> TransitionResult:
        return TransitionResult(True, reason, tuple(effects))

    def _reject(self, reason: str) -> TransitionResult:
        return TransitionResult(False, reason)

    def _set_layer2(self, state: str) -> None:
        self.layer2_state = state
        if state == "READY":
            if self.layer3_state not in LAYER3_STABLE_STATES | {"STIRRING"}:
                self.layer3_state = "IDLE"
        else:
            self.layer3_state = None
            self._pending_layer3_source = None
            self._pending_layer3_target = None
            self._stir_stop_requested = False

    def on_motors_ready(self, ready: bool) -> TransitionResult:
        if ready:
            self._motors_ready_once = True
            if self.layer2_state == "BOOT":
                self._set_layer2("WAITING_MANUAL_INIT")
                return self._accept("motors ready; waiting for manual initialization")
            return self._reject("motors-ready update does not change the current state")
        if self._motors_ready_once and self.layer2_state not in {"BOOT", "EMERGENCY_STOP"}:
            return self.request_estop("motors_ready became false")
        return self._reject("motors are not ready")

    def request_transition(
        self,
        target: str,
        *,
        stir_direction: str = "CW",
    ) -> TransitionResult:
        target = str(target).strip().upper()
        if target == "EMERGENCY_STOP":
            return self.request_estop("transition request")
        if target == "RESET_ESTOP":
            return self.reset_estop()
        if target == "TOGGLE_MODE":
            return self.toggle_mode()
        if target in UNSUPPORTED_DEMO_STATES or target.startswith("APPROACHING_TOOL_"):
            return self._reject(f"{target} is not available in the limited demo (tool is fixed to NONE)")
        if self.layer2_state == "EMERGENCY_STOP":
            return self._reject("reset ESTOP before requesting another transition")

        if (
            self.layer2_state == "READY"
            and target in {"STOWED", "MOVING_TO_SAFE_LIFTING"}
        ):
            if self._pending_layer3_target is not None:
                return self._reject("finish the active Layer 3 pose motion before stowing")
            if self.layer3_state == "STIRRING":
                if not self._safe_lifting_available:
                    return self._reject("safe_lifting is not calibrated; stow is blocked")
                self._stir_stop_requested = True
                self._stow_after_stir = True
                return self._accept(
                    "stow queued; current stirring rotation remains atomic"
                )

        layer2_action = self.LAYER2_REQUEST_TABLE.get((self.layer2_state, target))
        if layer2_action is not None:
            return self._start_layer2_action(layer2_action)

        if self.layer2_state != "READY":
            return self._reject(
                f"transition {self.layer2_state} -> {target} is not in the Layer 2 transition table"
            )
        if self._pending_layer3_target is not None:
            return self._reject(
                f"arm is still moving toward {self._pending_layer3_target}"
            )

        if self.layer3_state == "STIRRING" and target == "OVER_POT":
            self._stir_stop_requested = True
            return self._accept("stir stop queued; current rotation remains atomic")

        layer3_action = self.LAYER3_REQUEST_TABLE.get((self.layer3_state or "", target))
        if layer3_action is not None:
            action, pose_key = layer3_action
            if action == "MOVE_POSE":
                if target == "OVER_POT" and self.mode != "AUTO":
                    return self._reject("OVER_POT transition requires AUTO operation mode")
                self._pending_layer3_source = self.layer3_state
                self._pending_layer3_target = target
                return self._accept(
                    f"moving {self.layer3_state} -> {target}",
                    Effect("MOVE_JOINT_POSE", {"pose": pose_key}),
                )

        if self.layer3_state == "OVER_POT" and target == "STIRRING":
            if self.mode != "AUTO":
                return self._reject("stirring requires AUTO operation mode")
            if self.current_tool not in {0, 1}:
                return self._reject("stirring requires no tool or the spoon")
            direction = stir_direction.strip().upper()
            if direction not in {"CW", "CCW"}:
                return self._reject("stir direction must be CW or CCW")
            self.layer3_state = "STIRRING"
            self._stir_direction = direction
            self._stir_stop_requested = False
            self._stow_after_stir = False
            return self._accept(
                f"started atomic {direction} stirring rotations",
                Effect("START_STIR_ROTATION", {"direction": direction}),
            )

        return self._reject(
            f"transition {self.layer3_state} -> {target} is not in the limited Layer 3 table"
        )

    def _start_layer2_action(self, action: str) -> TransitionResult:
        if action in {"HOMING", "RAISE", "STOW", "DECLARE_UP"} and not self._safe_lifting_available:
            return self._reject("safe_lifting is not calibrated; READY-related motion is blocked")
        if action == "CALIBRATE":
            self._set_layer2("CALIBRATING")
            return self._accept("calibration started", Effect("START_CALIBRATION"))
        if action == "DECLARE_DOWN":
            self.next_action = ""
            self._set_layer2("STOWED")
            return self._accept("operator declared lift DOWN")
        if action == "DECLARE_UP":
            self.next_action = "TO_READY"
            self._set_layer2("MOVING_TO_HOME")
            self._declare_up_pending = True
            self._declare_up_arm_home = False
            self._declare_up_confirmed = False
            return self._accept(
                "operator declared lift UP; trusting lift and moving arm home",
                Effect("LIFT_TRUST_UP"),
                Effect("MOVE_JOINT_POSE", {"pose": "home"}),
            )
        if action in self.SAFE_LIFT_SUCCESSORS:
            self.next_action = action
            self._set_layer2("MOVING_TO_SAFE_LIFTING")
            return self._accept(
                f"moving to dedicated safe_lifting pose for {action}",
                Effect("MOVE_JOINT_POSE", {"pose": "safe_lifting"}),
            )
        return self._reject(f"unimplemented Layer 2 action: {action}")

    def on_calibration_complete(self, success: bool) -> TransitionResult:
        if self.layer2_state != "CALIBRATING":
            return self._reject("calibration completion ignored outside CALIBRATING")
        if not success:
            return self.request_estop("encoder calibration failed")
        self._set_layer2("CHECK_LIFT_STATE")
        return self._accept("encoders zeroed; checking lift state", Effect("CHECK_LIFT_STATE"))

    def on_lift_state_checked(self, at_bottom: bool) -> TransitionResult:
        if self.layer2_state != "CHECK_LIFT_STATE":
            return self._reject("lift check ignored outside CHECK_LIFT_STATE")
        self.next_action = ""
        self._set_layer2("STOWED" if at_bottom else "LIFT_UNKNOWN")
        return self._accept("lift bottom confirmed" if at_bottom else "lift position is unknown")

    def on_arm_motion_complete(self, success: bool) -> TransitionResult:
        if self._pending_layer3_target is not None:
            source = self._pending_layer3_source
            target = self._pending_layer3_target
            self._pending_layer3_source = None
            self._pending_layer3_target = None
            if not success:
                return self.request_estop(f"MoveIt failed during {source} -> {target}")
            self.layer3_state = target
            return self._accept(f"arrived at {target}")

        if self.layer2_state == "MOVING_TO_SAFE_LIFTING":
            action = self.next_action
            if not success:
                return self.request_estop(f"MoveIt failed while routing safe_lifting -> {action}")
            successor = self.SAFE_LIFT_SUCCESSORS.get(action)
            if successor is None:
                return self.request_estop(f"invalid safe-lifting next_action: {action!r}")
            state, effect_name = successor
            self._set_layer2(state)
            return self._accept(
                f"safe_lifting reached; continuing {action}",
                Effect(effect_name),
            )

        if self.layer2_state == "MOVING_TO_HOME":
            action = self.next_action
            if not success:
                return self.request_estop(f"MoveIt failed while routing home -> {action}")
            if self._declare_up_pending:
                self._declare_up_arm_home = True
                if not self._declare_up_confirmed:
                    return self._accept("arm home reached; waiting for EVENT trusted_up")
            return self._complete_home_route(action)

        return self._reject("arm completion ignored because no arm transition is active")

    def on_lift_event(self, name: str, value: Optional[int] = None) -> TransitionResult:
        name = str(name).strip().lower()
        if name == "timeout":
            return self.request_estop("lift motion timeout")
        if name == "stopped":
            if self.layer2_state in {"HOMING_LIFT", "LIFTING_UP", "LIFTING_DOWN"}:
                return self.request_estop("lift stopped before completing the requested motion")
            return self._reject("lift stopped while no lift transition was active")

        if name == "trusted_up" and self._declare_up_pending:
            self._declare_up_confirmed = True
            if self._declare_up_arm_home:
                return self._complete_home_route("TO_READY")
            return self._accept("lift UP trust confirmed; waiting for arm home")

        if self.layer2_state == "HOMING_LIFT" and name in {"homed", "limit_hit"}:
            return self._start_moving_home("TO_STOWED", "lift homing complete")
        if self.layer2_state == "LIFTING_UP" and name == "reached":
            return self._start_moving_home("TO_READY", f"lift reached {value}")
        if self.layer2_state == "LIFTING_DOWN" and name in {"reached", "homed", "limit_hit"}:
            return self._start_moving_home("TO_STOWED", f"lift reached bottom ({value})")
        return self._reject(f"lift event {name!r} does not advance {self.layer2_state}")

    def _start_moving_home(self, next_action: str, reason: str) -> TransitionResult:
        self._declare_up_pending = False
        self._declare_up_arm_home = False
        self._declare_up_confirmed = False
        self.next_action = next_action
        self._set_layer2("MOVING_TO_HOME")
        return self._accept(
            f"{reason}; moving arm home ({next_action})",
            Effect("MOVE_JOINT_POSE", {"pose": "home"}),
        )

    def _complete_home_route(self, action: str) -> TransitionResult:
        state = self.HOME_SUCCESSORS.get(action)
        if state is None:
            return self.request_estop(f"invalid home next_action: {action!r}")
        self._declare_up_pending = False
        self._declare_up_arm_home = False
        self._declare_up_confirmed = False
        self.next_action = ""
        self._set_layer2(state)
        return self._accept(f"home reached; entered {state}")

    def on_stir_rotation_complete(self, success: bool) -> TransitionResult:
        if self.layer2_state != "READY" or self.layer3_state != "STIRRING":
            return self._reject("stir completion ignored outside STIRRING")
        if not success:
            return self.request_estop("stirring trajectory failed")
        stop_result = self.complete_stir_boundary_if_stop_requested()
        if stop_result is not None:
            return stop_result
        return self._accept(
            "rotation completed; starting the next atomic rotation",
            Effect("START_STIR_ROTATION", {"direction": self._stir_direction}),
        )

    def complete_stir_boundary_if_stop_requested(
        self,
    ) -> Optional[TransitionResult]:
        """Consume a stop/stow request while no stirring rotation is active."""
        if (
            self.layer2_state != "READY"
            or self.layer3_state != "STIRRING"
            or not self._stir_stop_requested
        ):
            return None
        self._stir_stop_requested = False
        if self._stow_after_stir:
            self._stow_after_stir = False
            return self._start_layer2_action("STOW")
        self.layer3_state = "OVER_POT"
        return self._accept("stirring stopped at completed rotation boundary")

    def toggle_mode(self) -> TransitionResult:
        if self._pending_layer3_target is not None:
            return self._reject("operation mode cannot change during a pose motion")
        stable = self.layer2_state in MODE_TOGGLE_LAYER2_STATES and (
            self.layer2_state != "READY"
            or self.layer3_state in MODE_TOGGLE_READY_LAYER3_STATES
        )
        if not stable:
            return self._reject("operation mode can change only in a stable state")
        if self.mode == "AUTO":
            self.mode = "MANUAL"
            return self._accept(
                "operation mode changed to MANUAL",
                Effect("ENTER_MANUAL_CONTROL"),
            )

        self.mode = "AUTO"
        effects = [Effect("EXIT_MANUAL_CONTROL")]
        if self.layer2_state == "READY":
            # Manual motion invalidates the semantic Layer 3 pose label even
            # when it still says PREP_POSE. Always re-establish the physical
            # PREP pose before accepting further automatic preset motion.
            self._pending_layer3_source = self.layer3_state
            self._pending_layer3_target = "PREP_POSE"
            effects.append(Effect("MOVE_JOINT_POSE", {"pose": "prep"}))
            return self._accept(
                "returning to PREP_POSE before resuming AUTO operation",
                *effects,
            )
        return self._accept("operation mode changed to AUTO", *effects)

    def request_estop(self, reason: str) -> TransitionResult:
        if self.layer2_state == "EMERGENCY_STOP":
            return self._reject("ESTOP is already latched")
        self.estop_reason = str(reason).strip() or "unspecified ESTOP request"
        self.next_action = ""
        self.current_tool = 0
        self._declare_up_pending = False
        self._declare_up_arm_home = False
        self._declare_up_confirmed = False
        self._stow_after_stir = False
        self._set_layer2("EMERGENCY_STOP")
        return self._accept(
            f"ESTOP latched: {self.estop_reason}",
            Effect("STOP_ALL"),
        )

    def reset_estop(self) -> TransitionResult:
        if self.layer2_state != "EMERGENCY_STOP":
            return self._reject("ESTOP reset is valid only while ESTOP is latched")
        self.estop_reason = ""
        self.next_action = ""
        self.mode = "AUTO"
        self._declare_up_pending = False
        self._declare_up_arm_home = False
        self._declare_up_confirmed = False
        self._stow_after_stir = False
        self._set_layer2("BOOT")
        return self._accept("ESTOP reset; returning to BOOT", Effect("RECHECK_MOTORS"))


@dataclass(frozen=True)
class JoystickCommand:
    kind: str
    target: str = ""
    stir_direction: str = "CW"


class JoystickEdgeMapper:
    """Map rising button edges to state-machine requests."""

    def __init__(self) -> None:
        self._previous_buttons: list[int] = []
        self._previous_dpad = (0, 0)

    @staticmethod
    def _pressed(buttons: Sequence[int], index: int) -> bool:
        return index < len(buttons) and bool(buttons[index])

    def map(
        self,
        axes: Sequence[float],
        buttons: Sequence[int],
        snapshot: Mapping[str, Any],
    ) -> tuple[Optional[JoystickCommand], Optional[tuple[int, int]]]:
        from kitchen_qt.joy_mapping import (
            AXIS_DPAD_H,
            AXIS_DPAD_V,
            BTN_CIRCLE,
            BTN_CROSS,
            BTN_L1,
            BTN_OPTIONS,
            BTN_R1,
            BTN_SQUARE,
            BTN_TRIANGLE,
        )

        def rising(index: int) -> bool:
            previous = index < len(self._previous_buttons) and bool(self._previous_buttons[index])
            return self._pressed(buttons, index) and not previous

        dpad = (
            int(round(axes[AXIS_DPAD_H])) if AXIS_DPAD_H < len(axes) else 0,
            int(round(axes[AXIS_DPAD_V])) if AXIS_DPAD_V < len(axes) else 0,
        )
        dpad_edge = dpad if dpad != (0, 0) and dpad != self._previous_dpad else None
        rising_edges = {
            index: rising(index)
            for index in (
                BTN_OPTIONS,
                BTN_CIRCLE,
                BTN_CROSS,
                BTN_TRIANGLE,
                BTN_SQUARE,
                BTN_L1,
                BTN_R1,
            )
        }
        command: Optional[JoystickCommand] = None
        if rising_edges[BTN_OPTIONS]:
            command = JoystickCommand("ESTOP")
        elif rising_edges[BTN_CIRCLE]:
            command = JoystickCommand("TOGGLE_MODE")
        elif (
            snapshot.get("layer2_state") == "READY"
            and snapshot.get("mode") == "AUTO"
        ):
            layer3 = snapshot.get("layer3_state")
            stir_direction = str(snapshot.get("stir_direction", "CW")).upper()
            if layer3 == "STIRRING" and (
                rising_edges[BTN_SQUARE]
                or (stir_direction == "CW" and rising_edges[BTN_R1])
                or (stir_direction == "CCW" and rising_edges[BTN_L1])
            ):
                command = JoystickCommand("TRANSITION", "OVER_POT")
            elif rising_edges[BTN_CROSS] and layer3 in {"PREP_POSE", "OVER_POT"}:
                command = JoystickCommand("TRANSITION", "IDLE")
            elif rising_edges[BTN_TRIANGLE] and layer3 in {"IDLE", "OVER_POT"}:
                command = JoystickCommand("TRANSITION", "PREP_POSE")
            elif (
                rising_edges[BTN_SQUARE]
                and layer3 == "PREP_POSE"
            ):
                command = JoystickCommand("TRANSITION", "OVER_POT")
            elif (
                rising_edges[BTN_L1]
                and layer3 == "OVER_POT"
                and snapshot.get("mode") == "AUTO"
            ):
                command = JoystickCommand("TRANSITION", "STIRRING", "CW")
            elif (
                rising_edges[BTN_R1]
                and layer3 == "OVER_POT"
                and snapshot.get("mode") == "AUTO"
            ):
                command = JoystickCommand("TRANSITION", "STIRRING", "CCW")

        self._previous_buttons = [int(value) for value in buttons]
        self._previous_dpad = dpad
        return command, dpad_edge


class JoystickHeartbeat:
    """Monotonic-clock heartbeat that arms only outside BOOT and ESTOP."""

    def __init__(self, timeout_sec: float = 3.0) -> None:
        self.timeout_sec = float(timeout_sec)
        self.last_message_at: Optional[float] = None
        self.active_since: Optional[float] = None

    def observe(self, now: float) -> None:
        self.last_message_at = float(now)

    def expired(self, now: float, layer2_state: str) -> bool:
        now = float(now)
        if layer2_state in {"BOOT", "EMERGENCY_STOP"}:
            self.active_since = None
            return False
        if self.active_since is None:
            self.active_since = now
            return False
        reference = self.active_since
        if self.last_message_at is not None and self.last_message_at >= self.active_since:
            reference = self.last_message_at
        return now - reference > self.timeout_sec


class TransitionReplayCache:
    """Bounded request-id cache that makes transition commands idempotent."""

    def __init__(self, max_entries: int = 128) -> None:
        self.max_entries = int(max_entries)
        self._entries: OrderedDict[
            str, tuple[tuple[str, str], TransitionResult]
        ] = OrderedDict()

    def lookup(
        self,
        request_id: str,
        fingerprint: tuple[str, str],
    ) -> Optional[TransitionResult]:
        if not request_id or request_id not in self._entries:
            return None
        stored_fingerprint, result = self._entries[request_id]
        self._entries.move_to_end(request_id)
        if stored_fingerprint != fingerprint:
            raise ValueError("request_id was reused with a different transition payload")
        return result

    def remember(
        self,
        request_id: str,
        fingerprint: tuple[str, str],
        result: TransitionResult,
    ) -> None:
        if not request_id:
            return
        self._entries[request_id] = (fingerprint, result)
        self._entries.move_to_end(request_id)
        while len(self._entries) > self.max_entries:
            self._entries.popitem(last=False)


class TransitionDebouncer:
    """Suppress distinct requests with the same payload inside a short window."""

    def __init__(self, window_sec: float = 0.25) -> None:
        self.window_sec = float(window_sec)
        self._last_seen: dict[tuple[str, str], float] = {}

    def accept(self, fingerprint: tuple[str, str], now: float) -> bool:
        now = float(now)
        previous = self._last_seen.get(fingerprint)
        self._last_seen[fingerprint] = now
        return previous is None or now - previous >= self.window_sec


JOINT_STATE_MAX_AGE_SEC = 0.5
# Physical kitchen installation is 90 mm farther toward the wall (-X) than
# the original CAD-derived scene coordinates.
STIR_CENTER = (-0.178, -0.240, 0.220)
STIR_ORIENTATION = (0.0, 0.7071, 0.0, 0.7071)
# A 30 mm radius plans completely in both directions at the wall-shifted pot
# pose. The former 50 mm circle crossed the arm's continuous reach boundary.
STIR_RADIUS = 0.030
STIR_STEPS = 36
STIR_EEF_STEP = 0.005
STIR_ROTATION_DURATION_SEC = 2.0
STIR_CARTESIAN_RETRY_DELAY_SEC = 0.2
STIR_CARTESIAN_MAX_ATTEMPTS = 2
STIR_IK_TIMEOUT_SEC = 3.0
STIR_START_MOVE_TIMEOUT_SEC = 20.0
STIR_START_FEEDBACK_TIMEOUT_SEC = 1.0
STIR_INTER_ROTATION_FEEDBACK_TIMEOUT_SEC = 2.0
STIR_ENDPOINT_WARNING_TOLERANCE = 0.03


def joint_state_is_complete_and_fresh(
    message: Optional[JointState],
    received_at: Optional[float],
    now: float,
) -> bool:
    if message is None or received_at is None:
        return False
    if now - received_at > JOINT_STATE_MAX_AGE_SEC:
        return False
    indexes = {name: index for index, name in enumerate(message.name)}
    return all(
        name in indexes and indexes[name] < len(message.position)
        for name in JOINT_NAMES
    )


def joint_state_is_newer_complete_and_fresh(
    message: Optional[JointState],
    received_at: Optional[float],
    now: float,
    sequence: int,
    minimum_sequence: int,
) -> bool:
    return sequence > minimum_sequence and joint_state_is_complete_and_fresh(
        message, received_at, now
    )


def inter_rotation_feedback_ready(
    message: Optional[JointState],
    received_at: Optional[float],
    now: float,
    sequence: int,
    minimum_sequence: int,
) -> bool:
    """Mirror the proven legacy loop: require fresh post-completion feedback."""
    return joint_state_is_newer_complete_and_fresh(
        message, received_at, now, sequence, minimum_sequence
    )


def joint_position_errors(
    message: Optional[JointState],
    target_positions: Optional[tuple[float, ...]],
) -> Optional[dict[str, float]]:
    """Return target-minus-feedback errors in deterministic arm joint order."""
    if message is None or target_positions is None:
        return None
    if len(target_positions) != len(JOINT_NAMES):
        return None
    indexes = {name: index for index, name in enumerate(message.name)}
    if not all(
        name in indexes and indexes[name] < len(message.position)
        for name in JOINT_NAMES
    ):
        return None
    return {
        name: target - float(message.position[indexes[name]])
        for name, target in zip(JOINT_NAMES, target_positions)
    }


def cartesian_attempt_can_retry(attempt: int) -> bool:
    return attempt < STIR_CARTESIAN_MAX_ATTEMPTS


def ordered_planning_joint_state(message: JointState) -> JointState:
    """Copy the five arm joints into deterministic MoveIt group order."""
    indexes = {name: index for index, name in enumerate(message.name)}
    result = JointState()
    result.header = message.header
    result.name = list(JOINT_NAMES)
    result.position = [float(message.position[indexes[name]]) for name in JOINT_NAMES]
    if all(indexes[name] < len(message.velocity) for name in JOINT_NAMES):
        result.velocity = [
            float(message.velocity[indexes[name]]) for name in JOINT_NAMES
        ]
    return result


def ordered_joint_positions(message: JointState) -> tuple[float, ...]:
    """Extract the five arm positions from an IK result in planning order."""
    indexes = {name: index for index, name in enumerate(message.name)}
    missing = [name for name in JOINT_NAMES if name not in indexes]
    if missing:
        raise ValueError(f"IK solution missing joints: {missing}")
    return tuple(float(message.position[indexes[name]]) for name in JOINT_NAMES)


@dataclass
class _PendingEffect:
    effect: Effect
    deadline: float


class SystemStateManager(Node):
    """ROS 2 adapter that executes state-machine effects against hardware."""

    def __init__(self) -> None:
        super().__init__("system_state_manager")
        self.declare_parameter("poses_file", "")
        self.declare_parameter("allow_uncalibrated", False)
        self.declare_parameter("joystick_timeout_sec", 3.0)
        self.declare_parameter("dependency_timeout_sec", 30.0)
        self.declare_parameter("calibration_settle_sec", 0.25)

        poses_file = str(self.get_parameter("poses_file").value).strip()
        if not poses_file:
            try:
                from ament_index_python.packages import get_package_share_directory

                poses_file = str(
                    Path(get_package_share_directory("remibot_bringup"))
                    / "config"
                    / "poses.yaml"
                )
            except Exception as exc:
                raise PoseConfigurationError(
                    "poses_file is empty and remibot_bringup cannot be resolved"
                ) from exc
        allow_uncalibrated = bool(self.get_parameter("allow_uncalibrated").value)
        self.pose_config = load_pose_configuration(
            poses_file,
            allow_uncalibrated=allow_uncalibrated,
        )
        self.machine = DemoStateMachine(
            safe_lifting_available=(
                self.pose_config.safe_lifting_calibrated or allow_uncalibrated
            )
        )
        self._dependency_timeout_sec = float(
            self.get_parameter("dependency_timeout_sec").value
        )
        self._calibration_settle_sec = float(
            self.get_parameter("calibration_settle_sec").value
        )
        self._joy_mapper = JoystickEdgeMapper()
        self._transition_replay_cache = TransitionReplayCache()
        self._transition_debouncer = TransitionDebouncer()
        self._joy_heartbeat = JoystickHeartbeat(
            float(self.get_parameter("joystick_timeout_sec").value)
        )
        self._joint_state: Optional[JointState] = None
        self._joint_state_received_at: Optional[float] = None
        self._joint_state_sequence = 0
        self._manual_target_positions: Optional[tuple[float, ...]] = None
        self._last_manual_feedback_warning_at = float("-inf")
        self._over_pot_arrival_joint_sequence = -1
        self._lift_state: Optional[dict[str, Any]] = None
        self._motors_ready = False
        self._pending_effects: list[_PendingEffect] = []
        self._active_move_goal = None
        self._move_cancel_in_flight = False
        self._active_stir_goal = None
        self._cartesian_request_in_flight = False
        self._stir_phase = ""
        self._stir_start_ready = False
        self._stir_ik_in_flight = False
        self._stir_start_goal_in_flight = False
        self._stir_start_timer = None
        self._stir_feedback_timer = None
        self._stir_feedback_deadline = 0.0
        self._inter_rotation_waiting = False
        self._inter_rotation_feedback_sequence = -1
        self._inter_rotation_deadline = 0.0
        self._stir_rotation_end_positions: Optional[tuple[float, ...]] = None
        self._stir_cartesian_attempt = 0
        self._stir_cartesian_direction = "CW"
        self._stir_request_joint_sequence = -1
        self._stir_retry_timer = None
        self._calibration_timer = None

        transient_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.state_pub = self.create_publisher(
            String, "/remibot/system_state", transient_qos
        )
        # A standard String command/result pair keeps the ament_python package
        # free of fake parameter-service semantics. Request JSON fields are:
        # request_id, transition, and optional direction.
        self.transition_sub = self.create_subscription(
            String,
            "/remibot/transition_cmd",
            self._on_transition_command,
            10,
        )
        self.transition_result_pub = self.create_publisher(
            String, "/remibot/transition_result", 10
        )
        self.lift_goto_pub = self.create_publisher(Int32, "/lift/goto_cmd", 10)
        self.manual_target_pub = self.create_publisher(
            JointState, "/arm/joint_targets", 10
        )

        self.joint_state_sub = self.create_subscription(
            JointState, "/joint_states", self._on_joint_state, 10
        )
        self.motors_ready_sub = self.create_subscription(
            Bool, "/arm/motors_ready", self._on_motors_ready, transient_qos
        )
        self.joy_sub = self.create_subscription(Joy, "/joy", self._on_joy, 10)
        self.lift_state_sub = self.create_subscription(
            String, "/lift/state", self._on_lift_state, 10
        )
        self.lift_event_sub = self.create_subscription(
            String, "/lift/events", self._on_lift_event, 10
        )

        self.move_client = ActionClient(self, MoveGroup, "/move_action")
        self.trajectory_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/arm_controller/follow_joint_trajectory",
        )
        self.cartesian_client = self.create_client(
            GetCartesianPath, "/compute_cartesian_path"
        )
        self.ik_client = self.create_client(GetPositionIK, "/compute_ik")
        self.lift_home_client = self.create_client(Trigger, "/lift/home")
        self.lift_stop_client = self.create_client(Trigger, "/lift/stop")
        self.lift_trust_up_client = self.create_client(Trigger, "/lift/trust_up")

        self.heartbeat_timer = self.create_timer(0.1, self._check_joy_heartbeat)
        self.effect_retry_timer = self.create_timer(0.25, self._retry_pending_effects)
        self.state_republish_timer = self.create_timer(0.5, self._publish_state)
        self._publish_state()
        self.get_logger().info(
            "System state manager started; transition interface is "
            "/remibot/transition_cmd -> /remibot/transition_result"
        )

    def _publish_state(self) -> None:
        payload = self.machine.snapshot()
        payload["stir_phase"] = self._stir_phase
        # Preserve the exact public field requested by the design prompt.
        payload["estop"] = payload.pop("estop_latched")
        message = String()
        message.data = json.dumps(payload, separators=(",", ":"), sort_keys=True)
        self.state_pub.publish(message)

    def _apply_result(self, result: TransitionResult, *, internal: bool = False) -> None:
        log = self.get_logger().info if result.accepted else self.get_logger().warning
        if not internal or result.accepted:
            log(result.reason)
        if result.accepted:
            self._publish_state()
            for effect in result.effects:
                if not self._execute_effect(effect):
                    self._defer_effect(effect)

    def _on_transition_command(self, message: String) -> None:
        request_id = ""
        direction = "CW"
        replayed = False
        try:
            decoded = json.loads(message.data)
            if isinstance(decoded, str):
                target = decoded
            elif isinstance(decoded, dict):
                target = decoded.get("transition", decoded.get("target", ""))
                request_id = str(decoded.get("request_id", ""))
                direction = str(decoded.get("direction", "CW"))
            else:
                raise ValueError("command JSON must be a string or object")
            if not isinstance(target, str) or not target.strip():
                raise ValueError("transition is required")
            normalized_target = target.strip().upper()
            normalized_direction = direction.strip().upper()
            fingerprint = (normalized_target, normalized_direction)
            cached = self._transition_replay_cache.lookup(request_id, fingerprint)
            if cached is not None:
                result = cached
                replayed = True
            else:
                if not self._transition_debouncer.accept(
                    fingerprint,
                    time.monotonic(),
                ):
                    result = TransitionResult(
                        False,
                        "duplicate transition suppressed by 250 ms debounce",
                    )
                else:
                    result = self.machine.request_transition(
                        normalized_target,
                        stir_direction=normalized_direction,
                    )
                self._transition_replay_cache.remember(
                    request_id,
                    fingerprint,
                    result,
                )
        except (json.JSONDecodeError, ValueError) as exc:
            result = TransitionResult(False, f"invalid transition command: {exc}")
        if replayed:
            self.get_logger().info(
                f"Replaying cached transition result for request_id={request_id}"
            )
        else:
            self._apply_result(result)
        reply = String()
        reply.data = json.dumps(
            {
                "request_id": request_id,
                "accepted": result.accepted,
                "reason": result.reason,
            },
            separators=(",", ":"),
            sort_keys=True,
        )
        self.transition_result_pub.publish(reply)

    def _on_joint_state(self, message: JointState) -> None:
        self._joint_state = message
        self._joint_state_received_at = time.monotonic()
        self._joint_state_sequence += 1

    def _on_motors_ready(self, message: Bool) -> None:
        self._motors_ready = bool(message.data)
        self._apply_result(self.machine.on_motors_ready(self._motors_ready), internal=True)

    def _on_joy(self, message: Joy) -> None:
        self._joy_heartbeat.observe(time.monotonic())
        command, dpad = self._joy_mapper.map(
            message.axes,
            message.buttons,
            self.machine.snapshot(),
        )
        if dpad is not None:
            self.get_logger().debug(
                f"D-pad {dpad} ignored: tool docking is deferred to Iteration 3b-full"
            )
        if command is None:
            self._publish_manual_joystick_target(message.axes)
            return
        debounce_target = (
            command.target
            if command.kind == "TRANSITION"
            else command.kind
        )
        if not self._transition_debouncer.accept(
            (debounce_target, command.stir_direction),
            time.monotonic(),
        ):
            self.get_logger().debug(
                f"Suppressed duplicate joystick command: {debounce_target}"
            )
            return
        if command.kind == "ESTOP":
            result = self.machine.request_estop("joystick Options button")
        elif command.kind == "TOGGLE_MODE":
            result = self.machine.toggle_mode()
        else:
            result = self.machine.request_transition(
                command.target,
                stir_direction=command.stir_direction,
            )
        self._apply_result(result)

    def _publish_manual_joystick_target(self, axes: Sequence[float]) -> None:
        if (
            self.machine.mode != "MANUAL"
            or self.machine.layer2_state != "READY"
            or self.machine.layer3_state not in MODE_TOGGLE_READY_LAYER3_STATES
            or self._active_move_goal is not None
        ):
            return
        now = time.monotonic()
        if not joint_state_is_complete_and_fresh(
            self._joint_state, self._joint_state_received_at, now
        ):
            if now - self._last_manual_feedback_warning_at >= 1.0:
                self.get_logger().warning(
                    "Manual joystick command suppressed: complete fresh "
                    "/joint_states feedback is unavailable"
                )
                self._last_manual_feedback_warning_at = now
            return
        if self._manual_target_positions is None:
            self._manual_target_positions = tuple(
                ordered_planning_joint_state(self._joint_state).position
            )
        target, active = manual_joint_target_from_axes(
            self._manual_target_positions, axes
        )
        if not active:
            return
        self._manual_target_positions = target
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(JOINT_NAMES)
        message.position = list(target)
        message.velocity = [0.0] * len(JOINT_NAMES)
        self.manual_target_pub.publish(message)

    def _check_joy_heartbeat(self) -> None:
        if self._joy_heartbeat.expired(time.monotonic(), self.machine.layer2_state):
            self._apply_result(
                self.machine.request_estop("joystick heartbeat timeout (no /joy for >3.0s)"),
                internal=True,
            )

    def _on_lift_state(self, message: String) -> None:
        try:
            decoded = json.loads(message.data)
            if not isinstance(decoded, dict):
                raise ValueError("state is not an object")
            required = {"homed", "position", "limit_triggered", "moving", "target"}
            missing = sorted(required - decoded.keys())
            if missing:
                raise ValueError(f"missing fields: {', '.join(missing)}")
            for key in ("homed", "limit_triggered", "moving"):
                if not isinstance(decoded[key], bool):
                    raise ValueError(f"{key} must be boolean")
            for key in ("position", "target"):
                if isinstance(decoded[key], bool) or not isinstance(decoded[key], int):
                    raise ValueError(f"{key} must be an integer")
            self._lift_state = {
                "homed": decoded["homed"],
                "position": decoded["position"],
                "limit_triggered": decoded["limit_triggered"],
                "moving": decoded["moving"],
                "target": decoded["target"],
            }
        except (json.JSONDecodeError, TypeError, ValueError) as exc:
            self.get_logger().warning(f"Ignoring malformed /lift/state: {exc}")

    def _on_lift_event(self, message: String) -> None:
        fields = message.data.strip().split()
        if fields and fields[0].upper() == "EVENT":
            fields = fields[1:]
        if not fields:
            self.get_logger().warning("Ignoring empty /lift/events message")
            return
        value: Optional[int] = None
        if len(fields) > 1:
            try:
                value = int(fields[1])
            except ValueError:
                self.get_logger().warning(f"Ignoring malformed lift event: {message.data!r}")
                return
        self._apply_result(
            self.machine.on_lift_event(fields[0], value),
            internal=True,
        )

    def _execute_effect(self, effect: Effect) -> bool:
        if effect.name == "START_CALIBRATION":
            if self._calibration_timer is not None:
                self._calibration_timer.cancel()
            self._calibration_timer = self.create_timer(
                self._calibration_settle_sec,
                self._finish_calibration_once,
            )
            return True
        if effect.name == "CHECK_LIFT_STATE":
            if self._lift_state is None:
                return False
            at_bottom = lift_state_is_trusted_bottom(self._lift_state)
            self._apply_result(self.machine.on_lift_state_checked(at_bottom), internal=True)
            return True
        if effect.name == "MOVE_JOINT_POSE":
            pose_key = str(effect.data["pose"])
            return self._send_joint_pose_goal(pose_key)
        if effect.name == "ENTER_MANUAL_CONTROL":
            if self.machine.mode != "MANUAL":
                return True
            self._manual_target_positions = None
            if self.machine.layer2_state != "READY":
                return True
            if not joint_state_is_complete_and_fresh(
                self._joint_state,
                self._joint_state_received_at,
                time.monotonic(),
            ):
                return False
            self._manual_target_positions = tuple(
                ordered_planning_joint_state(self._joint_state).position
            )
            self.get_logger().info(
                "Manual joystick control seeded from fresh real joint feedback"
            )
            return True
        if effect.name == "EXIT_MANUAL_CONTROL":
            self._manual_target_positions = None
            return True
        if effect.name == "LIFT_HOME":
            return self._call_lift_trigger(self.lift_home_client, "HOME")
        if effect.name == "LIFT_TRUST_UP":
            return self._call_lift_trigger(self.lift_trust_up_client, "TRUST_UP")
        if effect.name in {"LIFT_GOTO_UP", "LIFT_GOTO_DOWN"}:
            if self._lift_state is None or not bool(self._lift_state.get("homed", False)):
                return False
            target = (
                self.pose_config.lift_up_position
                if effect.name == "LIFT_GOTO_UP"
                else self.pose_config.lift_down_position
            )
            message = Int32()
            message.data = target
            self.lift_goto_pub.publish(message)
            self.get_logger().info(f"Published lift target {target} to /lift/goto_cmd")
            return True
        if effect.name == "START_STIR_ROTATION":
            return self._start_stir_rotation(str(effect.data.get("direction", "CW")))
        if effect.name == "STOP_ALL":
            self._pending_effects.clear()
            self._manual_target_positions = None
            self._cancel_stir_retry_timer()
            self._cancel_stir_start_timer()
            self._cancel_stir_feedback_timer()
            self._stir_ik_in_flight = False
            self._stir_start_goal_in_flight = False
            self._stir_start_ready = False
            self._clear_inter_rotation_wait()
            self._cartesian_request_in_flight = False
            self._request_active_move_cancel("ESTOP")
            # A stirring FollowJointTrajectory rotation is intentionally not
            # cancelled mid-circle; ESTOP prevents the next rotation instead.
            if self.lift_stop_client.service_is_ready():
                self.lift_stop_client.call_async(Trigger.Request())
            else:
                self.get_logger().error("/lift/stop unavailable while entering ESTOP")
            return True
        if effect.name == "RECHECK_MOTORS":
            if self._motors_ready:
                self._apply_result(self.machine.on_motors_ready(True), internal=True)
            return True
        self.get_logger().error(f"Unknown state-machine effect: {effect.name}")
        return True

    def _defer_effect(self, effect: Effect) -> None:
        if any(
            pending.effect.name == effect.name
            and dict(pending.effect.data) == dict(effect.data)
            for pending in self._pending_effects
        ):
            return
        self._pending_effects.append(
            _PendingEffect(effect, time.monotonic() + self._dependency_timeout_sec)
        )
        self.get_logger().warning(
            f"Dependency not ready for {effect.name}; retrying for "
            f"{self._dependency_timeout_sec:.1f}s"
        )

    def _retry_pending_effects(self) -> None:
        if not self._pending_effects:
            return
        now = time.monotonic()
        pending_items = self._pending_effects
        self._pending_effects = []
        for pending in pending_items:
            if self.machine.layer2_state == "EMERGENCY_STOP":
                return
            if now > pending.deadline:
                self._apply_result(
                    self.machine.request_estop(
                        f"dependency timeout while executing {pending.effect.name}"
                    ),
                    internal=True,
                )
                return
            if not self._execute_effect(pending.effect):
                self._pending_effects.append(pending)

    def _finish_calibration_once(self) -> None:
        if self._calibration_timer is not None:
            self._calibration_timer.cancel()
            self._calibration_timer = None
        # motor_init publishes motors_ready only after encoder initialization;
        # CALIBRATING records the operator acknowledgement of that completed work.
        self._apply_result(
            self.machine.on_calibration_complete(self._motors_ready),
            internal=True,
        )

    def _call_lift_trigger(self, client, label: str) -> bool:
        if not client.service_is_ready():
            return False
        future = client.call_async(Trigger.Request())
        future.add_done_callback(
            lambda done, purpose=label: self._on_lift_trigger_done(done, purpose)
        )
        return True

    def _on_lift_trigger_done(self, future, purpose: str) -> None:
        try:
            response = future.result()
            if response.success:
                self.get_logger().info(f"Lift {purpose} accepted: {response.message}")
                return
            reason = response.message or "driver rejected request"
        except Exception as exc:
            reason = str(exc)
        self._apply_result(
            self.machine.request_estop(f"lift {purpose} failed: {reason}"),
            internal=True,
        )

    def _send_joint_pose_goal(self, pose_key: str) -> bool:
        if not self.move_client.server_is_ready() or self._active_move_goal is not None:
            return False
        positions = self.pose_config.poses.get(pose_key)
        if positions is None:
            self._apply_result(
                self.machine.request_estop(f"unknown configured pose: {pose_key}"),
                internal=True,
            )
            return True

        request = MotionPlanRequest()
        request.group_name = "arm"
        request.num_planning_attempts = 10
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = 0.5
        request.max_acceleration_scaling_factor = 0.5
        constraints = Constraints()
        for name, position in zip(JOINT_NAMES, positions):
            constraint = JointConstraint()
            constraint.joint_name = name
            constraint.position = float(position)
            constraint.tolerance_above = 0.01
            constraint.tolerance_below = 0.01
            constraint.weight = 1.0
            constraints.joint_constraints.append(constraint)
        request.goal_constraints = [constraints]
        goal = MoveGroup.Goal()
        goal.request = request
        future = self.move_client.send_goal_async(goal)
        future.add_done_callback(self._on_move_goal_response)
        self.get_logger().info(
            f"Sent MoveIt joint goal {pose_key}: {[round(v, 4) for v in positions]}"
        )
        return True

    def _on_move_goal_response(self, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            self._finish_arm_motion(False, f"MoveIt goal error: {exc}")
            return
        if not goal_handle.accepted:
            self._finish_arm_motion(False, "MoveIt rejected joint goal")
            return
        if self.machine.layer2_state == "EMERGENCY_STOP":
            self._active_move_goal = goal_handle
            goal_handle.get_result_async().add_done_callback(self._on_move_goal_result)
            self._request_active_move_cancel("goal accepted after ESTOP")
            return
        self._active_move_goal = goal_handle
        goal_handle.get_result_async().add_done_callback(self._on_move_goal_result)

    def _on_move_goal_result(self, future) -> None:
        try:
            wrapped = future.result()
            error_code = int(wrapped.result.error_code.val)
            success = error_code == 1
            detail = f"MoveIt error_code={error_code}"
        except Exception as exc:
            success = False
            detail = f"MoveIt result error: {exc}"
        self._active_move_goal = None
        self._move_cancel_in_flight = False
        self._finish_arm_motion(success, detail)

    def _finish_arm_motion(self, success: bool, detail: str) -> None:
        if not success:
            self.get_logger().error(detail)
        previous_layer3 = self.machine.layer3_state
        result = self.machine.on_arm_motion_complete(success)
        if (
            success
            and result.accepted
            and previous_layer3 != "OVER_POT"
            and self.machine.layer3_state == "OVER_POT"
        ):
            self._over_pot_arrival_joint_sequence = self._joint_state_sequence
            self._stir_start_ready = False
            self._set_stir_phase("")
        self._apply_result(result, internal=True)

    @staticmethod
    def _make_stir_pose(angle: float) -> Pose:
        pose = Pose()
        pose.position.x = STIR_CENTER[0] + STIR_RADIUS * math.cos(angle)
        pose.position.y = STIR_CENTER[1] + STIR_RADIUS * math.sin(angle)
        pose.position.z = STIR_CENTER[2]
        (
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        ) = STIR_ORIENTATION
        return pose

    def _set_stir_phase(self, phase: str) -> None:
        if phase == self._stir_phase:
            return
        self._stir_phase = phase
        self.get_logger().info(f"Stir phase: {phase or 'IDLE'}")
        self._publish_state()

    def _cancel_stir_start_timer(self) -> None:
        if self._stir_start_timer is not None:
            self._stir_start_timer.cancel()
            self._stir_start_timer = None

    def _cancel_stir_feedback_timer(self) -> None:
        if self._stir_feedback_timer is not None:
            self._stir_feedback_timer.cancel()
            self._stir_feedback_timer = None

    def _arm_stir_start_timeout(self, timeout_sec: float, stage: str) -> None:
        self._cancel_stir_start_timer()
        self._stir_start_timer = self.create_timer(
            timeout_sec,
            lambda: self._on_stir_start_timeout(stage),
        )

    def _on_stir_start_timeout(self, stage: str) -> None:
        self._cancel_stir_start_timer()
        if self.machine.layer3_state != "STIRRING":
            return
        if stage == "IK" and not self._stir_ik_in_flight:
            return
        if stage == "MOVE" and not self._stir_start_goal_in_flight:
            return
        self._stir_ik_in_flight = False
        self._stir_start_goal_in_flight = False
        self._request_active_move_cancel(f"stir-start {stage.lower()} timeout")
        self._fail_stir_start(f"{stage.lower()} timeout")

    def _request_active_move_cancel(self, context: str) -> bool:
        if self._active_move_goal is None or self._move_cancel_in_flight:
            return False
        self._move_cancel_in_flight = True
        self.get_logger().warning(f"Cancelling active MoveGroup goal: {context}")
        self._active_move_goal.cancel_goal_async().add_done_callback(
            lambda future: self._on_active_move_cancel_response(future, context)
        )
        return True

    def _on_active_move_cancel_response(self, future, context: str) -> None:
        self._move_cancel_in_flight = False
        try:
            response = future.result()
            accepted = bool(response.goals_canceling)
        except Exception as exc:
            self.get_logger().error(
                f"MoveGroup cancel response error ({context}): {exc}"
            )
            return
        if accepted:
            self.get_logger().warning(f"MoveGroup cancel accepted: {context}")
        else:
            self.get_logger().error(f"MoveGroup cancel rejected: {context}")

    def _fail_stir_start(self, reason: str) -> None:
        self._cancel_stir_start_timer()
        self._cancel_stir_feedback_timer()
        self._stir_ik_in_flight = False
        self._stir_start_goal_in_flight = False
        self._stir_start_ready = False
        self._set_stir_phase("STIR_START_FAILED")
        self.get_logger().error(f"Failed to reach stirring start pose: {reason}")
        self._finish_stir_rotation(False)

    def _start_stir_rotation(self, direction: str) -> bool:
        if self._inter_rotation_waiting:
            stop_result = self.machine.complete_stir_boundary_if_stop_requested()
            if stop_result is not None:
                self._clear_inter_rotation_wait()
                self._stir_start_ready = False
                self._apply_result(stop_result, internal=True)
                self._set_stir_phase("")
                return True
            now = time.monotonic()
            if not inter_rotation_feedback_ready(
                self._joint_state,
                self._joint_state_received_at,
                now,
                self._joint_state_sequence,
                self._inter_rotation_feedback_sequence,
            ):
                if now >= self._inter_rotation_deadline:
                    self._clear_inter_rotation_wait()
                    self._stir_start_ready = False
                    self.get_logger().warning(
                        "No fresh complete joint feedback within 2.0s; "
                        "falling back to IK/MoveGroup realignment"
                    )
                else:
                    self._set_stir_phase("WAITING_FOR_ROTATION_FEEDBACK")
                    return False
            else:
                self._log_stir_endpoint_tracking_error()
                self._clear_inter_rotation_wait()
        if (
            not self.cartesian_client.service_is_ready()
            or not self.trajectory_client.server_is_ready()
            or self._active_stir_goal is not None
            or self._cartesian_request_in_flight
        ):
            return False
        if not self._joint_state_ready_after(
            self._over_pot_arrival_joint_sequence
        ):
            return False
        self._stir_cartesian_attempt = 0
        self._stir_cartesian_direction = direction
        if not self._stir_start_ready:
            if (
                not self.ik_client.service_is_ready()
                or not self.move_client.server_is_ready()
                or self._active_move_goal is not None
            ):
                self._set_stir_phase("WAITING_FOR_STIR_START_DEPENDENCIES")
                return False
            return self._request_stir_start_ik()
        self._set_stir_phase("PLANNING_STIR_PATH")
        return self._request_stir_cartesian_path(direction)

    def _clear_inter_rotation_wait(self) -> None:
        self._inter_rotation_waiting = False
        self._inter_rotation_feedback_sequence = -1
        self._inter_rotation_deadline = 0.0

    def _log_stir_endpoint_tracking_error(self) -> None:
        errors = joint_position_errors(
            self._joint_state, self._stir_rotation_end_positions
        )
        if errors is None:
            self.get_logger().warning(
                "Could not compare stirring endpoint with real joint feedback"
            )
            return
        detail = ", ".join(
            f"{name}={error:+.4f}" for name, error in errors.items()
        )
        maximum_error = max(abs(error) for error in errors.values())
        if maximum_error > STIR_ENDPOINT_WARNING_TOLERANCE:
            self.get_logger().warning(
                "Stir endpoint tracking residual exceeds 0.03 rad "
                f"(target-actual): {detail}"
            )
        else:
            self.get_logger().info(
                f"Stir endpoint feedback captured (target-actual): {detail}"
            )

    def _request_stir_start_ik(self) -> bool:
        if self._stir_ik_in_flight or self._stir_start_goal_in_flight:
            return False
        request = GetPositionIK.Request()
        request.ik_request.group_name = "arm"
        target = PoseStamped()
        target.header.frame_id = "base_link"
        target.header.stamp = self.get_clock().now().to_msg()
        target.pose = self._make_stir_pose(0.0)
        request.ik_request.pose_stamped = target
        request.ik_request.timeout.sec = 1
        self._stir_ik_in_flight = True
        self._set_stir_phase("COMPUTING_STIR_START_IK")
        self._arm_stir_start_timeout(STIR_IK_TIMEOUT_SEC, "IK")
        self.ik_client.call_async(request).add_done_callback(
            self._on_stir_start_ik
        )
        return True

    def _on_stir_start_ik(self, future) -> None:
        if not self._stir_ik_in_flight:
            return
        self._stir_ik_in_flight = False
        self._cancel_stir_start_timer()
        if self.machine.layer3_state != "STIRRING":
            return
        try:
            response = future.result()
            if response is None or int(response.error_code.val) != 1:
                code = "none" if response is None else int(response.error_code.val)
                self._fail_stir_start(f"IK failed with error_code={code}")
                return
            positions = ordered_joint_positions(response.solution.joint_state)
        except Exception as exc:
            self._fail_stir_start(f"IK response error: {exc}")
            return
        self._send_stir_start_goal(positions)

    def _send_stir_start_goal(self, positions: Sequence[float]) -> None:
        request = MotionPlanRequest()
        request.group_name = "arm"
        request.num_planning_attempts = 10
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = 0.5
        request.max_acceleration_scaling_factor = 0.5
        constraints = Constraints()
        for name, position in zip(JOINT_NAMES, positions):
            constraint = JointConstraint()
            constraint.joint_name = name
            constraint.position = float(position)
            constraint.tolerance_above = 0.01
            constraint.tolerance_below = 0.01
            constraint.weight = 1.0
            constraints.joint_constraints.append(constraint)
        request.goal_constraints = [constraints]
        goal = MoveGroup.Goal()
        goal.request = request
        self._stir_start_goal_in_flight = True
        self._set_stir_phase("MOVING_TO_STIR_START")
        self._arm_stir_start_timeout(STIR_START_MOVE_TIMEOUT_SEC, "MOVE")
        self.move_client.send_goal_async(goal).add_done_callback(
            self._on_stir_start_goal_response
        )

    def _on_stir_start_goal_response(self, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            if self._stir_start_goal_in_flight:
                self._fail_stir_start(f"MoveGroup goal error: {exc}")
            return
        if not self._stir_start_goal_in_flight:
            if goal_handle.accepted:
                self._active_move_goal = goal_handle
                goal_handle.get_result_async().add_done_callback(
                    self._on_stir_start_goal_result
                )
                self._request_active_move_cancel("late stir-start goal")
            return
        if not goal_handle.accepted:
            self._fail_stir_start("MoveGroup rejected the stir-start goal")
            return
        self._active_move_goal = goal_handle
        goal_handle.get_result_async().add_done_callback(
            self._on_stir_start_goal_result
        )

    def _on_stir_start_goal_result(self, future) -> None:
        if not self._stir_start_goal_in_flight:
            self._active_move_goal = None
            self._move_cancel_in_flight = False
            return
        self._stir_start_goal_in_flight = False
        self._active_move_goal = None
        self._cancel_stir_start_timer()
        try:
            wrapped = future.result()
            error_code = int(wrapped.result.error_code.val)
        except Exception as exc:
            self._fail_stir_start(f"MoveGroup result error: {exc}")
            return
        if error_code != 1:
            self._fail_stir_start(f"MoveGroup failed with error_code={error_code}")
            return
        self._stir_request_joint_sequence = self._joint_state_sequence
        self._stir_feedback_deadline = (
            time.monotonic() + STIR_START_FEEDBACK_TIMEOUT_SEC
        )
        self._set_stir_phase("WAITING_FOR_STIR_START_FEEDBACK")
        self._cancel_stir_feedback_timer()
        self._stir_feedback_timer = self.create_timer(
            0.05,
            self._wait_for_stir_start_feedback,
        )

    def _wait_for_stir_start_feedback(self) -> None:
        if self.machine.layer3_state != "STIRRING":
            self._cancel_stir_feedback_timer()
            return
        if self._joint_state_ready_after(self._stir_request_joint_sequence):
            self._cancel_stir_feedback_timer()
            self._stir_start_ready = True
            self._set_stir_phase("PLANNING_STIR_PATH")
            if not self._request_stir_cartesian_path(
                self._stir_cartesian_direction
            ):
                self._fail_stir_start("fresh feedback could not seed Cartesian path")
            return
        if time.monotonic() >= self._stir_feedback_deadline:
            self._fail_stir_start("fresh joint feedback timeout")

    def _joint_state_ready_after(self, minimum_sequence: int) -> bool:
        return joint_state_is_newer_complete_and_fresh(
            self._joint_state,
            self._joint_state_received_at,
            time.monotonic(),
            self._joint_state_sequence,
            minimum_sequence,
        )

    def _request_stir_cartesian_path(self, direction: str) -> bool:
        if not self._joint_state_ready_after(self._stir_request_joint_sequence):
            return False
        self._set_stir_phase("PLANNING_STIR_PATH")
        start_joint_state = ordered_planning_joint_state(self._joint_state)

        sign = -1.0 if direction == "CW" else 1.0
        request = GetCartesianPath.Request()
        request.header.frame_id = "base_link"
        request.header.stamp = self.get_clock().now().to_msg()
        request.group_name = "arm"
        request.link_name = "link5"
        request.waypoints = [
            self._make_stir_pose(sign * 2.0 * math.pi * index / STIR_STEPS)
            for index in range(STIR_STEPS + 1)
        ]
        request.max_step = STIR_EEF_STEP
        request.jump_threshold = 0.0
        request.avoid_collisions = True
        request.start_state.joint_state = start_joint_state
        request.start_state.is_diff = False
        self._stir_cartesian_attempt += 1
        self._stir_request_joint_sequence = self._joint_state_sequence
        self._cartesian_request_in_flight = True
        self.cartesian_client.call_async(request).add_done_callback(
            self._on_cartesian_path
        )
        return True

    def _on_cartesian_path(self, future) -> None:
        self._cartesian_request_in_flight = False
        if self.machine.layer3_state != "STIRRING":
            return
        try:
            response = future.result()
        except Exception as exc:
            self._retry_or_fail_cartesian(f"service error: {exc}")
            return
        if response is None or float(response.fraction) < 0.9:
            fraction = 0.0 if response is None else float(response.fraction)
            self._retry_or_fail_cartesian(
                f"path only {fraction * 100.0:.1f}% complete"
            )
            return
        trajectory = response.solution.joint_trajectory
        if not trajectory.points:
            self._retry_or_fail_cartesian("trajectory contains no points")
            return
        indexes = {name: index for index, name in enumerate(trajectory.joint_names)}
        final_positions = trajectory.points[-1].positions
        if not all(
            name in indexes and indexes[name] < len(final_positions)
            for name in JOINT_NAMES
        ):
            self._retry_or_fail_cartesian(
                "trajectory endpoint does not contain all five arm joints"
            )
            return
        self._stir_rotation_end_positions = tuple(
            float(final_positions[indexes[name]]) for name in JOINT_NAMES
        )
        self._scale_trajectory_duration(trajectory, STIR_ROTATION_DURATION_SEC)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        self._set_stir_phase("EXECUTING_STIR_ROTATION")
        self.trajectory_client.send_goal_async(goal).add_done_callback(
            self._on_stir_goal_response
        )

    def _retry_or_fail_cartesian(self, reason: str) -> None:
        if not cartesian_attempt_can_retry(self._stir_cartesian_attempt):
            self.get_logger().error(
                f"Cartesian stirring failed after {self._stir_cartesian_attempt} "
                f"attempts: {reason}"
            )
            self._finish_stir_rotation(False)
            return
        self.get_logger().warning(
            f"Cartesian stirring attempt {self._stir_cartesian_attempt} failed "
            f"({reason}); retrying once after "
            f"{STIR_CARTESIAN_RETRY_DELAY_SEC:.1f}s"
        )
        self._set_stir_phase("WAITING_FOR_CARTESIAN_RETRY")
        self._cancel_stir_retry_timer()
        self._stir_retry_timer = self.create_timer(
            STIR_CARTESIAN_RETRY_DELAY_SEC,
            self._retry_stir_cartesian_once,
        )

    def _retry_stir_cartesian_once(self) -> None:
        self._cancel_stir_retry_timer()
        if self.machine.layer3_state != "STIRRING":
            return
        if not self._request_stir_cartesian_path(self._stir_cartesian_direction):
            self.get_logger().error(
                "Cartesian stirring retry has no newer complete joint state"
            )
            self._finish_stir_rotation(False)

    def _cancel_stir_retry_timer(self) -> None:
        if self._stir_retry_timer is not None:
            self._stir_retry_timer.cancel()
            self._stir_retry_timer = None

    @staticmethod
    def _scale_trajectory_duration(trajectory, target_duration_sec: float) -> None:
        if not trajectory.points:
            return
        last = trajectory.points[-1].time_from_start
        original_ns = int(last.sec) * 1_000_000_000 + int(last.nanosec)
        target_ns = max(1, int(target_duration_sec * 1_000_000_000))
        if original_ns <= 0:
            denominator = max(1, len(trajectory.points) - 1)
            for index, point in enumerate(trajectory.points):
                scaled_ns = target_ns * index // denominator
                point.time_from_start.sec = scaled_ns // 1_000_000_000
                point.time_from_start.nanosec = scaled_ns % 1_000_000_000
            return
        for point in trajectory.points:
            duration = point.time_from_start
            current_ns = int(duration.sec) * 1_000_000_000 + int(duration.nanosec)
            scaled_ns = current_ns * target_ns // original_ns
            duration.sec = scaled_ns // 1_000_000_000
            duration.nanosec = scaled_ns % 1_000_000_000

    def _on_stir_goal_response(self, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(f"Stir trajectory goal error: {exc}")
            self._finish_stir_rotation(False)
            return
        if not goal_handle.accepted:
            self.get_logger().error("Stir trajectory controller rejected the rotation")
            self._finish_stir_rotation(False)
            return
        self._active_stir_goal = goal_handle
        goal_handle.get_result_async().add_done_callback(self._on_stir_goal_result)

    def _on_stir_goal_result(self, future) -> None:
        try:
            wrapped = future.result()
            error_code = int(wrapped.result.error_code)
            success = error_code == FollowJointTrajectory.Result.SUCCESSFUL
        except Exception as exc:
            self.get_logger().error(f"Stir trajectory result error: {exc}")
            success = False
        self._active_stir_goal = None
        self._finish_stir_rotation(success)

    def _finish_stir_rotation(self, success: bool) -> None:
        self._cancel_stir_retry_timer()
        self._cartesian_request_in_flight = False
        result = self.machine.on_stir_rotation_complete(success)
        continues_stirring = (
            success
            and self.machine.layer3_state == "STIRRING"
            and any(effect.name == "START_STIR_ROTATION" for effect in result.effects)
        )
        if continues_stirring:
            # Match the hardware-proven legacy loop: the next circle may plan
            # from the first complete, fresh post-completion feedback sample.
            # Tracking residuals are observable, but do not impose an artificial
            # fixed settle interval between otherwise valid atomic rotations.
            self._stir_start_ready = True
            self._inter_rotation_waiting = True
            self._inter_rotation_feedback_sequence = self._joint_state_sequence
            self._inter_rotation_deadline = (
                time.monotonic() + STIR_INTER_ROTATION_FEEDBACK_TIMEOUT_SEC
            )
            self._set_stir_phase("WAITING_FOR_ROTATION_FEEDBACK")
        self._apply_result(result, internal=True)
        if self.machine.layer3_state != "STIRRING":
            self._clear_inter_rotation_wait()
            self._stir_start_ready = False
            if success:
                self._set_stir_phase("")

    def destroy_node(self) -> bool:
        if self._calibration_timer is not None:
            self._calibration_timer.cancel()
        self._cancel_stir_retry_timer()
        self._cancel_stir_start_timer()
        self._cancel_stir_feedback_timer()
        if rclpy.ok():
            if self._active_move_goal is not None:
                self._active_move_goal.cancel_goal_async()
            if self.lift_stop_client.service_is_ready():
                self.lift_stop_client.call_async(Trigger.Request())
        return super().destroy_node()


def main(args: Optional[Iterable[str]] = None) -> None:
    rclpy.init(args=args)
    node: Optional[SystemStateManager] = None
    try:
        node = SystemStateManager()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
