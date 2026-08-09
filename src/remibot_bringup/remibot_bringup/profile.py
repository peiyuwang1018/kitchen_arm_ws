"""Feature-flag profiles for Remibot system bringup."""

from __future__ import annotations

from copy import deepcopy
from typing import Any


PROFILE_HARDWARE = "hardware"
PROFILE_SIM = "sim"
PROFILE_LIFT_ONLY = "lift-only"
PROFILE_ARM_INSPECT = "arm-inspect"
PROFILE_UI_DEV = "ui-dev"
PROFILE_HARDWARE_LEGACY = "hardware-legacy"
PROFILE_PREVIEW = "preview"

PROFILE_FLAG_KEYS = (
    "start_moveit",
    "start_candle",
    "start_motor_init",
    "start_mapper",
    "start_trajectory_bridge",
    "start_arm_feedback_bridge",
    "start_joy_node",
    "start_joy_arm_control",
    "start_kitchen_scene",
    "start_recorder",
    "start_gui",
    "start_lift_driver",
    "start_state_manager",
    "gui_backend",
    "controller_type",
)

BOOLEAN_PROFILE_FLAGS = PROFILE_FLAG_KEYS[:-2]

HARDWARE = {
    "start_moveit": True,
    "start_candle": True,
    "start_motor_init": True,
    "start_mapper": True,
    "start_trajectory_bridge": True,
    "start_arm_feedback_bridge": True,
    "start_joy_node": True,
    "start_joy_arm_control": False,
    "start_kitchen_scene": True,
    "start_recorder": True,
    "start_gui": True,
    "start_lift_driver": True,
    "start_state_manager": True,
    "gui_backend": "ros2_state",
    "controller_type": "candle",
}

SIM = {
    "start_moveit": True,
    "start_candle": False,
    "start_motor_init": False,
    "start_mapper": False,
    "start_trajectory_bridge": False,
    "start_arm_feedback_bridge": False,
    "start_joy_node": True,
    "start_joy_arm_control": True,
    "start_kitchen_scene": True,
    "start_recorder": True,
    "start_gui": True,
    "start_lift_driver": False,
    "start_state_manager": False,
    "gui_backend": "ros2",
    "controller_type": "fake_hardware",
}

LIFT_ONLY = {
    "start_moveit": False,
    "start_candle": False,
    "start_motor_init": False,
    "start_mapper": False,
    "start_trajectory_bridge": False,
    "start_arm_feedback_bridge": False,
    "start_joy_node": True,
    "start_joy_arm_control": False,
    "start_kitchen_scene": False,
    "start_recorder": True,
    "start_gui": True,
    "start_lift_driver": False,
    "start_state_manager": False,
    "gui_backend": "ros2",
    "controller_type": "none",
}

ARM_INSPECT = {
    "start_moveit": False,
    "start_candle": True,
    "start_motor_init": True,
    "start_mapper": False,
    "start_trajectory_bridge": False,
    "start_arm_feedback_bridge": False,
    "start_joy_node": False,
    "start_joy_arm_control": False,
    "start_kitchen_scene": False,
    "start_recorder": False,
    "start_gui": True,
    "start_lift_driver": False,
    "start_state_manager": False,
    "gui_backend": "ros2",
    "controller_type": "none",
}

UI_DEV = {
    "start_moveit": False,
    "start_candle": False,
    "start_motor_init": False,
    "start_mapper": False,
    "start_trajectory_bridge": False,
    "start_arm_feedback_bridge": False,
    "start_joy_node": False,
    "start_joy_arm_control": False,
    "start_kitchen_scene": False,
    "start_recorder": False,
    "start_gui": True,
    "start_lift_driver": False,
    "start_state_manager": False,
    "gui_backend": "mock",
    "controller_type": "none",
}

HARDWARE_LEGACY = {
    "start_moveit": True,
    "start_candle": True,
    "start_motor_init": True,
    "start_mapper": True,
    "start_trajectory_bridge": True,
    "start_arm_feedback_bridge": False,
    "start_joy_node": True,
    "start_joy_arm_control": True,
    "start_kitchen_scene": True,
    "start_recorder": False,
    "start_gui": False,
    "start_lift_driver": False,
    "start_state_manager": False,
    "gui_backend": "none",
    "controller_type": "candle",
}

PREVIEW = {
    "start_moveit": True,
    "start_candle": False,
    "start_motor_init": False,
    "start_mapper": False,
    "start_trajectory_bridge": False,
    "start_arm_feedback_bridge": False,
    "start_joy_node": True,
    "start_joy_arm_control": True,
    "start_kitchen_scene": True,
    "start_recorder": True,
    "start_gui": True,
    "start_lift_driver": False,
    "start_state_manager": False,
    "gui_backend": "ros2",
    "controller_type": "mujoco",
}

PROFILES = {
    PROFILE_HARDWARE: HARDWARE,
    PROFILE_SIM: SIM,
    PROFILE_LIFT_ONLY: LIFT_ONLY,
    PROFILE_ARM_INSPECT: ARM_INSPECT,
    PROFILE_UI_DEV: UI_DEV,
    PROFILE_HARDWARE_LEGACY: HARDWARE_LEGACY,
    PROFILE_PREVIEW: PREVIEW,
}

PROFILE_NAMES = tuple(PROFILES)


def get_profile(name: str) -> dict[str, Any]:
    """Return an isolated copy of a named profile.

    Callers may apply launch-time overrides without mutating the source-of-truth
    profile constants.
    """

    try:
        profile = PROFILES[name]
    except KeyError as exc:
        available = ", ".join(PROFILE_NAMES)
        raise ValueError(f"Unknown profile {name!r}; choose one of: {available}") from exc
    return deepcopy(profile)


def validate_profiles() -> None:
    """Fail fast if a profile drifts from the required schema."""

    expected_keys = set(PROFILE_FLAG_KEYS)
    for name, profile in PROFILES.items():
        actual_keys = set(profile)
        if actual_keys != expected_keys:
            missing = sorted(expected_keys - actual_keys)
            extra = sorted(actual_keys - expected_keys)
            raise ValueError(
                f"Profile {name!r} has invalid keys; missing={missing}, extra={extra}"
            )
        for key in BOOLEAN_PROFILE_FLAGS:
            if not isinstance(profile[key], bool):
                raise TypeError(f"Profile {name!r} flag {key!r} must be bool")
        if profile["gui_backend"] not in {"ros2", "ros2_state", "mock", "none"}:
            raise ValueError(f"Profile {name!r} has invalid gui_backend")
        if profile["controller_type"] not in {
            "candle",
            "fake_hardware",
            "mujoco",
            "none",
        }:
            raise ValueError(f"Profile {name!r} has invalid controller_type")


validate_profiles()
