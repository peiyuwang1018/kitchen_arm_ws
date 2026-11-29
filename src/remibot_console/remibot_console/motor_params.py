"""Motor parameter abstraction with an injected command runner.

This module deliberately does not create a real subprocess runner. Iteration 4
starts with command construction and output parsing only; callers must inject a
runner, and the ROS2/GUI skeletons use :class:`MockMotorParamsStore`.
"""

from __future__ import annotations

import json
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Protocol, Sequence

import yaml


class MotorParamsError(RuntimeError):
    """Base error for motor-parameter operations."""


class CommandFailed(MotorParamsError):
    """Raised when an injected command runner reports failure."""


class MotorLayoutError(MotorParamsError):
    """Raised when the motor layout is invalid."""


@dataclass(frozen=True)
class CommandResult:
    returncode: int
    stdout: str
    stderr: str = ""


class CommandRunner(Protocol):
    """Minimal subprocess-like boundary used by the candletool wrapper."""

    def run(self, argv: Sequence[str]) -> CommandResult:
        """Run ``argv`` and return captured output."""


@dataclass(frozen=True)
class MotorAssignment:
    motor_id: int
    joint: str


class MotorLayout:
    """Classify fixed arm IDs and all other IDs as sandbox motors."""

    def __init__(self, assignments: Sequence[MotorAssignment]) -> None:
        if len(assignments) != 5:
            raise MotorLayoutError("arm_motors must contain exactly five entries")
        ids = [item.motor_id for item in assignments]
        joints = [item.joint for item in assignments]
        if len(set(ids)) != len(ids) or len(set(joints)) != len(joints):
            raise MotorLayoutError("arm motor IDs and joint names must be unique")
        expected_ids = [11, 12, 13, 14, 15]
        expected_joints = [f"joint{index}" for index in range(1, 6)]
        if ids != expected_ids or joints != expected_joints:
            raise MotorLayoutError(
                "strict arm layout must map IDs 11-15 to joint1-joint5 in order"
            )
        self._assignments = tuple(assignments)
        self._by_id = {item.motor_id: item for item in assignments}
        self._by_joint = {item.joint: item for item in assignments}

    @classmethod
    def from_yaml(cls, path: str | Path) -> "MotorLayout":
        source = Path(path)
        try:
            document = yaml.safe_load(source.read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError) as exc:
            raise MotorLayoutError(f"cannot read motor layout {source}: {exc}") from exc
        if not isinstance(document, dict) or document.get("schema_version") != 1:
            raise MotorLayoutError("motor layout requires schema_version: 1")
        if document.get("unknown_motor_role") != "test":
            raise MotorLayoutError("unknown_motor_role must be 'test'")
        raw_assignments = document.get("arm_motors")
        if not isinstance(raw_assignments, list):
            raise MotorLayoutError("arm_motors must be a list")
        try:
            assignments = [
                MotorAssignment(int(item["id"]), str(item["joint"]))
                for item in raw_assignments
            ]
        except (KeyError, TypeError, ValueError) as exc:
            raise MotorLayoutError(f"invalid arm_motors entry: {exc}") from exc
        return cls(assignments)

    @property
    def assignments(self) -> tuple[MotorAssignment, ...]:
        return self._assignments

    @property
    def arm_ids(self) -> frozenset[int]:
        return frozenset(self._by_id)

    def is_arm_motor(self, motor_id: int) -> bool:
        return int(motor_id) in self._by_id

    def role_for(self, motor_id: int) -> str:
        return "arm" if self.is_arm_motor(motor_id) else "test"

    def motor_id_for_joint(self, joint: str) -> int:
        try:
            return self._by_joint[joint].motor_id
        except KeyError as exc:
            raise MotorLayoutError(f"unknown arm joint: {joint}") from exc

    def joint_for_motor_id(self, motor_id: int) -> str | None:
        assignment = self._by_id.get(int(motor_id))
        return assignment.joint if assignment else None


class CandletoolMotorParams:
    """Build candletool commands and parse output through an injected runner.

    There is intentionally no default runner and no use of ``subprocess`` in
    this iteration. Production hardware execution must be added and reviewed
    separately at the hardware integration site.
    """

    def __init__(self, runner: CommandRunner) -> None:
        if runner is None:
            raise TypeError("an explicit command runner is required")
        self._runner = runner

    def discover(self) -> dict[str, Any]:
        command = ["candletool", "md", "discover"]
        result = self._run(command)
        motors = self._parse_discover(result.stdout)
        return {
            "operation": "discover",
            "motors": motors,
            "count": len(motors),
            "command": command,
        }

    def info(self, motor_id: int) -> dict[str, Any]:
        checked_id = _motor_id(motor_id)
        command = ["candletool", "md", "info", str(checked_id)]
        result = self._run(command)
        fields = self._parse_mapping(result.stdout)
        return {
            "operation": "info",
            "motor_id": checked_id,
            "fields": fields,
            "command": command,
        }

    def read_register(self, motor_id: int, register: str) -> dict[str, Any]:
        checked_id = _motor_id(motor_id)
        checked_register = _register_name(register)
        command = [
            "candletool",
            "md",
            "register",
            "read",
            str(checked_id),
            checked_register,
        ]
        result = self._run(command)
        value = self._parse_register_value(result.stdout, checked_register)
        return {
            "operation": "read_register",
            "motor_id": checked_id,
            "register": checked_register,
            "value": value,
            "command": command,
        }

    def write_register(
        self, motor_id: int, register: str, value: float
    ) -> dict[str, Any]:
        checked_id = _motor_id(motor_id)
        checked_register = _register_name(register)
        checked_value = float(value)
        command = [
            "candletool",
            "md",
            "register",
            "write",
            str(checked_id),
            checked_register,
            _format_number(checked_value),
        ]
        result = self._run(command)
        return {
            "operation": "write_register",
            "motor_id": checked_id,
            "register": checked_register,
            "value": checked_value,
            "acknowledged": bool(result.stdout.strip()),
            "command": command,
        }

    def _run(self, command: list[str]) -> CommandResult:
        result = self._runner.run(tuple(command))
        if result.returncode != 0:
            detail = result.stderr.strip() or result.stdout.strip() or "unknown error"
            raise CommandFailed(f"{' '.join(command)} failed: {detail}")
        return result

    @staticmethod
    def _parse_discover(output: str) -> list[dict[str, Any]]:
        parsed = _maybe_json(output)
        if isinstance(parsed, dict):
            parsed = parsed.get("motors")
        if isinstance(parsed, list):
            motors = []
            for item in parsed:
                if not isinstance(item, dict) or "id" not in item:
                    raise MotorParamsError("discover JSON entries require an id")
                normalized = dict(item)
                normalized["id"] = _motor_id(item["id"])
                motors.append(normalized)
            return sorted(motors, key=lambda item: item["id"])

        motors: list[dict[str, Any]] = []
        for line in output.splitlines():
            match = re.search(r"\bid\s*[=:]\s*(\d+)\b", line, re.IGNORECASE)
            if not match:
                continue
            motor: dict[str, Any] = {"id": _motor_id(match.group(1))}
            model = re.search(r"\bmodel\s*[=:]\s*([\w.-]+)", line, re.IGNORECASE)
            if model:
                motor["model"] = model.group(1)
            motors.append(motor)
        if output.strip() and not motors:
            raise MotorParamsError("could not parse candletool discover output")
        return sorted(motors, key=lambda item: item["id"])

    @staticmethod
    def _parse_mapping(output: str) -> dict[str, Any]:
        parsed = _maybe_json(output)
        if isinstance(parsed, dict):
            return parsed
        fields: dict[str, Any] = {}
        for line in output.splitlines():
            match = re.match(r"\s*([^:=]+?)\s*[:=]\s*(.*?)\s*$", line)
            if match:
                fields[_normalize_key(match.group(1))] = _coerce_scalar(match.group(2))
        if output.strip() and not fields:
            raise MotorParamsError("could not parse candletool info output")
        return fields

    @staticmethod
    def _parse_register_value(output: str, register: str) -> Any:
        parsed = _maybe_json(output)
        if isinstance(parsed, dict):
            if "value" in parsed:
                return parsed["value"]
            if register in parsed:
                return parsed[register]
        match = re.search(
            rf"(?:\b{re.escape(register)}\b|\bvalue\b)\s*[:=]\s*([^\s,]+)",
            output,
            re.IGNORECASE,
        )
        if not match:
            stripped = output.strip()
            if stripped and len(stripped.split()) == 1:
                return _coerce_scalar(stripped)
            raise MotorParamsError(f"could not parse register {register!r} output")
        return _coerce_scalar(match.group(1))


class MockMotorParamsStore:
    """In-memory data source shared by the mock ROS2 service and GUI."""

    def __init__(self, layout: MotorLayout) -> None:
        self.layout = layout
        self._motors: dict[int, dict[str, Any]] = {}
        for assignment in layout.assignments:
            self._motors[assignment.motor_id] = {
                "id": assignment.motor_id,
                "model": "MD80-mock",
                "joint": assignment.joint,
                "role": "arm",
                "connected": True,
            }
        for motor_id, model in ((21, "MD80-test-mock"), (42, "MD20-test-mock")):
            self._motors[motor_id] = {
                "id": motor_id,
                "model": model,
                "joint": None,
                "role": "test",
                "connected": True,
            }
        self._registers: dict[int, dict[str, float]] = {
            motor_id: {"kp": 18.0, "ki": 0.0, "kd": 0.8}
            for motor_id in self._motors
        }
        self.command_log: list[dict[str, Any]] = []

    def discover(self) -> dict[str, Any]:
        motors = [dict(self._motors[motor_id]) for motor_id in sorted(self._motors)]
        return {"source": "mock", "mock": True, "motors": motors, "count": len(motors)}

    def info(self, motor_id: int) -> dict[str, Any]:
        checked_id = self._known_id(motor_id)
        return {
            "source": "mock",
            "mock": True,
            "motor": dict(self._motors[checked_id]),
            "registers": dict(self._registers[checked_id]),
        }

    def read_register(self, motor_id: int, register: str) -> dict[str, Any]:
        checked_id = self._known_id(motor_id)
        checked_register = _register_name(register)
        registers = self._registers[checked_id]
        if checked_register not in registers:
            raise MotorParamsError(f"mock register not found: {checked_register}")
        return {
            "source": "mock",
            "mock": True,
            "motor_id": checked_id,
            "register": checked_register,
            "value": registers[checked_register],
        }

    def write_register(
        self, motor_id: int, register: str, value: float
    ) -> dict[str, Any]:
        checked_id = self._known_id(motor_id)
        checked_register = _register_name(register)
        checked_value = float(value)
        self._registers[checked_id][checked_register] = checked_value
        record = {
            "operation": "write_register",
            "motor_id": checked_id,
            "register": checked_register,
            "value": checked_value,
            "mock": True,
        }
        self.command_log.append(record)
        return dict(record)

    def send_test_command(
        self,
        motor_id: int,
        mode: str,
        value: float,
        *,
        output_enabled: bool,
    ) -> dict[str, Any]:
        checked_id = self._known_id(motor_id)
        normalized_mode = str(mode).strip().lower()
        if self.layout.is_arm_motor(checked_id):
            raise MotorParamsError("sandbox commands cannot target arm motor IDs 11-15")
        if normalized_mode not in {"angle", "velocity", "torque"}:
            raise MotorParamsError(f"unsupported sandbox command mode: {mode}")
        if not output_enabled:
            raise MotorParamsError("OUTPUT ENABLED is off")
        record = {
            "operation": "test_command",
            "motor_id": checked_id,
            "mode": normalized_mode,
            "value": float(value),
            "mock": True,
            "can_transmitted": False,
        }
        self.command_log.append(record)
        return dict(record)

    def _known_id(self, motor_id: int) -> int:
        checked_id = _motor_id(motor_id)
        if checked_id not in self._motors:
            raise MotorParamsError(f"mock motor not found: {checked_id}")
        return checked_id


def _motor_id(value: Any) -> int:
    try:
        motor_id = int(value)
    except (TypeError, ValueError) as exc:
        raise MotorParamsError(f"invalid motor id: {value!r}") from exc
    if not 1 <= motor_id <= 255:
        raise MotorParamsError(f"motor id out of range: {motor_id}")
    return motor_id


def _register_name(value: str) -> str:
    name = str(value).strip()
    if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_.-]*", name):
        raise MotorParamsError(f"invalid register name: {value!r}")
    return name


def _format_number(value: float) -> str:
    return f"{value:.12g}"


def _maybe_json(output: str) -> Any:
    stripped = output.strip()
    if not stripped or stripped[0] not in "[{":
        return None
    try:
        return json.loads(stripped)
    except json.JSONDecodeError as exc:
        raise MotorParamsError(f"invalid JSON output: {exc}") from exc


def _normalize_key(value: str) -> str:
    return re.sub(r"[^a-z0-9]+", "_", value.strip().lower()).strip("_")


def _coerce_scalar(value: str) -> Any:
    stripped = value.strip()
    if stripped.lower() in {"true", "false"}:
        return stripped.lower() == "true"
    try:
        return int(stripped, 0)
    except ValueError:
        try:
            return float(stripped)
        except ValueError:
            return stripped

