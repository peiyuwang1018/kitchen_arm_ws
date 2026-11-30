"""Qt-free helpers for feedback health, gravity torque display and segment notes.

Nothing here commands the arm.  The gravity model is the offline
``scripts/gravity_model.py``; the console only displays its estimate next to
the measured joint-side effort published by ``arm_feedback_bridge.py``.
"""

from __future__ import annotations

import importlib.util
import math
import os
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

import yaml

from .config import JOINTS, ROS_JOINT_NAMES

STALE_JOINT_STATE_SEC = 0.5
STATUS_TIMEOUT_SEC = 2.0
STATIC_VELOCITY_TOL = 0.02  # rad/s, same default as gravity_replay.py


@dataclass(frozen=True)
class FeedbackVerdict:
    level: str  # "ok", "info", "warn", "error", "na"
    text: str
    detail: str = ""


def _short(names: Sequence[str]) -> str:
    return ",".join(str(name).replace("joint", "J") for name in names)


def classify_feedback(
    *,
    live: bool,
    joint_state_age: Optional[float],
    health: Optional[Mapping[str, Any]],
    health_age: Optional[float],
) -> FeedbackVerdict:
    """Summarise measured-feedback health for the operator.

    ``health`` is the JSON published by arm_feedback_bridge on
    ``/arm/feedback_status``; ages are seconds since the last message.
    """

    if not live:
        return FeedbackVerdict("na", "Feedback N/A", "Mock backend: no measured feedback.")
    bridge_fresh = health is not None and health_age is not None and health_age <= STATUS_TIMEOUT_SEC
    if bridge_fresh:
        state = str(health.get("state", ""))
        if state == "missing":
            return FeedbackVerdict(
                "error",
                f"Feedback missing {_short(health.get('missing', []))}",
                "arm_feedback_bridge has not received these motors; /joint_states is withheld.",
            )
        if state == "stale":
            return FeedbackVerdict(
                "error",
                f"Feedback stale {_short(health.get('stale', []))}",
                "No CANdle frame within the stale timeout; /joint_states is withheld.",
            )
        if state == "all_zero":
            return FeedbackVerdict(
                "error",
                "Feedback all-zero",
                "Every motor reports exactly zero position, velocity and torque: "
                "the drives are probably disabled or not reporting. Do not treat this as a hold.",
            )
    if joint_state_age is None:
        return FeedbackVerdict("error", "No feedback", "No /joint_states received yet.")
    if joint_state_age > STALE_JOINT_STATE_SEC:
        return FeedbackVerdict(
            "error",
            f"Feedback stale {joint_state_age:.1f}s",
            "The last measured joint state is older than the stale timeout.",
        )
    if not bridge_fresh:
        return FeedbackVerdict(
            "info",
            "Feedback partial",
            "/joint_states is fresh but /arm/feedback_status is absent (simulation or an "
            "older bridge); missing-axis and all-zero checks are unavailable.",
        )
    effort_missing = list(health.get("effort_missing", []) or [])
    if effort_missing:
        return FeedbackVerdict(
            "info",
            f"Torque missing {_short(effort_missing)}",
            "Positions are fresh, but md_node sent no effort for these axes; "
            "their measured torque is shown as --.",
        )
    return FeedbackVerdict("ok", "Feedback OK")


# --- gravity model ------------------------------------------------------------


def gravity_script_candidates() -> list[Path]:
    candidates = []
    env = os.environ.get("REMIBOT_SCRIPTS_DIR")
    if env:
        candidates.append(Path(env).expanduser())
    here = Path(__file__).resolve()
    # Source checkout: <ws>/src/remibot_console/kitchen_qt/feedback.py
    if len(here.parents) > 3:
        candidates.append(here.parents[3] / "scripts")
    candidates.append(Path("~/kitchen_arm_ws/scripts").expanduser())
    unique = []
    for path in candidates:
        if path not in unique:
            unique.append(path)
    return unique


def load_gravity_model():
    """Return (model, description) or (None, reason)."""
    for scripts_dir in gravity_script_candidates():
        script = scripts_dir / "gravity_model.py"
        if not script.is_file():
            continue
        try:
            spec = importlib.util.spec_from_file_location("remibot_gravity_model", script)
            module = importlib.util.module_from_spec(spec)
            # dataclasses resolve their module through sys.modules.
            sys.modules[spec.name] = module
            spec.loader.exec_module(module)
            model = module.GravityModel.from_urdf()
        except Exception as exc:  # pragma: no cover - surfaced in the UI
            return None, f"gravity model failed to load from {script}: {exc}"
        info = model.describe()
        return model, (
            f"{Path(info['urdf']).name} ({info['urdf_sha256'][:12]}), "
            f"{info['total_mass_kg']:.3f} kg, g={info['gravity_m_s2']}"
        )
    return None, "scripts/gravity_model.py not found (set REMIBOT_SCRIPTS_DIR)"


@dataclass(frozen=True)
class TorqueRow:
    joint: str
    position: float
    velocity: float
    measured: Optional[float]
    model: Optional[float]

    @property
    def residual(self) -> Optional[float]:
        if self.measured is None or self.model is None:
            return None
        return self.measured - self.model


def torque_rows(joints: Mapping[str, Any], model, measured_available: bool) -> tuple[list[TorqueRow], str]:
    """Rows in GUI joint order; ``joints`` maps J1..J5 to objects with
    position/velocity/effort.  Returns (rows, model_error)."""

    model_torques: dict[str, float] = {}
    error = ""
    if model is not None:
        names = [ROS_JOINT_NAMES[j] for j in JOINTS]
        result = model.evaluate(names, [float(joints[j].position) for j in JOINTS])
        if result.valid:
            model_torques = result.torques
        else:
            error = result.reason
    rows = []
    for joint in JOINTS:
        state = joints[joint]
        rows.append(
            TorqueRow(
                joint=joint,
                position=float(state.position),
                velocity=float(state.velocity),
                measured=float(state.effort) if measured_available and math.isfinite(float(state.effort)) else None,
                model=model_torques.get(ROS_JOINT_NAMES[joint]),
            )
        )
    return rows, error


def is_static(rows: Sequence[TorqueRow], tolerance: float = STATIC_VELOCITY_TOL) -> bool:
    return bool(rows) and all(abs(row.velocity) <= tolerance for row in rows)


# --- segment notes ------------------------------------------------------------


def write_segment_notes(segment_dir: Path, notes: str) -> None:
    """Replace the ``notes`` field of a finished segment's metadata.yaml."""
    metadata_path = Path(segment_dir) / "metadata.yaml"
    document = yaml.safe_load(metadata_path.read_text(encoding="utf-8")) or {}
    if not isinstance(document, dict):
        raise ValueError(f"{metadata_path} is not a mapping")
    document["notes"] = str(notes)
    tmp_path = metadata_path.with_suffix(".yaml.tmp")
    tmp_path.write_text(
        yaml.safe_dump(document, sort_keys=False, allow_unicode=True),
        encoding="utf-8",
    )
    tmp_path.replace(metadata_path)
