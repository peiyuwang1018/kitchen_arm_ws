"""Measured feedback health and joint torque vs. the offline gravity model."""

from __future__ import annotations

import math

from PySide6.QtCore import Qt
from PySide6.QtGui import QColor
from PySide6.QtWidgets import (
    QAbstractItemView,
    QFrame,
    QHeaderView,
    QLabel,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
)

from ..config import JOINTS
from ..feedback import (
    STATIC_VELOCITY_TOL,
    FeedbackVerdict,
    classify_feedback,
    is_static,
    load_gravity_model,
    torque_rows,
)

LEVEL_COLORS = {  # (background, text), light theme
    "ok": ("#e6f4ea", "#1e6b3a"),
    "info": ("#e8f0fb", "#1d4f91"),
    "warn": ("#fff4d6", "#7a5a12"),
    "error": ("#c62828", "#ffffff"),
    "na": ("#f3f4f6", "#6b7280"),
}
RESIDUAL_COLORS = {"none": "#6b7280", "ok": "#1e7a46", "large": "#a16207"}
COLUMNS = ["Joint", "q (°)", "dq (°/s)", "τ meas", "τ model", "Δτ"]


def _fmt(value: float | None, digits: int = 3) -> str:
    return "--" if value is None else f"{value:+.{digits}f}"


def _fmt_deg(value: float | None) -> str:
    """Joint angle or rate, stored in rad, shown in degrees."""
    return "--" if value is None else f"{math.degrees(value):+.1f}"


def verdict_style(verdict: FeedbackVerdict) -> str:
    background, foreground = LEVEL_COLORS.get(verdict.level, LEVEL_COLORS["na"])
    return (
        f"background:{background};color:{foreground};border-radius:4px;"
        "padding:5px 9px;font-weight:600;"
    )


class FeedbackTorquePanel(QFrame):
    """Read-only: shows measured effort next to the URDF holding torque.

    The model is display-only; nothing here sends torque to the drives.
    """

    def __init__(self, live_ros: bool, model_loader=load_gravity_model) -> None:
        super().__init__()
        self.setObjectName("Panel")
        self.live_ros = live_ros
        self.model, self.model_description = model_loader()
        layout = QVBoxLayout(self)
        title = QLabel("Feedback and Torque")
        title.setObjectName("SectionTitle")
        layout.addWidget(title)

        self.health_label = QLabel()
        self.health_label.setWordWrap(True)
        layout.addWidget(self.health_label)

        self.table = QTableWidget(len(JOINTS), len(COLUMNS))
        self.table.setHorizontalHeaderLabels(COLUMNS)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setSelectionMode(QAbstractItemView.NoSelection)
        self.table.setToolTip(
            "Units: q degrees, dq degrees/s, torques N·m (joint side).\n"
            "τ meas: joint-side effort from /joint_states (arm_feedback_bridge).\n"
            "τ model: static holding torque from scripts/gravity_model.py.\n"
            "Δ = τ meas − τ model; only meaningful during a still hold."
        )
        for row, joint in enumerate(JOINTS):
            for column in range(len(COLUMNS)):
                item = QTableWidgetItem(joint if column == 0 else "--")
                item.setTextAlignment(Qt.AlignCenter)
                self.table.setItem(row, column, item)
        self.table.verticalHeader().setDefaultSectionSize(26)
        self.table.setMinimumHeight(30 + 26 * len(JOINTS))
        self.table.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        layout.addWidget(self.table)

        self.hold_label = QLabel()
        self.hold_label.setObjectName("Pill")
        layout.addWidget(self.hold_label)
        self.model_label = QLabel(
            (
                f"Model: {self.model_description}"
                if self.model is not None
                else f"Model unavailable: {self.model_description}"
            )
            + "\nUnits: q °, dq °/s, τ N·m (joint side); Δτ = τ meas − τ model"
        )
        self.model_label.setObjectName("Muted")
        self.model_label.setWordWrap(True)
        layout.addWidget(self.model_label)
        self.verdict = FeedbackVerdict("na", "Feedback --")
        self._set_verdict(classify_feedback(live=live_ros, joint_state_age=None, health=None, health_age=None))

    def _set_verdict(self, verdict: FeedbackVerdict) -> None:
        self.verdict = verdict
        text = verdict.text if not verdict.detail else f"{verdict.text} — {verdict.detail}"
        self.health_label.setText(text)
        self.health_label.setStyleSheet(verdict_style(verdict))

    def update_robot_state(self, snapshot: dict) -> None:
        verdict = classify_feedback(
            live=self.live_ros,
            joint_state_age=snapshot.get("joint_state_age"),
            health=snapshot.get("feedback_health"),
            health_age=snapshot.get("feedback_health_age"),
        )
        self._set_verdict(verdict)
        measured_ok = self.live_ros and verdict.level in {"ok", "info"}
        rows, model_error = torque_rows(snapshot["joints"], self.model, measured_ok)
        for index, row in enumerate(rows):
            residual = row.residual
            values = (
                row.joint,
                _fmt_deg(row.position),
                _fmt_deg(row.velocity),
                _fmt(row.measured),
                _fmt(row.model),
                _fmt(residual),
            )
            for column, value in enumerate(values):
                item = self.table.item(index, column)
                item.setText(value)
                if column == 5:
                    color = RESIDUAL_COLORS["none"]
                    if residual is not None and row.model is not None:
                        scale = max(0.1, abs(row.model))
                        color = RESIDUAL_COLORS["ok" if abs(residual) <= 0.15 * scale else "large"]
                    item.setForeground(QColor(color))
        if model_error:
            self.hold_label.setText(f"Model input invalid: {model_error}")
        elif not measured_ok:
            self.hold_label.setText("Still hold: -- (no valid measured feedback)")
        elif is_static(rows):
            self.hold_label.setText(
                f"Still hold: yes (all |dq| ≤ {math.degrees(STATIC_VELOCITY_TOL):.1f}°/s) — Δ is interpretable"
            )
        else:
            self.hold_label.setText("Still hold: no — Δ includes dynamics and friction")
