"""Read-only joint diagnostics skeleton for Iteration 3a."""

from __future__ import annotations

from PySide6.QtCore import Qt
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


class DiagnosticsPanel(QFrame):
    def __init__(self, live_ros: bool) -> None:
        super().__init__()
        self.setObjectName("Panel")
        self.live_ros = live_ros
        layout = QVBoxLayout(self)
        title = QLabel("Diagnostics")
        title.setObjectName("SectionTitle")
        layout.addWidget(title)
        self.table = QTableWidget(len(JOINTS), 5)
        self.table.setHorizontalHeaderLabels(
            ["Joint", "Position", "Velocity", "Effort", "Motor Ready"]
        )
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setSelectionMode(QAbstractItemView.NoSelection)
        for row, joint in enumerate(JOINTS):
            for column, value in enumerate((joint, "N/A", "N/A", "N/A", "N/A")):
                item = QTableWidgetItem(value)
                item.setTextAlignment(Qt.AlignCenter)
                self.table.setItem(row, column, item)
        layout.addWidget(self.table)
        parameters = QLabel(
            "Motor Parameters (Iteration 4)\n"
            "Parameter read/write UI will be added in the next iteration"
        )
        parameters.setObjectName("Muted")
        parameters.setWordWrap(True)
        layout.addWidget(parameters)
        layout.addStretch(1)

    def update_robot_state(self, snapshot: dict) -> None:
        if not self.live_ros:
            return
        ready = "yes" if snapshot["motors_ready"] else "no"
        for row, joint in enumerate(JOINTS):
            state = snapshot["joints"][joint]
            values = (
                joint,
                f"{state.position:+.4f}",
                f"{state.velocity:+.4f}",
                f"{state.effort:+.4f}",
                ready,
            )
            for column, value in enumerate(values):
                self.table.item(row, column).setText(value)
