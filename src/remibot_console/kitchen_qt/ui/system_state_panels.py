"""System-state status, controls, dialogs, and ESTOP widgets."""

from __future__ import annotations

from functools import partial

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QVBoxLayout,
    QWidget,
)

from ..backend.base import StateBackend, SystemStateSnapshot


LAYER2_STATES = (
    "BOOT",
    "WAITING_MANUAL_INIT",
    "CALIBRATING",
    "CHECK_LIFT_STATE",
    "LIFT_UNKNOWN",
    "HOMING_LIFT",
    "STOWED",
    "MOVING_TO_SAFE_LIFTING",
    "LIFTING_UP",
    "LIFTING_DOWN",
    "MOVING_TO_HOME",
    "READY",
    "EMERGENCY_STOP",
)
LAYER2_TOOLTIPS = {
    "BOOT": "ROS2 nodes are starting.",
    "WAITING_MANUAL_INIT": "Waiting for manual alignment to mechanical zero markers.",
    "CALIBRATING": "Zeroing motor encoders.",
    "CHECK_LIFT_STATE": "Reading the lift position signal.",
    "LIFT_UNKNOWN": "Lift position needs a user declaration or homing.",
    "HOMING_LIFT": "Descending the lift until the bottom switch triggers.",
    "STOWED": "Lift is down and the arm is at home.",
    "MOVING_TO_SAFE_LIFTING": "Moving the arm to its safe lifting pose.",
    "LIFTING_UP": "Lift column is ascending.",
    "LIFTING_DOWN": "Lift column is descending.",
    "MOVING_TO_HOME": "Moving the arm to its home pose.",
    "READY": "System is raised; the READY substate machine is active.",
    "EMERGENCY_STOP": "Emergency stop is latched; reset requires recalibration.",
}
LAYER2_LABELS = {
    "BOOT": "BOOT",
    "WAITING_MANUAL_INIT": "MANUAL INIT",
    "CALIBRATING": "CALIB",
    "CHECK_LIFT_STATE": "CHECK LIFT",
    "LIFT_UNKNOWN": "LIFT ?",
    "HOMING_LIFT": "HOME LIFT",
    "STOWED": "STOWED",
    "MOVING_TO_SAFE_LIFTING": "MOV→SAFE",
    "LIFTING_UP": "LIFT ↑",
    "LIFTING_DOWN": "LIFT ↓",
    "MOVING_TO_HOME": "MOV→HOME",
    "READY": "READY",
    "EMERGENCY_STOP": "ESTOP",
}
LAYER3_STATES = (
    "IDLE",
    "PREP_POSE",
    "OVER_POT",
    "STIRRING",
    "APPROACHING_TOOL_1",
    "APPROACHING_TOOL_2",
    "APPROACHING_TOOL_3",
    "DOCKING",
    "UNDOCKING",
    "HOLDING_TOOL",
)
LAYER3_TOOLTIPS = {
    "IDLE": "Arm is at its post-raise home pose.",
    "PREP_POSE": "Ready-to-work hub pose.",
    "OVER_POT": "Arm is at the pre-coded pose above the pot.",
    "STIRRING": "One atomic stirring rotation is in progress.",
    "APPROACHING_TOOL_1": "Moving to the SPOON rack waypoint.",
    "APPROACHING_TOOL_2": "Moving to the GRIPPER rack waypoint.",
    "APPROACHING_TOOL_3": "Moving to the SPATULA rack waypoint.",
    "DOCKING": "Executing the fixed tool docking trajectory.",
    "UNDOCKING": "Executing the fixed tool release trajectory.",
    "HOLDING_TOOL": "PREP_POSE with an attached tool.",
}
TOOL_NAMES = {0: "NONE", 1: "SPOON", 2: "GRIPPER", 3: "SPATULA"}


class StatePillStrip(QWidget):
    def __init__(
        self,
        states: tuple[str, ...],
        tooltips: dict[str, str],
        labels: dict[str, str] | None = None,
    ) -> None:
        super().__init__()
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)
        self.pills: dict[str, QLabel] = {}
        for state in states:
            pill = QLabel((labels or {}).get(state, state))
            pill.setAlignment(Qt.AlignCenter)
            pill.setToolTip(f"{state}\n{tooltips[state]}")
            pill.setMinimumHeight(28)
            pill.setStyleSheet(self._style(False))
            layout.addWidget(pill)
            self.pills[state] = pill

    @staticmethod
    def _style(active: bool) -> str:
        if active:
            return (
                "background:#2865a6;color:#ffffff;border:1px solid #66a9e8;"
                "border-radius:6px;padding:3px 7px;font-weight:700;font-size:10px;"
            )
        return (
            "background:#202a3a;color:#738198;border:1px solid #35445c;"
            "border-radius:6px;padding:3px 7px;font-size:10px;"
        )

    def set_current(self, state: str | None) -> None:
        for name, pill in self.pills.items():
            pill.setStyleSheet(self._style(name == state))


class SystemStateHeader(QFrame):
    def __init__(self, state_backend: StateBackend) -> None:
        super().__init__()
        self.setObjectName("Panel")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 7, 10, 7)
        layout.setSpacing(5)

        title_row = QHBoxLayout()
        title = QLabel("System State")
        title.setObjectName("SectionTitle")
        self.mode_label = QLabel("Operation: AUTO")
        self.mode_label.setObjectName("Pill")
        self.mode_label.setToolTip(
            "AUTO = preset button triggers / MANUAL = continuous joystick control"
        )
        self.tool_label = QLabel("TOOL ◇ NONE")
        self.tool_label.setObjectName("Pill")
        title_row.addWidget(title)
        title_row.addStretch(1)
        title_row.addWidget(self.mode_label)
        title_row.addWidget(self.tool_label)
        layout.addLayout(title_row)

        self.layer2_strip = StatePillStrip(
            LAYER2_STATES,
            LAYER2_TOOLTIPS,
            LAYER2_LABELS,
        )
        layer2_scroll = QScrollArea()
        layer2_scroll.setWidget(self.layer2_strip)
        layer2_scroll.setWidgetResizable(True)
        layer2_scroll.setFrameShape(QFrame.NoFrame)
        layer2_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        layer2_scroll.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        layer2_scroll.setFixedHeight(34)
        layout.addWidget(layer2_scroll)

        self.layer3_container = QWidget()
        layer3_layout = QHBoxLayout(self.layer3_container)
        layer3_layout.setContentsMargins(0, 0, 0, 0)
        layer3_layout.addWidget(QLabel("READY:"))
        self.operation_phase_label = QLabel()
        self.operation_phase_label.setObjectName("Pill")
        layer3_layout.addWidget(self.operation_phase_label)
        self.layer3_strip = StatePillStrip(LAYER3_STATES, LAYER3_TOOLTIPS)
        layer3_layout.addWidget(self.layer3_strip, 1)
        layout.addWidget(self.layer3_container)
        state_backend.subscribe_state(self.update_state)

    def update_state(self, snapshot: SystemStateSnapshot) -> None:
        self.layer2_strip.set_current(snapshot.layer2_state)
        layer3_state = snapshot.layer3_state
        if layer3_state == "PREP_POSE" and snapshot.current_tool != 0:
            layer3_state = "HOLDING_TOOL"
        self.layer3_strip.set_current(layer3_state)
        self.layer3_container.setVisible(snapshot.layer2_state == "READY")
        phase = snapshot.operation_phase.replace("_", " ")
        self.operation_phase_label.setText(f"Phase: {phase}")
        self.operation_phase_label.setVisible(bool(phase))
        self.mode_label.setText(f"Operation: {snapshot.mode}")
        self.tool_label.setText(
            f"TOOL ◇ {TOOL_NAMES.get(snapshot.current_tool, 'UNKNOWN')}"
        )


class InitCalibrationDialog(QDialog):
    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setWindowTitle("Initialize System")
        self.setModal(True)
        layout = QVBoxLayout(self)
        text = QLabel(
            "Please manually move each arm joint to its init position "
            "(align with mechanical zero markers). Confirm the arm is stable, "
            "then click Zero."
        )
        text.setWordWrap(True)
        layout.addWidget(text)
        buttons = QHBoxLayout()
        cancel = QPushButton("Cancel")
        cancel.clicked.connect(self.reject)
        self.zero_button = QPushButton("Zero")
        buttons.addStretch(1)
        buttons.addWidget(cancel)
        buttons.addWidget(self.zero_button)
        layout.addLayout(buttons)


class LiftUnknownDialog(QDialog):
    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setWindowTitle("Lift Position Unknown")
        self.setModal(True)
        layout = QVBoxLayout(self)
        layout.addWidget(QLabel("Lift position is unknown. Please choose:"))
        buttons = QHBoxLayout()
        self.declare_down_button = QPushButton("Declare DOWN")
        self.declare_up_button = QPushButton("Declare UP (I confirm)")
        self.run_homing_button = QPushButton("Run Homing")
        buttons.addWidget(self.declare_down_button)
        buttons.addWidget(self.declare_up_button)
        buttons.addWidget(self.run_homing_button)
        layout.addLayout(buttons)


class StateControlPanel(QFrame):
    def __init__(self, state_backend: StateBackend, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("Panel")
        self.state_backend = state_backend
        self.snapshot = state_backend.state_snapshot()
        layout = QVBoxLayout(self)
        title = QLabel("State Controls")
        title.setObjectName("SectionTitle")
        layout.addWidget(title)

        grid = QGridLayout()
        self.initialize_button = self._button("Initialize System", grid, 0, 0)
        self.enter_working_button = self._button("Enter Working State", grid, 0, 1, 1, 2)
        self.prep_button = self._button("Enter Prep Pose", grid, 1, 0)
        self.over_pot_button = self._button("Go to Over Pot", grid, 1, 1)
        self.stir_button = self._button("Start Stirring", grid, 1, 2)
        self.stow_button = self._button("Stow", grid, 2, 0)
        self.toggle_mode_button = self._button("Toggle AUTO/MANUAL Mode", grid, 2, 1, 1, 2)
        self.dock_buttons = {
            tool: self._button(f"Dock {TOOL_NAMES[tool]}", grid, 3, tool - 1)
            for tool in (1, 2, 3)
        }
        self.undock_button = self._button("Undock", grid, 4, 0, 1, 3)
        layout.addLayout(grid)
        self.result_label = QLabel("Ready for state requests")
        self.result_label.setWordWrap(True)
        self.result_label.setObjectName("Muted")
        layout.addWidget(self.result_label)
        layout.addStretch(1)

        self.init_dialog = InitCalibrationDialog(self)
        self.init_dialog.zero_button.clicked.connect(self._confirm_init)
        self.lift_dialog = LiftUnknownDialog(self)
        self.lift_dialog.declare_down_button.clicked.connect(
            lambda: self._lift_choice("STOWED")
        )
        self.lift_dialog.declare_up_button.clicked.connect(self._confirm_lift_up)
        self.lift_dialog.run_homing_button.clicked.connect(
            lambda: self._lift_choice("MOVING_TO_SAFE_LIFTING")
        )

        self.initialize_button.clicked.connect(self.init_dialog.open)
        self.enter_working_button.clicked.connect(lambda: self._request("READY"))
        self.prep_button.clicked.connect(lambda: self._request("PREP_POSE"))
        self.over_pot_button.clicked.connect(lambda: self._request("OVER_POT"))
        self.stir_button.clicked.connect(self._stir_or_stop)
        self.stow_button.clicked.connect(lambda: self._request("STOWED"))
        self.toggle_mode_button.clicked.connect(self._toggle_mode)
        for tool, button in self.dock_buttons.items():
            button.clicked.connect(partial(self._request, f"APPROACHING_TOOL_{tool}"))
        self.undock_button.clicked.connect(self._undock)
        state_backend.subscribe_state(self.update_state)
        state_backend.subscribe_request_result(self._show_result)

    @staticmethod
    def _button(
        text: str,
        layout: QGridLayout,
        row: int,
        column: int,
        row_span: int = 1,
        column_span: int = 1,
    ) -> QPushButton:
        button = QPushButton(text)
        layout.addWidget(button, row, column, row_span, column_span)
        return button

    def update_state(self, snapshot: SystemStateSnapshot) -> None:
        previous = self.snapshot
        self.snapshot = snapshot
        layer2 = snapshot.layer2_state
        layer3 = snapshot.layer3_state
        auto = snapshot.mode == "AUTO"
        ready = layer2 == "READY"
        self.initialize_button.setEnabled(layer2 == "WAITING_MANUAL_INIT" and auto)
        self.enter_working_button.setEnabled(layer2 == "STOWED" and auto)
        self.prep_button.setEnabled(
            ready and layer3 in {"IDLE", "OVER_POT"} and auto
        )
        self.over_pot_button.setEnabled(ready and layer3 == "PREP_POSE" and auto)
        can_stir = ready and layer3 == "OVER_POT" and auto and snapshot.current_tool in {0, 1}
        stop_stir = ready and layer3 == "STIRRING"
        self.stir_button.setText("Stop Stirring" if stop_stir else "Start Stirring")
        self.stir_button.setEnabled(can_stir or stop_stir)
        self.stow_button.setEnabled(ready and auto)
        stable_layer2 = layer2 in {"STOWED", "LIFT_UNKNOWN"}
        stable_ready = ready and layer3 in {
            "IDLE",
            "PREP_POSE",
            "OVER_POT",
            "HOLDING_TOOL",
        }
        self.toggle_mode_button.setEnabled(stable_layer2 or stable_ready)
        can_dock = ready and layer3 == "PREP_POSE" and snapshot.current_tool == 0 and auto
        for button in self.dock_buttons.values():
            button.setEnabled(can_dock)
        self.undock_button.setEnabled(
            ready and layer3 == "PREP_POSE" and snapshot.current_tool != 0 and auto
        )
        if layer2 == "LIFT_UNKNOWN" and previous.layer2_state != "LIFT_UNKNOWN":
            self.lift_dialog.open()
        if layer2 != "LIFT_UNKNOWN" and self.lift_dialog.isVisible():
            self.lift_dialog.accept()

    def _confirm_init(self) -> None:
        self.init_dialog.accept()
        self._request("CALIBRATING")

    def _lift_choice(self, target: str) -> None:
        self.lift_dialog.accept()
        self._request(target)

    def _confirm_lift_up(self) -> None:
        confirmation = QMessageBox(self)
        self.lift_up_confirmation = confirmation
        confirmation.setWindowTitle("Confirm Lift UP")
        confirmation.setText(
            "Are you sure the lift is at the UP position? "
            "This is not verifiable by sensor."
        )
        confirmation.setStandardButtons(QMessageBox.Yes | QMessageBox.No)
        confirmation.buttonClicked.connect(
            lambda button: self._lift_choice("READY")
            if confirmation.standardButton(button) == QMessageBox.Yes
            else None
        )
        confirmation.open()

    def _stir_or_stop(self) -> None:
        self._request("OVER_POT" if self.snapshot.layer3_state == "STIRRING" else "STIRRING")

    def _undock(self) -> None:
        self._request(f"APPROACHING_TOOL_{self.snapshot.current_tool}")

    def _toggle_mode(self) -> None:
        accepted, reason = self.state_backend.toggle_mode()
        self._show_result(accepted, reason)

    def _request(self, target: str) -> None:
        accepted, reason = self.state_backend.request_transition(target)
        self._show_result(accepted, reason)

    def _show_result(self, accepted: bool, reason: str) -> None:
        prefix = "Accepted" if accepted else "Rejected"
        self.result_label.setText(f"{prefix}: {reason}")


class EmergencyStopPanel(QFrame):
    def __init__(self, state_backend: StateBackend) -> None:
        super().__init__()
        self.setObjectName("Panel")
        layout = QHBoxLayout(self)
        layout.setContentsMargins(10, 6, 10, 6)
        self.indicator = QLabel("ESTOP CLEAR")
        self.indicator.setAlignment(Qt.AlignCenter)
        self.indicator.setMinimumWidth(150)
        self.emergency_button = QPushButton("Emergency Stop")
        self.emergency_button.setObjectName("Danger")
        self.reset_button = QPushButton("Reset from ESTOP")
        self.emergency_button.clicked.connect(state_backend.request_estop)
        self.reset_button.clicked.connect(state_backend.reset_from_estop)
        layout.addWidget(self.indicator)
        layout.addStretch(1)
        layout.addWidget(self.emergency_button)
        layout.addWidget(self.reset_button)
        state_backend.subscribe_state(self.update_state)

    def update_state(self, snapshot: SystemStateSnapshot) -> None:
        active = snapshot.layer2_state == "EMERGENCY_STOP" or snapshot.emergency_stop
        self.indicator.setText("EMERGENCY STOP ACTIVE" if active else "ESTOP CLEAR")
        self.indicator.setStyleSheet(
            "background:#c62828;color:white;border-radius:6px;padding:7px;font-weight:800;"
            if active
            else "background:#343b48;color:#8994a6;border-radius:6px;padding:7px;"
        )
        self.emergency_button.setEnabled(not active)
        self.reset_button.setEnabled(active)
