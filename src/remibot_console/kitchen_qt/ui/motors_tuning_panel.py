"""Arm/test motor tuning split for the Iteration 4 software skeleton."""

from __future__ import annotations

import json
from typing import Callable

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFormLayout,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QListWidget,
    QMessageBox,
    QPushButton,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from remibot_console.motor_params import MotorParamsError

from ..motor_params_source import MockMotorParamsDataSource
from .widgets.plot import MultiLinePlot


class MotorsTuningPanel(QWidget):
    """Two-level motor UI with strict arm and isolated sandbox policies."""

    def __init__(
        self,
        source: MockMotorParamsDataSource,
        on_arm_pid_write: Callable[[str, float, float, float], None],
        on_arm_step_test: Callable[[str, float], None],
        parent=None,
    ) -> None:
        super().__init__(parent)
        self.source = source
        self.on_arm_pid_write = on_arm_pid_write
        self.on_arm_step_test = on_arm_step_test

        layout = QVBoxLayout(self)
        self.mode_banner = QLabel(
            "MOCK DATA SOURCE — ROS2 service client and candletool hardware access are disabled"
        )
        self.mode_banner.setObjectName("Pill")
        self.mode_banner.setStyleSheet("color: #e8b955;")
        layout.addWidget(self.mode_banner)

        self.sub_tabs = QTabWidget()
        self.sub_tabs.addTab(self._build_arm_tab(), "Arm Motors")
        self.sub_tabs.addTab(self._build_test_tab(), "Test Motors")
        layout.addWidget(self.sub_tabs, 1)

        self._scan_arm_motors()
        self._scan_test_motors()

    def _build_arm_tab(self) -> QWidget:
        page = QWidget()
        layout = QHBoxLayout(page)

        controls = self._panel("Arm Motors — strict IDs 11-15")
        controls_layout = controls.layout()
        strict = QLabel(
            "Strict mode: joint mapping is fixed by motor_layout.yaml.\n"
            "Writes require confirmation and currently update mock memory only."
        )
        strict.setWordWrap(True)
        strict.setObjectName("Muted")
        controls_layout.addWidget(strict)

        self.arm_motor_combo = QComboBox()
        self.arm_motor_combo.currentIndexChanged.connect(self._load_arm_pid)
        controls_layout.addWidget(QLabel("Arm motor"))
        controls_layout.addWidget(self.arm_motor_combo)

        self.pid_kp = self._spin(18.0, 0.0, 500.0)
        self.pid_ki = self._spin(0.0, 0.0, 100.0)
        self.pid_kd = self._spin(0.8, 0.0, 100.0)
        form = QFormLayout()
        form.addRow("Kp (mock readback)", self.pid_kp)
        form.addRow("Ki (mock readback)", self.pid_ki)
        form.addRow("Kd (mock readback)", self.pid_kd)
        controls_layout.addLayout(form)

        read_button = QPushButton("Refresh Mock Readback")
        read_button.clicked.connect(self._load_arm_pid)
        controls_layout.addWidget(read_button)
        self.write_pid_button = QPushButton("Write PID (Mock)")
        self.write_pid_button.clicked.connect(self._confirm_arm_pid_write)
        controls_layout.addWidget(self.write_pid_button)

        self.step_amp = self._spin(0.15, 0.0, 1.0)
        controls_layout.addWidget(QLabel("Step amplitude"))
        controls_layout.addWidget(self.step_amp)
        self.run_step_button = QPushButton("Run Step Test (Mock)")
        self.run_step_button.clicked.connect(self._run_arm_step)
        controls_layout.addWidget(self.run_step_button)

        self.arm_status = QLabel("No arm motor selected")
        self.arm_status.setObjectName("Pill")
        controls_layout.addWidget(self.arm_status)
        self.step_result = QLabel("No step result")
        self.step_result.setObjectName("Pill")
        controls_layout.addWidget(self.step_result)
        self.pid_history_list = QListWidget()
        controls_layout.addWidget(self.pid_history_list, 1)

        plot_panel = self._panel("Step Response")
        self.step_plot = MultiLinePlot()
        plot_panel.layout().addWidget(self.step_plot, 1)
        layout.addWidget(controls, 0)
        layout.addWidget(plot_panel, 1)
        return page

    def _build_test_tab(self) -> QWidget:
        page = QWidget()
        layout = QHBoxLayout(page)

        params = self._panel("Test Motors — sandbox IDs only")
        params_layout = params.layout()
        note = QLabel(
            "Dynamic scan excludes protected arm IDs 11-15. Parameter changes do not require "
            "confirmation in this sandbox, but remain mock-only in this iteration."
        )
        note.setWordWrap(True)
        note.setObjectName("Muted")
        params_layout.addWidget(note)

        scan = QPushButton("Scan Test Motors (Mock)")
        scan.clicked.connect(self._scan_test_motors)
        params_layout.addWidget(scan)
        self.test_motor_combo = QComboBox()
        self.test_motor_combo.currentIndexChanged.connect(self._show_test_info)
        params_layout.addWidget(self.test_motor_combo)

        self.test_motor_info = QLabel("No sandbox motor discovered")
        self.test_motor_info.setWordWrap(True)
        self.test_motor_info.setObjectName("Pill")
        params_layout.addWidget(self.test_motor_info)

        self.test_register = QLineEdit("kp")
        self.test_register_value = self._spin(18.0, -100000.0, 100000.0)
        register_form = QFormLayout()
        register_form.addRow("Register", self.test_register)
        register_form.addRow("Value", self.test_register_value)
        params_layout.addLayout(register_form)
        register_buttons = QHBoxLayout()
        read = QPushButton("Read (Mock)")
        read.clicked.connect(self._read_test_register)
        write = QPushButton("Write (Mock)")
        write.clicked.connect(self._write_test_register)
        register_buttons.addWidget(read)
        register_buttons.addWidget(write)
        params_layout.addLayout(register_buttons)

        output = self._panel("Sandbox Command Output")
        output_layout = output.layout()
        self.output_enabled = QCheckBox("OUTPUT ENABLED")
        self.output_enabled.setChecked(False)
        self.output_enabled.toggled.connect(self._update_output_guard)
        output_layout.addWidget(self.output_enabled)
        warning = QLabel(
            "Default OFF. In this skeleton, enabled commands are recorded in memory and "
            "can_transmitted remains false."
        )
        warning.setWordWrap(True)
        warning.setObjectName("Muted")
        output_layout.addWidget(warning)

        self.command_controls: list[tuple[str, QDoubleSpinBox, QPushButton]] = []
        command_form = QFormLayout()
        for mode, label, minimum, maximum in (
            ("angle", "Angle (rad)", -6.283, 6.283),
            ("velocity", "Velocity (rad/s)", -100.0, 100.0),
            ("torque", "Torque (Nm)", -100.0, 100.0),
        ):
            row = QWidget()
            row_layout = QHBoxLayout(row)
            row_layout.setContentsMargins(0, 0, 0, 0)
            value = self._spin(0.0, minimum, maximum)
            send = QPushButton(f"Send {mode.title()}")
            send.clicked.connect(
                lambda _checked=False, selected=mode, widget=value: self._send_test_command(
                    selected, widget.value()
                )
            )
            row_layout.addWidget(value, 1)
            row_layout.addWidget(send)
            command_form.addRow(label, row)
            self.command_controls.append((mode, value, send))
        output_layout.addLayout(command_form)
        self.test_command_status = QLabel("OUTPUT DISABLED")
        self.test_command_status.setObjectName("Pill")
        output_layout.addWidget(self.test_command_status)
        output_layout.addStretch(1)
        self._update_output_guard(False)

        layout.addWidget(params, 1)
        layout.addWidget(output, 1)
        return page

    def _scan_arm_motors(self) -> None:
        selected_id = self.arm_motor_combo.currentData()
        self.arm_motor_combo.blockSignals(True)
        self.arm_motor_combo.clear()
        for motor in self.source.arm_motors():
            joint = str(motor["joint"])
            label = f"{joint.upper().replace('JOINT', 'J')} / {joint} / ID {motor['id']}"
            self.arm_motor_combo.addItem(label, motor["id"])
        restore = self.arm_motor_combo.findData(selected_id)
        self.arm_motor_combo.setCurrentIndex(restore if restore >= 0 else 0)
        self.arm_motor_combo.blockSignals(False)
        self._load_arm_pid()

    def _scan_test_motors(self) -> None:
        selected_id = self.test_motor_combo.currentData()
        self.test_motor_combo.blockSignals(True)
        self.test_motor_combo.clear()
        for motor in self.source.test_motors():
            self.test_motor_combo.addItem(
                f"ID {motor['id']} — {motor.get('model', 'unknown')} (mock)",
                motor["id"],
            )
        restore = self.test_motor_combo.findData(selected_id)
        self.test_motor_combo.setCurrentIndex(restore if restore >= 0 else 0)
        self.test_motor_combo.blockSignals(False)
        self._show_test_info()

    def _load_arm_pid(self, _index=None) -> None:
        motor_id = self.arm_motor_combo.currentData()
        if motor_id is None:
            return
        try:
            self.pid_kp.setValue(float(self.source.read_register(motor_id, "kp")))
            self.pid_ki.setValue(float(self.source.read_register(motor_id, "ki")))
            self.pid_kd.setValue(float(self.source.read_register(motor_id, "kd")))
            self.arm_status.setText(f"Mock readback loaded for arm motor ID {motor_id}")
        except MotorParamsError as exc:
            self.arm_status.setText(str(exc))

    def _confirm_arm_pid_write(self) -> None:
        motor_id = self.arm_motor_combo.currentData()
        if motor_id is None:
            return
        answer = QMessageBox.question(
            self,
            "Confirm arm PID template update",
            "Strict arm mode: update mock PID values for this mapped joint?\n"
            "No candletool or CAN write will occur.",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if answer != QMessageBox.Yes:
            return
        joint = self.source.layout.joint_for_motor_id(motor_id)
        for register, value in (
            ("kp", self.pid_kp.value()),
            ("ki", self.pid_ki.value()),
            ("kd", self.pid_kd.value()),
        ):
            self.source.write_register(motor_id, register, value)
        ui_joint = joint.upper().replace("JOINT", "J")
        self.on_arm_pid_write(
            ui_joint,
            self.pid_kp.value(),
            self.pid_ki.value(),
            self.pid_kd.value(),
        )
        self.arm_status.setText(f"Mock PID updated for {joint} / ID {motor_id}")

    def _run_arm_step(self) -> None:
        motor_id = self.arm_motor_combo.currentData()
        if motor_id is None:
            return
        joint = self.source.layout.joint_for_motor_id(motor_id)
        self.on_arm_step_test(
            joint.upper().replace("JOINT", "J"), self.step_amp.value()
        )

    def _show_test_info(self, _index=None) -> None:
        motor_id = self.test_motor_combo.currentData()
        if motor_id is None:
            self.test_motor_info.setText("No non-arm motor discovered")
            return
        try:
            info = self.source.info(motor_id)
            self.test_motor_info.setText(json.dumps(info, indent=2, sort_keys=True))
        except MotorParamsError as exc:
            self.test_motor_info.setText(str(exc))

    def _read_test_register(self) -> None:
        motor_id = self.test_motor_combo.currentData()
        if motor_id is None:
            return
        try:
            value = self.source.read_register(motor_id, self.test_register.text())
            self.test_register_value.setValue(float(value))
            self.test_command_status.setText(
                f"Mock read: ID {motor_id} {self.test_register.text()}={value}"
            )
        except (MotorParamsError, ValueError) as exc:
            self.test_command_status.setText(str(exc))

    def _write_test_register(self) -> None:
        motor_id = self.test_motor_combo.currentData()
        if motor_id is None:
            return
        try:
            result = self.source.write_register(
                motor_id,
                self.test_register.text(),
                self.test_register_value.value(),
            )
            self.test_command_status.setText(
                f"Mock write recorded: ID {motor_id} {result['register']}={result['value']}"
            )
        except MotorParamsError as exc:
            self.test_command_status.setText(str(exc))

    def _update_output_guard(self, enabled: bool) -> None:
        for _mode, _value, button in self.command_controls:
            button.setEnabled(enabled)
        if enabled:
            self.output_enabled.setText("OUTPUT ENABLED — MOCK ONLY")
            self.output_enabled.setStyleSheet("color: #d66c75; font-weight: 700;")
            self.test_command_status.setText("MOCK OUTPUT ENABLED — no CAN transmission")
        else:
            self.output_enabled.setText("OUTPUT ENABLED")
            self.output_enabled.setStyleSheet("")
            self.test_command_status.setText("OUTPUT DISABLED")

    def _send_test_command(self, mode: str, value: float) -> None:
        motor_id = self.test_motor_combo.currentData()
        if motor_id is None:
            return
        try:
            result = self.source.send_test_command(
                motor_id,
                mode,
                value,
                self.output_enabled.isChecked(),
            )
            self.test_command_status.setText(
                f"Mock {mode} command recorded for ID {motor_id}; "
                f"CAN transmitted: {result['can_transmitted']}"
            )
        except MotorParamsError as exc:
            self.test_command_status.setText(str(exc))

    def refresh_robot_state(self, snapshot: dict) -> None:
        self.step_plot.set_series(snapshot["step_history"])
        if snapshot["step_results"]:
            result = snapshot["step_results"]
            self.step_result.setText(
                f"rise={result['rise_time_s']:.2f}s  "
                f"overshoot={result['overshoot_pct']:.1f}%  "
                f"settle={result['settling_time_s']:.2f}s"
            )
        elif snapshot["step_running"]:
            self.step_result.setText("Running...")
        else:
            self.step_result.setText("No step result")
        self.pid_history_list.clear()
        for item in reversed(snapshot["pid_history"][-12:]):
            self.pid_history_list.addItem(
                f"{item.get('time', '')}  {item.get('joint')}  "
                f"Kp={item.get('kp')} Ki={item.get('ki')} Kd={item.get('kd')}"
            )

    @staticmethod
    def _panel(title: str) -> QFrame:
        panel = QFrame()
        panel.setObjectName("Panel")
        layout = QVBoxLayout(panel)
        heading = QLabel(title)
        heading.setObjectName("SectionTitle")
        layout.addWidget(heading)
        return panel

    @staticmethod
    def _spin(value: float, minimum: float, maximum: float) -> QDoubleSpinBox:
        spin = QDoubleSpinBox()
        spin.setRange(minimum, maximum)
        spin.setDecimals(3)
        spin.setSingleStep(0.1)
        spin.setValue(value)
        return spin

