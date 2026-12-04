import unittest

from PySide6.QtWidgets import QApplication

from kitchen_qt.backend.base import StateBackend, SystemStateSnapshot
from kitchen_qt.ui.system_state_panels import EmergencyStopPanel, QuickActionBar, StateControlPanel, SystemStateHeader


class RecordingStateBackend(StateBackend):
    def __init__(self) -> None:
        super().__init__()
        self.snapshot = SystemStateSnapshot("BOOT", None, 0, "AUTO", False)
        self.callbacks = []
        self.requests = []
        self.names = []
        self.previews = []

    def set_state(
        self,
        layer2: str,
        layer3: str | None = None,
        tool: int = 0,
        mode: str = "AUTO",
        operation_phase: str = "",
        teach_recording: bool = False,
    ) -> None:
        self.snapshot = SystemStateSnapshot(
            layer2, layer3, tool, mode, False, operation_phase,
            teach_recording=teach_recording,
        )
        for callback in self.callbacks:
            callback(self.snapshot)

    def request_transition(self, target_state: str, name: str = "") -> tuple[bool, str]:
        self.requests.append(target_state)
        self.names.append(name)
        return True, f"requested {target_state}"

    def preview_trajectory(self, joint_names, times, positions) -> tuple[bool, str]:
        self.previews.append((list(joint_names), list(times), list(positions)))
        return True, "preview sent"

    def request_estop(self) -> tuple[bool, str]:
        self.requests.append("ESTOP")
        return True, "requested ESTOP"

    def reset_from_estop(self) -> tuple[bool, str]:
        self.requests.append("RESET")
        return True, "requested RESET"

    def toggle_mode(self) -> tuple[bool, str]:
        self.requests.append("TOGGLE_MODE")
        return True, "requested mode toggle"

    def subscribe_state(self, callback) -> None:
        self.callbacks.append(callback)
        callback(self.snapshot)

    def state_snapshot(self) -> SystemStateSnapshot:
        return self.snapshot


class StateControlPanelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self) -> None:
        self.backend = RecordingStateBackend()
        self.panel = StateControlPanel(self.backend)

    def tearDown(self) -> None:
        self.panel.close()
        self.app.processEvents()

    def assert_click_requests(self, button, target: str) -> None:
        self.backend.requests.clear()
        self.assertTrue(button.isEnabled())
        button.click()
        self.app.processEvents()
        self.assertEqual(self.backend.requests, [target])

    def assert_click_blocked(self, button) -> None:
        self.backend.requests.clear()
        self.assertFalse(button.isEnabled())
        button.click()
        self.app.processEvents()
        self.assertEqual(self.backend.requests, [])

    def test_teaching_buttons_follow_the_state(self) -> None:
        self.backend.set_state("STOWED")
        self.assert_click_requests(self.panel.teach_button, "TEACHING")
        self.assert_click_blocked(self.panel.record_button)
        self.backend.set_state("TEACHING")
        self.assertEqual(self.panel.teach_button.text(), "Exit Teaching")
        self.assert_click_requests(self.panel.teach_button, "STOWED")
        self.assert_click_requests(self.panel.record_button, "TEACH_RECORD_START")
        self.backend.set_state("TEACHING", teach_recording=True)
        self.assertEqual(self.panel.record_button.text(), "Stop Recording")
        self.assert_click_requests(self.panel.record_button, "TEACH_RECORD_STOP")
        self.backend.set_state("READY", "IDLE")
        self.assert_click_blocked(self.panel.teach_button)
        self.assert_click_blocked(self.panel.replay_button)
        self.backend.set_state("READY", "PREP_POSE")
        self.assert_click_requests(self.panel.replay_button, "REPLAYING")
        self.backend.set_state("READY", "PREP_POSE", mode="MANUAL")
        self.assert_click_blocked(self.panel.replay_button)

    def test_quick_actions_follow_the_state_and_click_the_controls(self) -> None:
        bar = QuickActionBar(self.panel, self.backend)
        header = SystemStateHeader(self.backend)
        header.set_quick_actions(bar)
        try:
            self.backend.set_state("WAITING_MANUAL_INIT")
            self.assertEqual(bar.shown(), ["Initialize System"])
            self.assertEqual(bar.buttons["initialize_button"].objectName(), "Primary")
            self.backend.set_state("STOWED")
            self.assertEqual(bar.shown(), ["Enter Working State", "Enter Teaching"])
            self.backend.requests.clear()
            bar.buttons["teach_button"].click()
            self.assertEqual(self.backend.requests, ["TEACHING"])
            self.assertIn("requested TEACHING", bar.result_label.text())
            self.backend.set_state("TEACHING")
            self.assertEqual(bar.shown(), ["Exit Teaching", "Start Recording"])
            self.backend.set_state("TEACHING", teach_recording=True)
            self.assertEqual(bar.shown(), ["Exit Teaching", "Stop Recording"])
            self.assertEqual(self.panel.record_button.objectName(), "Caution")
            self.assertEqual(bar.buttons["record_button"].objectName(), "Caution")
            self.assertEqual(self.panel.shutdown_button.objectName(), "Caution")
            self.backend.set_state("READY", "PREP_POSE")
            self.assertEqual(bar.shown(), ["Replay Latest", "Go to Over Pot", "Stow"])
            self.backend.set_state("READY", "PREP_POSE", mode="MANUAL")
            self.assertEqual(bar.shown(), [])
            self.assertTrue(bar.hint.isHidden())
            estop = EmergencyStopPanel(self.backend)
            bar.add_source("reset_button", estop.reset_button)
            self.backend.set_state("EMERGENCY_STOP")
            self.assertEqual(bar.shown()[0], estop.reset_button.text())
            self.assertEqual(bar.buttons["reset_button"].objectName(), "Attention")
            self.backend.requests.clear()
            bar.buttons["reset_button"].click()
            self.assertEqual(self.backend.requests, ["RESET"])
            estop.close()
        finally:
            header.close()

    def test_recording_light_blinks_and_counts(self) -> None:
        header = SystemStateHeader(self.backend)
        try:
            now = [100.0]
            header.rec.clock = lambda: now[0]
            self.assertTrue(header.rec.isHidden())
            self.backend.set_state("TEACHING", teach_recording=True)
            self.assertFalse(header.rec.isHidden())
            self.assertIn("REC", header.rec.text())
            now[0] += 75.4
            header.rec._blink()
            self.assertIn("1:15", header.rec.text())
            self.assertFalse(header.rec.lit)
            self.backend.set_state("TEACHING", teach_recording=True)   # still the same take
            self.assertIn("1:15", header.rec.text())
            self.backend.set_state("TEACHING")
            self.assertTrue(header.rec.isHidden())
            self.assertFalse(header.rec.timer.isActive())
        finally:
            header.close()

    def test_header_shows_internal_stir_phase(self) -> None:
        header = SystemStateHeader(self.backend)
        try:
            self.backend.set_state(
                "READY",
                "STIRRING",
                operation_phase="MOVING_TO_STIR_START",
            )
            self.assertEqual(
                header.operation_phase_label.text(),
                "Phase: MOVING TO STIR START",
            )
            self.assertFalse(header.operation_phase_label.isHidden())

            self.backend.set_state("READY", "OVER_POT")
            self.assertTrue(header.operation_phase_label.isHidden())
        finally:
            header.close()

    def test_panel_has_no_lift_controls(self) -> None:
        self.assertFalse(hasattr(self.panel, "lift_dialog"))
        header = SystemStateHeader(self.backend)
        try:
            self.assertFalse(any("LIFT" in state for state in header.layer2_strip.pills))
            self.assertIn("MOVING_TO_HOME", header.layer2_strip.pills)
        finally:
            header.close()

    def test_initialize_and_enter_working_guards(self) -> None:
        self.backend.set_state("WAITING_MANUAL_INIT")
        self.assertTrue(self.panel.initialize_button.isEnabled())
        self.panel.initialize_button.click()
        self.panel.init_dialog.zero_button.click()
        self.assertEqual(self.backend.requests, ["CALIBRATING"])

        self.backend.set_state("STOWED")
        self.assert_click_requests(self.panel.enter_working_button, "READY")
        self.backend.set_state("READY", "IDLE")
        self.assert_click_blocked(self.panel.enter_working_button)

    def test_prep_click_from_idle_and_over_pot(self) -> None:
        for source in ("IDLE", "OVER_POT"):
            with self.subTest(source=source):
                self.backend.set_state("READY", source)
                self.assert_click_requests(self.panel.prep_button, "PREP_POSE")

        self.backend.set_state("READY", "PREP_POSE")
        self.assert_click_blocked(self.panel.prep_button)
        self.backend.set_state("READY", "IDLE", mode="MANUAL")
        self.assert_click_blocked(self.panel.prep_button)

    def test_over_pot_click_requires_prep_and_auto(self) -> None:
        self.backend.set_state("READY", "PREP_POSE")
        self.assert_click_requests(self.panel.over_pot_button, "OVER_POT")
        self.backend.set_state("READY", "IDLE")
        self.assert_click_blocked(self.panel.over_pot_button)
        self.backend.set_state("READY", "PREP_POSE", mode="MANUAL")
        self.assert_click_blocked(self.panel.over_pot_button)

    def test_stir_click_guards_and_stop(self) -> None:
        for tool in (0, 1):
            with self.subTest(tool=tool):
                self.backend.set_state("READY", "OVER_POT", tool=tool)
                self.assert_click_requests(self.panel.stir_button, "STIRRING")

        for tool in (2, 3):
            with self.subTest(tool=tool):
                self.backend.set_state("READY", "OVER_POT", tool=tool)
                self.assert_click_blocked(self.panel.stir_button)

        self.backend.set_state("READY", "OVER_POT", mode="MANUAL")
        self.assert_click_blocked(self.panel.stir_button)
        self.backend.set_state("READY", "STIRRING", tool=1)
        self.assert_click_requests(self.panel.stir_button, "OVER_POT")

    def test_stow_click_is_available_in_every_ready_substate(self) -> None:
        substates = (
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
        for substate in substates:
            with self.subTest(substate=substate):
                self.backend.set_state("READY", substate)
                self.assert_click_requests(self.panel.stow_button, "STOWED")

        self.backend.set_state("STOWED")
        self.assert_click_blocked(self.panel.stow_button)
        self.backend.set_state("READY", "IDLE", mode="MANUAL")
        self.assert_click_blocked(self.panel.stow_button)

    def test_mode_toggle_stable_state_matrix(self) -> None:
        for layer2, layer3 in (
            ("STOWED", None),
            ("READY", "IDLE"),
            ("READY", "PREP_POSE"),
            ("READY", "OVER_POT"),
            ("READY", "HOLDING_TOOL"),
        ):
            with self.subTest(layer2=layer2, layer3=layer3):
                self.backend.set_state(layer2, layer3)
                self.assert_click_requests(
                    self.panel.toggle_mode_button, "TOGGLE_MODE"
                )

        for layer2, layer3 in (
            ("CALIBRATING", None),
            ("MOVING_TO_HOME", None),
            ("WAITING_MANUAL_INIT", None),
            ("READY", "STIRRING"),
            ("READY", "DOCKING"),
        ):
            with self.subTest(layer2=layer2, layer3=layer3):
                self.backend.set_state(layer2, layer3)
                self.assert_click_blocked(self.panel.toggle_mode_button)

    def test_dock_and_undock_click_guards(self) -> None:
        self.backend.set_state("READY", "PREP_POSE", tool=0)
        for tool, button in self.panel.dock_buttons.items():
            self.assert_click_requests(button, f"APPROACHING_TOOL_{tool}")
        self.assert_click_blocked(self.panel.undock_button)

        for tool in (1, 2, 3):
            with self.subTest(tool=tool):
                self.backend.set_state("READY", "PREP_POSE", tool=tool)
                for button in self.panel.dock_buttons.values():
                    self.assert_click_blocked(button)
                self.assert_click_requests(
                    self.panel.undock_button, f"APPROACHING_TOOL_{tool}"
                )

        self.backend.set_state("READY", "PREP_POSE", mode="MANUAL")
        for button in self.panel.dock_buttons.values():
            self.assert_click_blocked(button)
        self.assert_click_blocked(self.panel.undock_button)


if __name__ == "__main__":
    unittest.main()


class EstopPanelReasonTest(unittest.TestCase):
    def test_reason_and_reset_hint_follow_calibration_state(self):
        from PySide6.QtWidgets import QApplication

        from kitchen_qt.backend.base import SystemStateSnapshot
        from kitchen_qt.ui import system_state_panels

        QApplication.instance() or QApplication([])

        class Backend:
            def request_estop(self):
                pass

            def reset_from_estop(self):
                pass

            def subscribe_state(self, callback):
                self.callback = callback

        panel = system_state_panels.EmergencyStopPanel(Backend())
        base = dict(layer2_state="EMERGENCY_STOP", layer3_state=None, current_tool=0,
                    mode="AUTO", emergency_stop=True)
        panel.update_state(SystemStateSnapshot(
            **base, estop_reason="stirring trajectory failed", calibration_valid=True))
        self.assertIn("stirring", panel.reason_label.text())
        self.assertIn("moves home", panel.reset_button.text())
        panel.update_state(SystemStateSnapshot(
            **base, estop_reason="drive feedback lost", drive_reinit_required=True))
        self.assertIn("re-init", panel.reset_button.text())
        panel.update_state(SystemStateSnapshot(
            layer2_state="READY", layer3_state="IDLE", current_tool=0, mode="AUTO",
            emergency_stop=False))
        self.assertEqual(panel.reason_label.text(), "")
