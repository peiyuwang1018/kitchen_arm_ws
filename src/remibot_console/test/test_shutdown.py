"""Shut Down: state-machine rules, stop-script lookup and the console button."""

import tempfile
import unittest
from pathlib import Path
from unittest import mock

from PySide6.QtWidgets import QApplication, QMessageBox

from kitchen_qt.backend.base import SystemStateSnapshot
from kitchen_qt.ui.system_state_panels import StateControlPanel
from remibot_console.system_state_manager import DemoStateMachine, find_stop_script
from test_state_control_panel import RecordingStateBackend


def effects(result):
    return [effect.name for effect in result.effects]


class ShutdownStateMachineTest(unittest.TestCase):
    def setUp(self):
        self.m = DemoStateMachine()
        self.m.on_motors_ready(True)
        self.m.request_transition("CALIBRATING")
        self.m.on_calibration_complete(True)

    def test_from_stowed_stops_at_once_and_blocks_further_requests(self):
        result = self.m.request_transition("SHUTDOWN")
        self.assertTrue(result.accepted, result.reason)
        self.assertEqual(effects(result), ["SHUTDOWN"])
        self.assertTrue(self.m.snapshot()["shutting_down"])
        self.assertFalse(self.m.request_transition("READY").accepted)
        self.assertFalse(self.m.request_transition("TEACHING").accepted)
        # ESTOP stays available while the stack winds down.
        self.assertTrue(self.m.request_transition("EMERGENCY_STOP").accepted)

    def test_from_prep_pose_stows_first(self):
        self.m.request_transition("READY")
        self.m.request_transition("PREP_POSE")
        self.m.on_arm_motion_complete(True)
        self.assertEqual(self.m.layer3_state, "PREP_POSE")
        result = self.m.request_transition("SHUTDOWN")
        self.assertTrue(result.accepted, result.reason)
        self.assertEqual(effects(result), ["MOVE_JOINT_POSE"])
        self.assertEqual(result.effects[0].data["pose"], "home")
        self.assertEqual(self.m.layer2_state, "MOVING_TO_HOME")
        self.assertFalse(self.m.shutting_down)
        done = self.m.on_arm_motion_complete(True)
        self.assertEqual(self.m.layer2_state, "STOWED")
        self.assertEqual(effects(done), ["SHUTDOWN"])
        self.assertTrue(self.m.shutting_down)

    def test_from_estop_and_manual_init_stops_at_once(self):
        self.m.request_transition("EMERGENCY_STOP")
        result = self.m.request_transition("SHUTDOWN")
        self.assertTrue(result.accepted, result.reason)
        self.assertEqual(effects(result), ["SHUTDOWN"])
        self.assertIn("released", result.reason)
        fresh = DemoStateMachine()
        fresh.on_motors_ready(True)
        self.assertEqual(fresh.layer2_state, "WAITING_MANUAL_INIT")
        self.assertEqual(effects(fresh.request_transition("SHUTDOWN")), ["SHUTDOWN"])

    def test_from_idle_stows_first(self):
        self.m.request_transition("READY")
        result = self.m.request_transition("SHUTDOWN")
        self.assertEqual(effects(result), ["MOVE_JOINT_POSE"])

    def test_plain_stow_does_not_shut_down(self):
        self.m.request_transition("READY")
        self.m.request_transition("STOWED")
        done = self.m.on_arm_motion_complete(True)
        self.assertEqual(effects(done), [])
        self.assertFalse(self.m.shutting_down)

    def test_refused_away_from_home_and_prep(self):
        self.m.request_transition("READY")
        self.m.request_transition("PREP_POSE")
        self.assertFalse(self.m.request_transition("SHUTDOWN").accepted)  # still moving
        self.m.on_arm_motion_complete(True)
        self.m.request_transition("OVER_POT")
        self.m.on_arm_motion_complete(True)
        self.assertFalse(self.m.request_transition("SHUTDOWN").accepted)

    def test_refused_while_teaching_allowed_after_estop(self):
        # 4 Dec: ESTOP after a teaching fault left no way to stop the stack from the
        # console; it is allowed now, after a warning to support the arm.
        self.m.request_transition("TEACHING")
        self.m.on_teach_event("entered")
        self.assertFalse(self.m.request_transition("SHUTDOWN").accepted)
        self.m.request_estop("test")
        self.assertTrue(self.m.request_transition("SHUTDOWN").accepted)

    def test_estop_during_the_stow_cancels_the_shutdown(self):
        self.m.request_transition("READY")
        self.m.request_transition("SHUTDOWN")
        self.m.request_estop("operator")
        self.m.request_transition("RESET_ESTOP")  # calibrated: moves home again
        done = self.m.on_arm_motion_complete(True)
        self.assertEqual(self.m.layer2_state, "STOWED")
        self.assertEqual(effects(done), [])
        self.assertFalse(self.m.shutting_down)


class StopScriptLookupTest(unittest.TestCase):
    def test_found_from_the_source_tree_poses_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            ws = Path(tmp) / "ws"
            (ws / "scripts").mkdir(parents=True)
            (ws / "src/remibot_bringup/config").mkdir(parents=True)
            script = ws / "scripts" / "stop_kitchen_arm.sh"
            script.write_text("#!/bin/bash\n")
            poses = ws / "src/remibot_bringup/config/poses.yaml"
            poses.write_text("")
            self.assertEqual(find_stop_script(poses, home=Path(tmp) / "nohome"), script.resolve())

    def test_falls_back_to_home_workspace(self):
        with tempfile.TemporaryDirectory() as tmp:
            home = Path(tmp)
            script = home / "kitchen_arm_ws" / "scripts" / "stop_kitchen_arm.sh"
            script.parent.mkdir(parents=True)
            script.write_text("")
            self.assertEqual(find_stop_script("/nonexistent/poses.yaml", home=home), script)
            self.assertIsNone(find_stop_script("", home=home / "elsewhere"))


class ShutdownButtonTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.backend = RecordingStateBackend()
        self.panel = StateControlPanel(self.backend)

    def tearDown(self):
        self.panel.close()
        self.app.processEvents()

    def test_enabled_only_at_home_or_idle_or_prep(self):
        cases = [
            (("STOWED",), True),
            (("STOWED", None, 0, "MANUAL"), True),
            (("READY", "IDLE"), True),
            (("READY", "PREP_POSE"), True),
            (("READY", "PREP_POSE", 0, "MANUAL"), False),
            (("READY", "OVER_POT"), False),
            (("READY", "STIRRING"), False),
            (("READY", "REPLAYING"), False),
            (("TEACHING",), False),
            (("MOVING_TO_HOME",), False),
            (("EMERGENCY_STOP",), True),
            (("WAITING_MANUAL_INIT",), True),
        ]
        for args, expected in cases:
            with self.subTest(args=args):
                self.backend.set_state(*args)
                self.assertEqual(self.panel.shutdown_button.isEnabled(), expected)

    def test_disabled_while_shutting_down(self):
        snap = SystemStateSnapshot("STOWED", None, 0, "AUTO", False, shutting_down=True)
        self.assertFalse(StateControlPanel.can_shut_down(snap))

    def test_click_asks_first(self):
        self.backend.set_state("STOWED")
        with mock.patch.object(QMessageBox, "question", return_value=QMessageBox.StandardButton.Cancel):
            self.panel.shutdown_button.click()
        self.assertEqual(self.backend.requests, [])
        with mock.patch.object(QMessageBox, "question", return_value=QMessageBox.StandardButton.Yes):
            self.panel.shutdown_button.click()
        self.assertEqual(self.backend.requests, ["SHUTDOWN"])


if __name__ == "__main__":
    unittest.main()
