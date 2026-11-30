"""Feedback health, torque display and recording controls (no ROS required)."""

import math
import tempfile
import unittest
from pathlib import Path

import yaml
from PySide6.QtCore import QObject, Signal
from PySide6.QtWidgets import QApplication

from kitchen_qt.config import JOINTS
from kitchen_qt.feedback import (
    classify_feedback,
    is_static,
    load_gravity_model,
    torque_rows,
    write_segment_notes,
)
from kitchen_qt.models import JointState
from kitchen_qt.ui.feedback_panel import FeedbackTorquePanel
from kitchen_qt.ui.history_panel import HistoryPanel


def joints(position=0.0, velocity=0.0, effort=0.0):
    return {j: JointState(position=position, velocity=velocity, effort=effort) for j in JOINTS}


class ClassifyFeedbackTest(unittest.TestCase):
    def verdict(self, **overrides):
        args = dict(live=True, joint_state_age=0.05, health={"state": "ok"}, health_age=0.1)
        args.update(overrides)
        return classify_feedback(**args)

    def test_mock_is_not_applicable(self):
        self.assertEqual(self.verdict(live=False).level, "na")

    def test_ok_when_bridge_and_joint_states_are_fresh(self):
        self.assertEqual(self.verdict().level, "ok")

    def test_bridge_reports_take_priority(self):
        missing = self.verdict(health={"state": "missing", "missing": ["joint5"]})
        self.assertEqual(missing.level, "error")
        self.assertIn("J5", missing.text)
        stale = self.verdict(health={"state": "stale", "stale": ["joint1", "joint2"]})
        self.assertIn("J1,J2", stale.text)
        zero = self.verdict(health={"state": "all_zero"})
        self.assertEqual(zero.level, "error")
        self.assertIn("all-zero", zero.text)

    def test_stale_or_absent_joint_states(self):
        self.assertEqual(self.verdict(joint_state_age=None).text, "No feedback")
        self.assertIn("stale", self.verdict(joint_state_age=0.8).text)

    def test_old_bridge_status_is_ignored(self):
        verdict = self.verdict(health={"state": "all_zero"}, health_age=5.0)
        self.assertEqual(verdict.level, "info")

    def test_simulation_without_bridge_is_info(self):
        verdict = self.verdict(health=None, health_age=None)
        self.assertEqual(verdict.level, "info")
        self.assertEqual(verdict.text, "Feedback partial")
        self.assertIn("/arm/feedback_status is absent", verdict.detail)


class TorqueRowsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model, cls.description = load_gravity_model()

    def test_workspace_gravity_model_loads(self):
        self.assertIsNotNone(self.model, self.description)
        self.assertIn("kitchen_arm.urdf", self.description)

    def test_home_pose_matches_model_cli_values(self):
        rows, error = torque_rows(joints(), self.model, measured_available=True)
        self.assertEqual(error, "")
        by_joint = {row.joint: row for row in rows}
        self.assertAlmostEqual(by_joint["J2"].model, 1.2001, places=3)
        self.assertAlmostEqual(by_joint["J3"].model, 0.7503, places=3)
        self.assertAlmostEqual(by_joint["J2"].residual, -by_joint["J2"].model)

    def test_measured_hidden_when_feedback_invalid(self):
        rows, _ = torque_rows(joints(effort=1.0), self.model, measured_available=False)
        self.assertTrue(all(row.measured is None and row.residual is None for row in rows))

    def test_non_finite_position_reports_model_error(self):
        state = joints()
        state["J3"] = JointState(position=math.nan)
        rows, error = torque_rows(state, self.model, measured_available=True)
        self.assertIn("joint3", error)
        self.assertTrue(all(row.model is None for row in rows))

    def test_missing_model_still_shows_measurement(self):
        rows, error = torque_rows(joints(effort=0.5), None, measured_available=True)
        self.assertEqual(error, "")
        self.assertTrue(all(row.model is None and row.measured == 0.5 for row in rows))

    def test_static_hold_uses_velocity_tolerance(self):
        rows, _ = torque_rows(joints(velocity=0.01), None, True)
        self.assertTrue(is_static(rows))
        rows, _ = torque_rows(joints(velocity=0.05), None, True)
        self.assertFalse(is_static(rows))


class SegmentNotesTest(unittest.TestCase):
    def test_notes_replace_only_notes_field(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "metadata.yaml"
            path.write_text("segment_id: abc\ntrigger: manual\nnotes: ''\n", encoding="utf-8")
            write_segment_notes(Path(tmp), "J2=0.6 from below, 0.5 kg on link3")
            document = yaml.safe_load(path.read_text(encoding="utf-8"))
            self.assertEqual(document["segment_id"], "abc")
            self.assertEqual(document["trigger"], "manual")
            self.assertEqual(document["notes"], "J2=0.6 from below, 0.5 kg on link3")
            self.assertEqual(list(document), ["segment_id", "trigger", "notes"])


class FakeBackend(QObject):
    segment_service_result = Signal(str, bool, str)
    name = "fake"

    def __init__(self):
        super().__init__()
        self.requests = []

    def request_segment(self, action):
        self.requests.append(action)
        self.segment_service_result.emit(action, True, f"{action} ok")


class WidgetTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_panel_shows_model_and_measurement(self):
        panel = FeedbackTorquePanel(live_ros=True)
        try:
            snapshot = {
                "joints": joints(effort=0.4),
                "joint_state_age": 0.05,
                "feedback_health": {"state": "ok"},
                "feedback_health_age": 0.1,
            }
            panel.update_robot_state(snapshot)
            self.assertEqual(panel.verdict.level, "ok")
            self.assertEqual(panel.table.item(1, 3).text(), "+0.400")
            self.assertEqual(panel.table.item(1, 4).text(), "+1.200")
            self.assertEqual(panel.table.item(1, 5).text(), "-0.800")
            self.assertIn("Still hold: yes", panel.hold_label.text())
        finally:
            panel.close()

    def test_panel_hides_measurement_on_all_zero(self):
        panel = FeedbackTorquePanel(live_ros=True)
        try:
            panel.update_robot_state({
                "joints": joints(),
                "joint_state_age": 0.05,
                "feedback_health": {"state": "all_zero"},
                "feedback_health_age": 0.1,
            })
            self.assertEqual(panel.verdict.level, "error")
            self.assertEqual(panel.table.item(1, 3).text(), "--")
            self.assertEqual(panel.table.item(1, 4).text(), "+1.200")
        finally:
            panel.close()

    def test_panel_survives_missing_model(self):
        panel = FeedbackTorquePanel(live_ros=False, model_loader=lambda: (None, "not found"))
        try:
            panel.update_robot_state({"joints": joints()})
            self.assertIn("Model unavailable", panel.model_label.text())
            self.assertEqual(panel.table.item(1, 4).text(), "--")
        finally:
            panel.close()

    def make_segment(self, root: Path) -> Path:
        segment = root / "2026-11-29T10-00-00_manual_abc"
        segment.mkdir()
        (segment / "segment.mcap").write_bytes(b"")
        (segment / "metadata.yaml").write_text(
            "segment_id: abc\nstart_time_iso: '2026-11-29T10:00:00+01:00'\n"
            "duration_sec: 12.5\ntrigger: manual\nmotors_ready_at_start: true\nnotes: ''\n",
            encoding="utf-8",
        )
        return segment

    def test_history_recording_buttons_and_notes(self):
        backend = FakeBackend()
        with tempfile.TemporaryDirectory() as tmp:
            segment = self.make_segment(Path(tmp))
            panel = HistoryPanel(recordings_dir=Path(tmp), backend=backend)
            try:
                panel.start_segment_button.click()
                self.assertEqual(backend.requests, ["start"])
                self.assertIn("start ok", panel.recording_status.text())
                panel.end_segment_button.click()
                self.assertEqual(backend.requests, ["start", "end"])

                self.assertFalse(panel.save_notes_button.isEnabled())
                panel.segment_table.selectRow(0)
                self.app.processEvents()
                self.assertTrue(panel.gravity_button.isEnabled())
                self.assertTrue(panel.save_notes_button.isEnabled())
                panel.notes_edit.setText("pose J2=0.3, from above")
                panel.save_notes_button.click()
                document = yaml.safe_load((segment / "metadata.yaml").read_text(encoding="utf-8"))
                self.assertEqual(document["notes"], "pose J2=0.3, from above")
                self.assertIn("gravity_replay.py", panel.gravity_command(segment)[1])
            finally:
                panel.close()

    def test_history_without_backend_disables_recording(self):
        with tempfile.TemporaryDirectory() as tmp:
            panel = HistoryPanel(recordings_dir=Path(tmp))
            try:
                self.assertFalse(panel.start_segment_button.isEnabled())
                self.assertFalse(panel.end_segment_button.isEnabled())
            finally:
                panel.close()


if __name__ == "__main__":
    unittest.main()


class MissingEffortVerdictTest(unittest.TestCase):
    def test_missing_effort_is_reported_not_ok(self):
        from kitchen_qt.feedback import classify_feedback

        verdict = classify_feedback(
            live=True,
            joint_state_age=0.01,
            health={"state": "ok", "missing": [], "stale": [], "effort_missing": ["joint2"]},
            health_age=0.1,
        )
        self.assertNotEqual(verdict.level, "ok")
        self.assertIn("Torque missing", verdict.text)
