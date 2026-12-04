"""Offline tests for the console's trajectory editor tab and its wiring."""

import os
import sys
import tempfile
import time
import unittest
from pathlib import Path

from PySide6.QtWidgets import QApplication

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from kitchen_qt.app import build_parser, editor_enabled, operator_mode  # noqa: E402
from kitchen_qt.ui.trajectory_editor_panel import TrajectoryEditorPanel  # noqa: E402
from kitchen_qt.ui.trajectory_library_panel import TrajectoryLibraryPanel  # noqa: E402
from remibot_console import teach_recording as tr  # noqa: E402
from test_trajectory_edit import demo  # noqa: E402


class EditorPanelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)
        tr.save_recording(demo(), self.dir, name="teach_a", title="pour")
        self.panel = TrajectoryEditorPanel(self.dir)
        self.panel.confirm_discard = False
        self.saved = []
        self.panel.saved.connect(self.saved.append)

    def tearDown(self):
        self.panel.deleteLater()
        self.tmp.cleanup()

    def test_starts_empty_with_the_library_in_the_list(self):
        self.assertIsNone(self.panel.base)
        self.assertEqual(self.panel.source_combo.count(), 1)
        self.assertFalse(self.panel.save_button.isEnabled())
        self.assertFalse(self.panel.smooth_button.isEnabled())

    def test_open_edit_and_save_a_version(self):
        self.assertTrue(self.panel.open_recording("teach_a"))
        self.assertEqual(self.panel.title_edit.text(), "pour (edited)")
        self.assertTrue(self.panel.save_button.isEnabled())
        self.panel.shorten_pauses()
        self.panel.smooth()
        self.assertEqual([op["op"] for op in self.panel.ops], ["cut_pauses", "smooth"])
        self.assertLess(self.panel.track.duration, 6.0)
        self.assertEqual(self.panel.ops_list.count(), 2)
        self.assertIn("replays in", self.panel.summary_label.text())
        path = self.panel.save()
        self.assertEqual(path.stem, "teach_a_v1")
        self.assertEqual(self.saved, ["teach_a_v1"])
        self.assertFalse(self.panel.dirty)
        version = tr.load_recording(path)
        self.assertEqual(version.meta["derived_from"], "teach_a")
        self.assertEqual(len(version.meta["edits"]), 2)
        ok, msg, _ = tr.check_replay(version)
        self.assertTrue(ok, msg)
        # the raw recording is untouched
        self.assertEqual(tr.load_recording(self.dir / "teach_a.json").title, "pour")
        # reopening the version brings back its edits on the raw data
        self.assertTrue(self.panel.open_recording("teach_a_v1"))
        self.assertEqual(self.panel.source.name, "teach_a")
        self.assertEqual(len(self.panel.ops), 2)
        self.assertEqual(self.panel.title_edit.text(), "pour (edited)")

    def test_selection_tools(self):
        self.panel.open_recording("teach_a")
        self.assertFalse(self.panel.cut_button.isEnabled())
        self.panel.lanes.set_selection((2.0, 6.0))
        self.assertAlmostEqual(self.panel.sel_start.value(), 2.0)
        self.assertTrue(self.panel.cut_button.isEnabled())
        before = self.panel.track.duration
        self.panel.cut_selection()
        self.assertLess(self.panel.track.duration, before - 3.0)
        self.assertIsNone(self.panel.lanes.selection)
        self.panel.sel_start.setValue(0.5)
        self.panel.sel_end.setValue(3.0)
        self.panel.keep_selection()
        self.assertAlmostEqual(self.panel.track.duration, 2.5, places=2)
        self.panel.undo()
        self.panel.undo()
        self.assertEqual(self.panel.ops, [])
        self.assertAlmostEqual(self.panel.track.duration, before)

    def test_bad_edit_is_not_applied(self):
        self.panel.open_recording("teach_a")
        self.panel.lanes.set_selection((0.0, 0.05))
        self.panel.keep_selection()           # trim shorter than 0.1 s
        self.assertEqual(self.panel.ops, [])
        self.assertIn("Not applied", self.panel.status_label.text())

    def test_errors_block_saving(self):
        samples = [(t, (q[0], q[1], 2.17, q[3], q[4])) for t, q in demo()]
        tr.save_recording(samples, self.dir, name="teach_far")
        self.panel.open_recording("teach_far")
        self.assertFalse(self.panel.result.ok)
        self.assertFalse(self.panel.save_button.isEnabled())
        self.assertIn("Error", self.panel.issues_label.text())
        self.assertIsNone(self.panel.save())

    def test_freeze_marks_the_lane(self):
        self.panel.open_recording("teach_a")
        self.panel.freeze_joint.setCurrentIndex(1)
        self.panel.freeze()
        self.assertEqual(self.panel.lanes.frozen, {1})
        self.assertEqual(float(self.panel.track.q[:, 1].max() - self.panel.track.q[:, 1].min()), 0.0)

    def test_preview_in_rviz(self):
        self.assertTrue(self.panel.preview_button.isHidden())
        sent = []
        panel = TrajectoryEditorPanel(self.dir, preview=lambda n, t, q: (sent.append((n, t, q)) or True, "sent"))
        self.assertFalse(panel.preview_button.isHidden())
        self.assertFalse(panel.preview_button.isEnabled())
        panel.open_recording("teach_a")
        panel.shorten_pauses()
        self.assertTrue(panel.preview_in_rviz())
        names, times, positions = sent[-1]
        self.assertEqual(names, list(tr.JOINTS))
        self.assertAlmostEqual(times[1] - times[0], tr.REPLAY_DT_SEC)
        self.assertLess(times[-1], panel.result.track.duration + 1e-6)
        self.assertEqual(panel.preview_label.text(), "sent")
        panel.smooth()
        self.assertEqual(panel.preview_label.text(), "")
        panel.deleteLater()

    def test_preview_shows_a_failing_version_too(self):
        samples = [(t, (q[0], q[1], 2.17, q[3], q[4])) for t, q in demo()]
        tr.save_recording(samples, self.dir, name="teach_far")
        sent = []
        panel = TrajectoryEditorPanel(self.dir, preview=lambda n, t, q: (sent.append(t) or True, "sent"))
        panel.open_recording("teach_far")
        self.assertTrue(panel.preview_in_rviz())
        self.assertIn("checks failed", panel.preview_label.text())
        panel.deleteLater()

    def test_collision_text(self):
        text = TrajectoryEditorPanel.collision_text(
            {"ok": True, "margin": 0.01, "closest": [{"pair": "link2-link4", "distance": 0.036, "at": 62.5}],
             "not_covered": "gripper"})
        self.assertIn("Clear: closest link2-link4 36 mm at 62.5 s", text)
        self.assertIn("not possible", TrajectoryEditorPanel.collision_text({"error": "needs: pip"}))


class WiringTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_library_edit_button_only_with_editor(self):
        with tempfile.TemporaryDirectory() as tmp:
            tr.save_recording(demo(), Path(tmp), name="teach_a")
            time.sleep(0.01)
            library = TrajectoryLibraryPanel(None, Path(tmp))
            self.assertTrue(library.open_editor_button.isHidden())
            asked = []
            library.edit_requested.connect(asked.append)
            library.set_editor_available(True)
            self.assertFalse(library.open_editor_button.isHidden())
            library.open_editor_button.click()
            self.assertEqual(asked, ["teach_a"])
            library.deleteLater()

    def test_no_editor_switch(self):
        self.assertTrue(build_parser().parse_args(["--no-editor"]).no_editor)
        self.assertTrue(build_parser().parse_args(["--legacy-workbench"]).legacy_workbench)
        self.assertFalse(build_parser().parse_args([]).legacy_workbench)
        self.assertTrue(operator_mode("ros2_state", False))
        self.assertTrue(operator_mode("mock", False))
        self.assertFalse(operator_mode("ros2", False))
        self.assertFalse(operator_mode("ros2_state", True))
        old = os.environ.pop("REMIBOT_EDITOR", None)
        try:
            self.assertTrue(editor_enabled(False))
            self.assertFalse(editor_enabled(True))
            os.environ["REMIBOT_EDITOR"] = "0"
            self.assertFalse(editor_enabled(False))
        finally:
            os.environ.pop("REMIBOT_EDITOR", None)
            if old is not None:
                os.environ["REMIBOT_EDITOR"] = old


if __name__ == "__main__":
    unittest.main()
