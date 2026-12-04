"""Offline tests for the console's trajectory library tab."""

import sys
import tempfile
import time
import unittest
from pathlib import Path

from PySide6.QtWidgets import QApplication

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from kitchen_qt.backend.base import SystemStateSnapshot  # noqa: E402
from kitchen_qt.ui.trajectory_library_panel import TrajectoryLibraryPanel  # noqa: E402
from remibot_console import teach_recording as tr  # noqa: E402
from test_state_control_panel import RecordingStateBackend  # noqa: E402


def demo(n=300):
    return [(k * 0.01, (0.0, 0.5 + 0.3 * k / n, 0.4, 0.0, 0.0), (0.0, 0.1, 0.0, 0.0, 0.0),
             (0.0, 0.5, 0.9, 0.0, 0.0)) for k in range(n)]


class LibraryPanelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)
        tr.save_recording(demo(), self.dir, name="teach_a", events=[(1.0, "CATCH", "joint2")])
        time.sleep(0.01)
        tr.save_recording(demo(), self.dir, name="teach_b", title="stir once")
        self.backend = RecordingStateBackend()
        self.panel = TrajectoryLibraryPanel(self.backend, self.dir)
        self.panel.ask_for_title = False

    def tearDown(self):
        self.panel.deleteLater()
        self.tmp.cleanup()

    def select(self, name):
        row = [e.name for e in self.panel.entries].index(name)
        self.panel.table.selectRow(row)

    def test_lists_newest_first_with_titles(self):
        self.assertEqual([e.name for e in self.panel.entries], ["teach_b", "teach_a"])
        self.assertEqual(self.panel.table.item(0, 0).text(), "stir once")
        self.assertEqual(self.panel.table.item(1, 0).text(), "teach_a")
        self.select("teach_a")
        self.assertEqual(self.panel.info["events"].text(), "1 × catch")
        self.assertIn("velocities, torques", self.panel.info["data"].text())
        self.assertTrue(self.panel.replay_ok)

    def test_preview_sends_the_replay_points_in_any_state(self):
        self.select("teach_a")
        self.assertTrue(self.panel.preview_button.isEnabled())
        self.assertTrue(self.panel.preview_selected())
        names, times, positions = self.backend.previews[-1]
        self.assertEqual(names, list(tr.JOINTS))
        self.assertAlmostEqual(times[1] - times[0], tr.REPLAY_DT_SEC)
        self.assertEqual([t for t, _ in tr.replay_points(self.panel.selected)], times)
        self.assertIn("preview sent", self.panel.result_label.text())

    def test_replay_cursor_sweeps_while_the_trajectory_runs(self):
        now = [1000.0]
        self.panel.clock = lambda: now[0]
        self.select("teach_b")                       # another recording on display
        snap = lambda phase, name="teach_a": SystemStateSnapshot(
            "READY", "REPLAYING", 0, "AUTO", False, operation_phase=phase, replay_name=name, replay_lead_in=0.5)
        self.panel.update_state(snap("REPLAY_APPROACH"))
        self.assertIsNone(self.panel.plot.cursor)
        self.panel.update_state(snap("REPLAY_RUN"))
        self.assertEqual(self.panel.selected_entry().name, "teach_a")   # follows the replay
        rec = self.panel.selected
        first, last, duration = tr.replay_timing(rec)
        self.assertAlmostEqual(self.panel.plot.cursor, first)            # still in the lead-in
        now[0] += 0.5 + duration / 2
        self.panel._sweep()
        self.assertAlmostEqual(self.panel.plot.cursor, (first + last) / 2, places=3)
        self.assertIn("replaying", self.panel.plot.cursor_label)
        now[0] += duration
        self.panel._sweep()
        self.assertAlmostEqual(self.panel.plot.cursor, last)
        self.panel.update_state(snap("REPLAY_RETRACT"))
        self.assertIsNone(self.panel.plot.cursor)
        self.assertFalse(self.panel._replay_timer.isActive())

    def test_replay_only_from_prep_in_auto_and_sends_the_id(self):
        self.select("teach_a")
        self.assertFalse(self.panel.replay_button.isEnabled())
        self.backend.set_state("READY", "PREP_POSE")
        self.assertTrue(self.panel.replay_button.isEnabled())
        self.backend.set_state("READY", "PREP_POSE", mode="MANUAL")
        self.assertFalse(self.panel.replay_button.isEnabled())
        self.backend.set_state("READY", "PREP_POSE")
        self.panel.replay_selected()
        self.assertEqual((self.backend.requests[-1], self.backend.names[-1]), ("REPLAYING", "teach_a"))

    def test_title_edit_and_trash_keep_the_data(self):
        before = tr.load_recording(self.dir / "teach_a.json").positions
        self.assertTrue(self.panel.apply_info("teach_a", "lift lid", "slow"))
        self.assertEqual(tr.load_recording(self.dir / "teach_a.json").positions, before)
        self.assertIn("lift lid", [self.panel.table.item(r, 0).text() for r in range(2)])
        self.assertFalse(self.panel.apply_info("teach_a", "  ", ""))
        self.assertTrue(self.panel.delete("teach_b"))
        self.assertEqual([e.name for e in self.panel.entries], ["teach_a"])
        self.assertTrue((self.dir / tr.TRASH / "teach_b.json").is_file())

    def test_new_recording_is_selected_for_naming(self):
        self.backend.set_state("TEACHING", teach_recording=True)
        tr.save_recording(demo(), self.dir, name="teach_c")
        self.backend.set_state("TEACHING", teach_recording=False)
        self.panel.refresh()
        self.assertEqual(self.panel.selected_entry().name, "teach_c")
        self.assertIsNone(self.panel._recording_stopped_at)

    def test_unreadable_and_motionless_files(self):
        (self.dir / "broken.json").write_text("{")
        tr.save_recording([(k * 0.01, (0, 0.5, 0.5, 0, 0)) for k in range(50)], self.dir, name="still")
        self.panel.refresh()
        self.select("broken")
        self.assertFalse(self.panel.edit_button.isEnabled())
        self.select("still")
        self.backend.set_state("READY", "PREP_POSE")
        self.assertFalse(self.panel.replay_button.isEnabled())
        self.assertIn("not possible", self.panel.info["replay"].text())


if __name__ == "__main__":
    unittest.main()
