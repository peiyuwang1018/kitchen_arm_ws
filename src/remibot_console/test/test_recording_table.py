import math
from types import SimpleNamespace
import unittest

from remibot_console.recording_table import SegmentJointTable


def state(names, positions):
    return SimpleNamespace(name=names, position=positions, velocity=[], effort=[])


class RecordingTableTest(unittest.TestCase):
    def test_targets_only_apply_to_later_measurements_in_the_same_segment(self):
        table = SegmentJointTable(5)
        sample = state(["joint1"], [0.25])
        table.observe_state(0, True, sample)
        table.observe_command(["joint1"], [0.5])
        table.observe_state(0.1, True, sample)
        self.assertTrue(math.isnan(table.rows[0]["joint1_ref"]))
        self.assertEqual(table.rows[1]["joint1_ref"], 0.5)
        self.assertEqual(table.rows[1]["joint1_pos"], 0.25)
        table.clear()
        table.observe_state(0, True, sample)
        self.assertEqual(len(table.rows), 1)
        self.assertTrue(math.isnan(table.rows[0]["joint1_ref"]))

    def test_partial_commands_and_out_of_order_six_axis_feedback(self):
        table = SegmentJointTable(6)
        table.observe_command(["joint6", "joint1"], [0.8, 0.5])
        table.observe_command(["joint1"], [0.6])
        table.observe_state(0.2, True, state(["joint1", "joint6"], [0.3, 0.7]))
        row = table.rows[0]
        self.assertEqual((row["joint6_ref"], row["joint6_pos"]), (0.8, 0.7))
        self.assertEqual(row["joint1_ref"], 0.6)
        self.assertTrue(math.isnan(row["joint2_pos"]))
        self.assertTrue(math.isnan(row["joint6_eff"]))
        self.assertEqual(set(row), set(table.columns))

    def test_five_axis_schema_and_invalid_dof(self):
        table = SegmentJointTable(5)
        self.assertIn("joint5_pos", table.columns)
        self.assertNotIn("joint6_pos", table.columns)
        with self.assertRaises(ValueError):
            SegmentJointTable(7)
