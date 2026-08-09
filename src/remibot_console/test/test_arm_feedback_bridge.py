from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
import sys
import unittest


SCRIPT_PATH = (
    Path(__file__).resolve().parents[3] / "scripts" / "arm_feedback_bridge.py"
)


def load_bridge_module():
    spec = spec_from_file_location("arm_feedback_bridge_test_module", SCRIPT_PATH)
    module = module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


bridge = load_bridge_module()


class FeedbackBridgeTest(unittest.TestCase):
    def setUp(self):
        self.mapping = {
            motor_id: {
                "joint_name": f"joint{motor_id - 10}",
                "direction": -1.0 if motor_id == 14 else 1.0,
                "gear_ratio": 1.5 if motor_id == 14 else 1.0,
            }
            for motor_id in range(11, 16)
        }
        self.cache = bridge.FeedbackCache(self.mapping)

    def test_motor_name_parser_accepts_candle_format_only(self):
        self.assertEqual(bridge.feedback_motor_id("Joint 11"), 11)
        self.assertEqual(bridge.feedback_motor_id("joint 15"), 15)
        self.assertIsNone(bridge.feedback_motor_id("joint1"))
        self.assertIsNone(bridge.feedback_motor_id("11"))

    def test_complete_fresh_feedback_is_mapped_in_joint_order(self):
        self.cache.ingest(
            ["Joint 15", "Joint 14", "Joint 13", "Joint 12", "Joint 11"],
            [0.5, 0.4, 0.3, 0.2, 0.1],
            [5.0, 4.0, 3.0, 2.0, 1.0],
            received_at=10.0,
        )
        state, reason = self.cache.complete_state(10.49)
        self.assertEqual(reason, "")
        names, positions, velocities = state
        self.assertEqual(names, ["joint1", "joint2", "joint3", "joint4", "joint5"])
        for actual, expected in zip(positions, [0.1, 0.2, 0.3, -0.6, 0.5]):
            self.assertAlmostEqual(actual, expected)
        for actual, expected in zip(velocities, [1.0, 2.0, 3.0, -6.0, 5.0]):
            self.assertAlmostEqual(actual, expected)

    def test_missing_or_stale_axis_blocks_entire_frame(self):
        self.cache.ingest(
            ["Joint 11", "Joint 12", "Joint 13", "Joint 14"],
            [0.1, 0.2, 0.3, 0.4],
            [],
            received_at=10.0,
        )
        state, reason = self.cache.complete_state(10.1)
        self.assertIsNone(state)
        self.assertIn("joint5", reason)

        self.cache.ingest(["Joint 15"], [0.5], [], received_at=10.2)
        state, reason = self.cache.complete_state(10.51)
        self.assertIsNone(state)
        self.assertIn("joint1", reason)
        self.assertIn("超时", reason)

    def test_duplicate_motor_name_uses_first_sample(self):
        self.cache.ingest(
            ["Joint 11", "Joint 11"], [0.25, 99.0], [], received_at=1.0
        )
        self.assertEqual(self.cache.samples["joint1"].position, 0.25)


if __name__ == "__main__":
    unittest.main()
