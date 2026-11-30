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
            efforts=[0.05, 1.5, 0.03, 0.02, 0.01],
        )
        state, reason = self.cache.complete_state(10.49)
        self.assertEqual(reason, "")
        names, positions, velocities, efforts = state
        self.assertEqual(names, ["joint1", "joint2", "joint3", "joint4", "joint5"])
        for actual, expected in zip(positions, [0.1, 0.2, 0.3, -0.6, 0.5]):
            self.assertAlmostEqual(actual, expected)
        for actual, expected in zip(velocities, [1.0, 2.0, 3.0, -6.0, 5.0]):
            self.assertAlmostEqual(actual, expected)
        # Virtual work: J4 joint torque is -tau_act / 1.5.
        for actual, expected in zip(efforts, [0.01, 0.02, 0.03, -1.0, 0.05]):
            self.assertAlmostEqual(actual, expected)

    def test_effort_mapping_preserves_power(self):
        self.cache.ingest(["Joint 14"], [0.2], [0.3], received_at=0.0, efforts=[0.9])
        sample = self.cache.samples["joint4"]
        motor_power = 0.9 * 0.3
        self.assertAlmostEqual(sample.effort * sample.velocity, motor_power)

    def test_missing_effort_is_unknown_not_zero(self):
        import math

        self.cache.ingest(["Joint 11"], [0.1], [0.0], received_at=0.0)
        self.assertTrue(math.isnan(self.cache.samples["joint1"].effort))

    def test_health_lists_missing_effort_and_measured_zero_stays_zero(self):
        names = [f"Joint {motor_id}" for motor_id in range(11, 16)]
        self.cache.ingest(names, [0.1] * 5, [0.0] * 5, received_at=0.0)
        health = self.cache.health(0.01)
        self.assertEqual(health["state"], "ok")
        self.assertEqual(len(health["effort_missing"]), 5)
        self.cache.ingest(names, [0.1] * 5, [0.0] * 5, received_at=0.02, efforts=[0.0] * 5)
        health = self.cache.health(0.03)
        self.assertEqual(health["effort_missing"], [])
        self.assertEqual(self.cache.samples["joint1"].effort, 0.0)

    def test_missing_effort_with_zero_position_still_flags_all_zero(self):
        names = [f"Joint {motor_id}" for motor_id in range(11, 16)]
        self.cache.ingest(names, [0.0] * 5, [0.0] * 5, received_at=0.0)
        self.assertEqual(self.cache.health(0.01)["state"], "all_zero")

    def test_health_reports_missing_stale_all_zero_and_ok(self):
        names = [f"Joint {motor_id}" for motor_id in range(11, 16)]
        self.assertEqual(self.cache.health(0.0)["state"], "missing")
        self.cache.ingest(names[:4], [0.1] * 4, [0.0] * 4, received_at=0.0, efforts=[0.1] * 4)
        health = self.cache.health(0.1)
        self.assertEqual(health["state"], "missing")
        self.assertEqual(health["missing"], ["joint5"])
        self.cache.ingest(names, [0.1] * 5, [0.0] * 5, received_at=1.0, efforts=[0.1] * 5)
        self.assertEqual(self.cache.health(1.1)["state"], "ok")
        self.assertEqual(self.cache.health(1.6)["state"], "stale")
        self.cache.ingest(names, [0.0] * 5, [0.0] * 5, received_at=2.0, efforts=[0.0] * 5)
        health = self.cache.health(2.1)
        self.assertEqual(health["state"], "all_zero")
        self.assertAlmostEqual(health["max_age_sec"], 0.1)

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
