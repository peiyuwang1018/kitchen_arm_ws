"""Offline tests for scripts/impedance_test.py (no ROS needed)."""

import io
import math
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[3] / "scripts"
sys.path.insert(0, str(SCRIPTS))

import gravity_hold_test as gh  # noqa: E402
import impedance_test as it  # noqa: E402


class ConfigTest(unittest.TestCase):
    def test_default_config_is_valid(self):
        cfg = it.load_config()
        self.assertEqual(cfg["pose"][1:4], gh.PREP[1:4])
        self.assertTrue(0 <= cfg["drag"]["alpha"] <= 1)
        self.assertEqual(cfg["payloads"][0][0], "link3")

    def test_friction_fraction_above_one_is_rejected(self):
        import re
        text = re.sub(r"friction_fraction: [0-9.]+", "friction_fraction: 1.2", it.CONFIG_FILE.read_text())
        with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as handle:
            handle.write(text)
        with self.assertRaises(ValueError):
            it.load_config(Path(handle.name))

    def test_dry_run_needs_no_hardware(self):
        out = io.StringIO()
        with redirect_stdout(out):
            self.assertEqual(it.main(["--dry-run"]), 0)
        self.assertIn("g_hat", out.getvalue())


class ConversionTest(unittest.TestCase):
    def setUp(self):
        self.motors = gh.load_motors()

    def test_j4_transmission_scales_gains_by_ratio_squared(self):
        kp, kd, limit = it.actuator_gains(self.motors, [10] * 5, [1] * 5, [2] * 5)
        self.assertAlmostEqual(kp[3], 10 * 1.5 ** 2)
        self.assertAlmostEqual(kd[3], 1.5 ** 2)
        self.assertAlmostEqual(limit[3], 3.0)
        self.assertEqual(kp[1], 10)

    def test_torque_and_position_round_trip_through_feedback_convention(self):
        tau_act = it.to_actuator(self.motors, tau=[0.1, 0.2, 0.3, 0.4, 0.5])
        q_act = it.to_actuator(self.motors, q=[0.1, 0.2, 0.3, 0.4, 0.5])
        for m, t, q, tj, qj in zip(self.motors, tau_act, q_act, [0.1, 0.2, 0.3, 0.4, 0.5], [0.1, 0.2, 0.3, 0.4, 0.5]):
            self.assertAlmostEqual(m["d"] * t / m["g"], tj)   # as the feedback is read back
            self.assertAlmostEqual(m["d"] * m["g"] * q, qj)
        self.assertAlmostEqual(tau_act[3], -0.6)  # J4: direction -1, ratio 1.5


class HelperTest(unittest.TestCase):
    def test_friction_deadband_ignores_rest_noise(self):
        ff = it.friction_ff([0.015, -0.02, 0.2], [0.91] * 3, 0.03, 0.7, 0.02)
        self.assertEqual(ff[0], 0.0)
        self.assertEqual(ff[1], 0.0)
        self.assertGreater(ff[2], 0.6)

    def test_friction_feedforward_is_smooth_and_bounded(self):
        ff = it.friction_ff([0.0, 0.01, 1.0, -1.0, 0.0], [1.0] * 5, 0.05, 0.5)
        self.assertEqual(ff[0], 0.0)
        self.assertLess(0, ff[1])
        self.assertLess(ff[1], 0.5)
        self.assertAlmostEqual(ff[2], 0.5, places=6)
        self.assertAlmostEqual(ff[3], -0.5, places=6)

    def test_range_and_clamp(self):
        ranges = [(-0.2, 0.2)] * 5
        self.assertEqual(it.outside_range((0.1, 0, 0, 0, 0), ranges), -1)
        self.assertEqual(it.outside_range((0, 0, 0.3, 0, 0), ranges), 2)
        self.assertEqual(it.outside_range((0, -0.3, 0, 0, 0), ranges), 1)

    def test_default_drag_range_keeps_the_forearm_clear_of_the_upper_arm(self):
        drag = it.load_config()["drag"]
        self.assertGreaterEqual(drag["range"][2][0] - drag["margin"], 0.14)

    def test_wall_pushes_back_only_past_an_end(self):
        ranges = [(0.2, 0.9)] * 3
        self.assertEqual(it.wall_torque([0.5, 0.95, 0.1], ranges, 10.0)[0], 0.0)
        self.assertAlmostEqual(it.wall_torque([0.5, 0.95, 0.1], ranges, 10.0)[1], -0.5)
        self.assertAlmostEqual(it.wall_torque([0.5, 0.95, 0.1], ranges, 10.0)[2], 1.0)
        self.assertEqual(it.outside_range([0.95], it.widen([(0.2, 0.9)], 0.06)), -1)
        self.assertEqual(it.outside_range([0.97], it.widen([(0.2, 0.9)], 0.06)), 0)
        self.assertEqual(it.clamp([5, -5, 1], [2, 2, 2]), [2, -2, 1])

    def test_dither_returns_to_pose_after_whole_periods(self):
        pose = (1.0, 0.5, 0.4, 0.0, 0.0)
        after = it.dither_target(pose, [0, 0.05, 0.05, 0.05, 0], 0.25, 4.0)
        for a, b in zip(after, pose):
            self.assertAlmostEqual(a, b, places=9)
        peak = it.dither_target(pose, [0, 0.05, 0.05, 0.05, 0], 0.25, 1.0)
        self.assertAlmostEqual(peak[1] - pose[1], 0.05)


class SummaryTest(unittest.TestCase):
    def test_reports_gravity_ratio_and_compensation(self):
        phases = [it.HoldPhase("ff on", 1.0, [0, 0.1, 0.05, 0, 0], [0, 1.0, 0.9, 0.07, 0]),
                  it.HoldPhase("ff off", 0.0, [0, 1.2, 0.95, 0.07, 0], [0, 1.0, 0.9, 0.07, 0])]
        text = "\n".join(it.hold_summary(phases))
        self.assertIn("measured/model 1.20", text)
        self.assertIn("92 % compensated", text)
        self.assertIn("joint4: gravity +0.07 N·m, too small", text)


class SwitchTest(unittest.TestCase):
    def test_switch_ceiling_covers_feedforward_plus_margin_only(self):
        for got, want in zip(it.switch_limits([0.0, 1.04, -0.9, 0.07, 0.0], [4, 6, 4, 2, 1.5]),
                             [0.6, 1.64, 1.5, 0.67, 0.6]):
            self.assertAlmostEqual(got, want)
        self.assertEqual(it.switch_limits([5.0], [4.0]), [4.0])

    def test_targets_are_never_repeated(self):
        self.assertGreater(it.JITTER, 0)
        self.assertLess(it.JITTER, 1e-3)


class CoupledRangeTest(unittest.TestCase):
    def setUp(self):
        self.drag = it.load_config()["drag"]

    def j4_low(self, j3):
        return it.drag_ranges((0.0, 0.8, j3, 0.0, 0.0), self.drag)[3][0]

    def test_j4_lower_end_follows_j3(self):
        self.assertAlmostEqual(self.j4_low(0.20), -0.60)
        self.assertAlmostEqual(self.j4_low(0.225), -0.85)
        self.assertAlmostEqual(self.j4_low(0.30), -1.35)
        self.assertAlmostEqual(self.j4_low(1.40), -1.65)
        # J3 past its own wall does not loosen J4: J3 is clamped first.
        self.assertAlmostEqual(self.j4_low(0.10), -0.60)

    def test_other_joints_untouched(self):
        ranges = it.drag_ranges((0.0, 0.8, 0.25, 0.0, 0.0), self.drag)
        for k in (0, 1, 2, 4):
            self.assertEqual(ranges[k], self.drag["range"][k])
        self.assertEqual(ranges[3][1], self.drag["range"][3][1])

    def test_widened_ranges_cover_over_pot_and_the_teach_pose(self):
        over_pot = (1.867, 1.553, 1.431, -1.414, 0.0)
        self.assertEqual(it.outside_range(over_pot, it.drag_ranges(over_pot, self.drag)), -1)
        for key in ("pose", "teach_pose"):
            pose = it.load_config()[key]
            self.assertEqual(it.outside_range(pose, it.drag_ranges(pose, self.drag)), -1)

    def test_folding_j3_with_the_wrist_down_is_outside(self):
        q = (0.0, 0.6, 0.25, -1.3, 0.0)
        self.assertEqual(it.outside_range(q, it.widen(it.drag_ranges(q, self.drag), self.drag["margin"])), 3)
        wall = it.wall_torque(q, it.drag_ranges(q, self.drag), self.drag["wall"])
        self.assertGreater(wall[3], 0.0)  # pushes the wrist up

    def test_drag_stays_inside_the_firmware_limits(self):
        fw = it.firmware_limits()
        self.assertAlmostEqual(fw[2][1], 2.127, places=3)   # where J3 went limp on 3 Dec
        self.assertAlmostEqual(fw[3][1], 1.146, places=3)
        for (lo, hi), (flo, fhi) in zip(self.drag["range"], fw):
            self.assertGreaterEqual(lo - self.drag["margin"], flo + it.FIRMWARE_CLEARANCE - 1e-9)
            self.assertLessEqual(hi + self.drag["margin"], fhi - it.FIRMWARE_CLEARANCE + 1e-9)

    def test_config_rejects_a_range_past_the_firmware_limit(self):
        text = it.CONFIG_FILE.read_text(encoding="utf-8").replace(
            "- [0.20, 2.00]             # J3", "- [0.20, 2.10]             # J3")
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "c.yaml"
            path.write_text(text, encoding="utf-8")
            with self.assertRaises(ValueError):
                it.load_config(path)

    def test_config_rejects_a_rising_table(self):
        text = (it.CONFIG_FILE.read_text(encoding="utf-8")
                .replace("- [0.30, -1.35]", "- [0.30, -0.20]"))
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "c.yaml"
            path.write_text(text, encoding="utf-8")
            with self.assertRaises(ValueError):
                it.load_config(path)


if __name__ == "__main__":
    unittest.main()
