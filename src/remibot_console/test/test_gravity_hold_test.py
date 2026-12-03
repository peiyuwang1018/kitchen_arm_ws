"""Offline tests for scripts/gravity_hold_test.py (no ROS needed)."""

import io
import math
import subprocess
import sys
import unittest
from contextlib import redirect_stdout
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[3] / "scripts"
sys.path.insert(0, str(SCRIPTS))

import gravity_hold_test as gh  # noqa: E402
import gravity_model as gm  # noqa: E402


class PlanTest(unittest.TestCase):
    def setUp(self):
        self.poses, self.joint1, self.delta = gh.load_poses()

    def test_default_pose_file_is_valid(self):
        self.assertGreaterEqual(len(self.poses), 2)
        for pose in self.poses.values():
            self.assertEqual(pose[0], self.joint1)
            self.assertEqual(pose[4], 0.0)

    def test_route_starts_and_ends_at_home_and_turns_j1_at_prep(self):
        plan = gh.build_plan(self.poses, self.joint1, self.delta)
        moves = [s for s in plan if s.kind == "move"]
        self.assertEqual(moves[0].target, gh.PREP)
        self.assertEqual(moves[1].target, gh.with_joint1(gh.PREP, self.joint1))
        self.assertEqual(moves[-1].target, gh.HOME)
        self.assertEqual(moves[-2].target, gh.PREP)
        # J1 only changes on the prep rotation segments.
        previous = gh.HOME
        for step in moves:
            if step.target[0] != previous[0]:
                self.assertEqual(step.target[1:], gh.PREP[1:], step.label)
            previous = step.target

    def test_each_pose_is_held_from_both_sides_after_an_offset_approach(self):
        plan = gh.build_plan(self.poses, self.joint1, self.delta)
        for name, pose in self.poses.items():
            holds = [i for i, s in enumerate(plan) if s.kind == "hold" and s.label == name]
            self.assertEqual([plan[i].side for i in holds], ["+", "-"])
            for i, sign in zip(holds, (+1, -1)):
                approach = plan[i - 2].target
                for k in gh.OFFSET_JOINTS:
                    self.assertAlmostEqual(approach[k] - pose[k], sign * self.delta, places=9)

    def test_offsets_are_clamped_to_limits(self):
        low = gh.offset_pose((0.0, 0.01, 0.01, -1.83, 0.0), -0.08)
        self.assertEqual(low[1], 0.0)
        self.assertEqual(low[2], 0.0)
        self.assertEqual(low[3], -1.833)


class ProfileTest(unittest.TestCase):
    def test_blend_endpoints_and_peak_speed(self):
        start, goal = (0.0,) * 5, (0.0, 1.0, 0.5, 0.0, 0.0)
        duration = gh.move_duration(start, goal, 0.2)
        self.assertEqual(gh.blend(start, goal, 0.0, duration), start)
        self.assertEqual(gh.blend(start, goal, duration, duration), goal)
        dt = 1e-3
        peak = max(
            abs(gh.blend(start, goal, t + dt, duration)[1] - gh.blend(start, goal, t, duration)[1]) / dt
            for t in [i * duration / 200 for i in range(200)]
        )
        self.assertLessEqual(peak, 0.2 + 1e-3)

    def test_short_moves_take_at_least_the_minimum_time(self):
        self.assertEqual(gh.move_duration((0.0,) * 5, (0.0, 0.01, 0, 0, 0), 0.2), gh.MIN_MOVE_SEC)


class SummaryTest(unittest.TestCase):
    def setUp(self):
        self.model = gm.GravityModel.from_urdf()
        self.poses, _, _ = gh.load_poses()

    def fake_holds(self, scale, friction):
        holds = []
        for name, pose in self.poses.items():
            tau = self.model.holding_torque_from_lists(list(gh.JOINTS), list(pose))
            for side, sign in (("+", +1), ("-", -1)):
                holds.append(gh.HoldResult(name, side, pose,
                                           tuple(scale * tau[j] + sign * friction for j in gh.JOINTS)))
        return holds

    def test_matching_model_gives_scale_one_and_friction_band(self):
        rows, per_joint = gh.summarize(self.fake_holds(1.0, 0.4), self.model)
        self.assertEqual(len(rows), 5 * len(self.poses))
        scale, band, load = per_joint["joint2"]
        self.assertGreater(load, 1.0)
        self.assertAlmostEqual(scale, 1.0, places=6)
        self.assertAlmostEqual(band, 0.4, places=6)
        self.assertTrue(all(gh.judge(r.model, r.mean).startswith(("ok", "no gravity load")) for r in rows))

    def test_heavier_arm_shows_scale_and_off_verdict(self):
        rows, per_joint = gh.summarize(self.fake_holds(2.0, 0.0), self.model)
        self.assertAlmostEqual(per_joint["joint2"][0], 2.0, places=6)
        j2 = [r for r in rows if r.joint == "joint2" and abs(r.model) > 0.5]
        self.assertTrue(j2)
        self.assertTrue(all(gh.judge(r.model, r.mean).startswith("off") for r in j2))
        text = "\n".join(gh.format_report(rows, per_joint))
        self.assertIn("model needs correction", text)

    def test_incomplete_pairs_are_skipped(self):
        holds = self.fake_holds(1.0, 0.0)
        rows, _ = gh.summarize([h for h in holds if not (h.pose == "over_pot" and h.side == "-")], self.model)
        self.assertNotIn("over_pot", {r.pose for r in rows})

    def test_judge_flags_sign_errors(self):
        self.assertEqual(gh.judge(1.0, -0.9), "SIGN")
        self.assertEqual(gh.judge(0.05, 0.1), "ok (small)")
        self.assertEqual(gh.judge(1.0, 1.1), "ok")
        self.assertEqual(gh.judge(0.0, 0.65), "no gravity load, torque held")


class DryRunTest(unittest.TestCase):
    def test_dry_run_prints_route_and_model_without_ros(self):
        out = io.StringIO()
        with redirect_stdout(out):
            self.assertEqual(gh.main(["--dry-run"]), 0)
        self.assertIn("over_pot", out.getvalue())

    def test_dry_run_does_not_import_rclpy(self):
        # Checked in a fresh interpreter: in a combined test run other test
        # files import rclpy first, so sys.modules here proves nothing.
        code = (
            "import sys, io, contextlib; sys.path.insert(0, sys.argv[1]); "
            "import gravity_hold_test as gh; "
            "contextlib.redirect_stdout(io.StringIO()).__enter__(); "
            "rc = gh.main(['--dry-run']); "
            "sys.stderr.write('RCLPY' if 'rclpy' in sys.modules else 'CLEAN'); "
            "sys.exit(rc)"
        )
        proc = subprocess.run(
            [sys.executable, "-c", code, str(SCRIPTS)],
            capture_output=True, text=True, timeout=60,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr[-2000:])
        self.assertTrue(proc.stderr.endswith("CLEAN"), proc.stderr[-2000:])


class RegisterTest(unittest.TestCase):
    def test_asks_again_only_for_missing_drives(self):
        asked = []
        answers = iter([[True, True, False, True, False], [False, True], [True]])

        def add(ids):
            asked.append(list(ids))
            return next(answers)

        with redirect_stdout(io.StringIO()):
            used = gh.register_drives(add, [1, 2, 3, 4, 5])
        self.assertEqual(used, 3)
        self.assertEqual(asked, [[1, 2, 3, 4, 5], [3, 5], [3]])

    def test_gives_up_after_the_attempt_limit(self):
        with redirect_stdout(io.StringIO()), self.assertRaises(gh.Abort) as ctx:
            gh.register_drives(lambda ids: [i != 4 for i in ids], [1, 2, 3, 4, 5], attempts=4)
        self.assertIn("[4]", str(ctx.exception))


if __name__ == "__main__":
    unittest.main()
