"""Offline tests for scripts/mock_drives.py (MockTeachCore, no ROS)."""

import math
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[3] / "scripts"
sys.path.insert(0, str(SCRIPTS))

import gravity_hold_test as gh  # noqa: E402
import mock_drives as md  # noqa: E402
from remibot_console import teach_recording as tr  # noqa: E402

TEACH_POSE = (0.3, 0.471, 0.436, 0.035, 0.0)


class MockTeachCoreTest(unittest.TestCase):
    def setUp(self):
        self.dir = Path(tempfile.mkdtemp())
        self.core = md.MockTeachCore(teach_pose=TEACH_POSE, teach_dir=self.dir)

    def enter(self):
        ok, _msg, route = self.core.request_enter(gh.HOME, True, 0.0)
        self.assertTrue(ok)
        self.core.route_done(1.0)
        return route

    def test_enter_needs_home_and_fresh_feedback(self):
        ok, msg, route = self.core.request_enter((0.2, 0, 0, 0, 0), True, 0.0)
        self.assertFalse(ok)
        self.assertIn("joint1", msg)
        self.assertIsNone(route)
        ok, msg, _ = self.core.request_enter(gh.HOME, False, 0.0)
        self.assertFalse(ok)
        self.assertFalse(self.core.active)

    def test_entry_route_ends_at_teach_pose_and_reports_entered(self):
        route = self.enter()
        points = md.route_points(route)
        times = [t for t, _ in points]
        self.assertEqual(times, sorted(times))
        self.assertTrue(all(b - a <= md.ROUTE_DT + 1e-9 for a, b in zip([0.0] + times, times)))
        for a, b in zip(points[-1][1], TEACH_POSE):
            self.assertAlmostEqual(a, b, places=6)
        # J1 turns only at prep: home -> prep, then J1 turns (this teach pose is prep turned)
        self.assertEqual([seg.goal for seg in route], [gh.PREP, gh.with_joint1(gh.PREP, TEACH_POSE[0])])
        self.assertEqual(self.core.phase, "DRAG")
        self.assertEqual(self.core.event, "entered")
        self.assertTrue(self.core.status()["simulated"])

    def test_recording_saves_a_replayable_file(self):
        self.enter()
        self.assertTrue(self.core.request_record(True, 1.0)[0])
        for k in range(200):
            t = 1.0 + k / md.RATE_HZ
            q = (TEACH_POSE[0] + 0.3 * math.sin(t), *TEACH_POSE[1:])
            self.core.sample(t, q, (0.3 * math.cos(t), 0, 0, 0, 0))
        ok, msg, _ = self.core.request_record(False, 3.0)
        self.assertTrue(ok, msg)
        self.assertEqual(self.core.event, "recorded")
        recording = tr.load_recording(self.dir / self.core.last_file)
        self.assertEqual(len(recording.times), 200)
        self.assertIsNone(recording.torques)
        self.assertTrue(recording.meta["simulated"])
        plan = tr.plan_replay(recording, tr.REPLAY_LIMITS, tr.REPLAY_MAX_SPEED, dt=tr.REPLAY_DT_SEC)
        self.assertGreater(len(plan), 10)

    def test_record_needs_drag(self):
        ok, msg, _ = self.core.request_record(True, 0.0)
        self.assertFalse(ok)
        self.assertIn("drag", msg)

    def test_exit_stops_recording_and_goes_home_by_prep(self):
        self.enter()
        self.core.request_record(True, 1.0)
        for k in range(10):
            self.core.sample(1.0 + k * 0.01, TEACH_POSE, (0.0,) * 5)
        here = (0.6, 0.9, 0.7, 0.1, 0.2)
        ok, _msg, route = self.core.request_exit(here, 2.0)
        self.assertTrue(ok)
        self.assertFalse(self.core.recording)
        self.assertTrue(self.core.last_file)
        self.assertEqual(route[0].goal, gh.with_joint1(gh.PREP, here[0]))
        self.assertEqual(route[-1].goal, gh.HOME)
        self.core.route_done(5.0)
        self.assertEqual(self.core.event, "exited")
        self.assertFalse(self.core.active)
        self.assertEqual(self.core.phase, "IDLE")

    def test_exit_waits_for_the_entry_move(self):
        self.core.request_enter(gh.HOME, True, 0.0)
        ok, msg, route = self.core.request_exit(gh.HOME, 0.5)
        self.assertFalse(ok)
        self.assertIsNone(route)

    def test_failed_route_holds_and_reports(self):
        self.core.request_enter(gh.HOME, True, 0.0)
        self.core.route_failed(0.5, "error code -4")
        self.assertEqual(self.core.phase, "HOLD")
        self.assertEqual(self.core.event, "fault_hold")
        ok, _msg, route = self.core.request_exit(gh.PREP, 1.0)
        self.assertTrue(ok)
        self.assertEqual(route[-1].goal, gh.HOME)

    def test_hold_stops_recording(self):
        self.enter()
        self.core.request_record(True, 1.0)
        ok, _msg, _ = self.core.request_hold(TEACH_POSE, 1.5)
        self.assertTrue(ok)
        self.assertFalse(self.core.recording)
        self.assertEqual(self.core.phase, "HOLD")
        self.core.sample(1.6, TEACH_POSE, (0.0,) * 5)
        self.assertEqual(self.core.samples, [])


if __name__ == "__main__":
    unittest.main()
