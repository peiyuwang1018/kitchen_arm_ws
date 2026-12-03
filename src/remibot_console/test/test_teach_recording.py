"""Offline tests for remibot_console.teach_recording."""

import math
import sys
import tempfile
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from remibot_console import teach_recording as tr  # noqa: E402

LIMITS = [(-math.pi, math.pi), (0.0, 2.618), (0.0, 2.182), (-1.833, 1.222), (-2 * math.pi, 2 * math.pi)]


def sweep(n=101, dt=0.02, still=10):
    """Still, then J2 ramps 0.4 -> 0.8, then still."""
    out = []
    for k in range(n + 2 * still):
        s = min(max(k - still, 0), n) / n
        out.append((k * dt, (0.0, 0.4 + 0.4 * s, 0.5, 0.0, 0.0)))
    return out


class FileTest(unittest.TestCase):
    def test_round_trip_and_listing(self):
        with tempfile.TemporaryDirectory() as tmp:
            first = tr.save_recording(sweep(), Path(tmp), name="a")
            time.sleep(0.01)
            second = tr.save_recording([(5.0, (0, 0, 0, 0, 0)), (5.1, (0, 0.1, 0, 0, 0))], Path(tmp), name="b")
            self.assertEqual(tr.list_recordings(Path(tmp))[0], second)
            self.assertEqual(tr.resolve_recording("latest", Path(tmp)), second)
            self.assertEqual(tr.resolve_recording("a", Path(tmp)), first)
            rec = tr.load_recording(first)
            self.assertEqual(rec.times[0], 0.0)
            self.assertAlmostEqual(rec.positions[-1][1], 0.8)
            self.assertEqual(tr.load_recording(second).times[0], 0.0)

    def test_rejects_bad_input(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(tr.RecordingError):
                tr.save_recording([(0, (0, 0, 0, 0, 0))], Path(tmp))
            with self.assertRaises(tr.RecordingError):
                tr.save_recording([(0, (0, 0, 0, 0)), (1, (0, 0, 0, 0))], Path(tmp))
            with self.assertRaises(tr.RecordingError):
                tr.resolve_recording("missing", Path(tmp))
            bad = Path(tmp) / "bad.json"
            bad.write_text('{"format": 1, "joints": ["joint1"], "points": []}')
            with self.assertRaises(tr.RecordingError):
                tr.load_recording(bad)


class ReplayPlanTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.rec = tr.load_recording(tr.save_recording(sweep(), Path(self.tmp.name), name="s"))

    def tearDown(self):
        self.tmp.cleanup()

    def test_still_ends_are_trimmed_and_grid_is_uniform(self):
        plan = tr.plan_replay(self.rec, LIMITS, [1.0] * 5, dt=0.1)
        self.assertEqual(plan[0][0], 0.0)
        self.assertAlmostEqual(plan[0][1][1], 0.4, places=3)
        self.assertAlmostEqual(plan[-1][1][1], 0.8, places=3)
        self.assertAlmostEqual(plan[-1][0], 2.0, delta=0.11)  # 100 steps of 0.02 s of motion

    def test_too_fast_motion_is_slowed_down(self):
        plan = tr.plan_replay(self.rec, LIMITS, [0.1, 0.1, 0.1, 0.1, 0.1], dt=0.1)
        for (ta, qa), (tb, qb) in zip(plan, plan[1:]):
            self.assertLessEqual(abs(qb[1] - qa[1]) / (tb - ta), 0.1 + 1e-9)

    def test_out_of_limit_recording_is_refused(self):
        narrow = list(LIMITS)
        narrow[1] = (0.0, 0.7)
        with self.assertRaises(tr.RecordingError):
            tr.plan_replay(self.rec, narrow, [1.0] * 5)

    def test_motionless_recording_is_refused(self):
        still = tr.load_recording(tr.save_recording([(k * 0.02, (0, 0.4, 0.5, 0, 0)) for k in range(100)],
                                                    Path(self.tmp.name), name="still"))
        with self.assertRaises(tr.RecordingError):
            tr.plan_replay(still, LIMITS, [1.0] * 5)


if __name__ == "__main__":
    unittest.main()
