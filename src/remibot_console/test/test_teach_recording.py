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


class FormatTwoTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def raw(self):
        out = []
        for t, q in sweep():
            out.append((t + 100.0, q, (0.0, 0.2, 0.0, 0.0, 0.0), (0.1, float("nan"), 0.9, 0.0, 0.0)))
        return out

    def test_velocities_torques_events_and_meta_round_trip(self):
        path = tr.save_recording(self.raw(), self.dir, name="r", events=[(101.0, "CATCH", "joint2 0.9")],
                                 meta={"source": "test"})
        rec = tr.load_recording(path)
        self.assertEqual(rec.times[0], 0.0)
        self.assertEqual(rec.velocities[0][1], 0.2)
        self.assertTrue(math.isnan(rec.torques[0][1]))          # not finite -> stored as null
        self.assertEqual(rec.torques[0][2], 0.9)
        self.assertEqual(rec.events, ((1.0, "CATCH", "joint2 0.9"),))
        self.assertEqual(rec.meta, {"source": "test"})
        self.assertEqual(rec.label, "r")

    def test_format_one_files_still_load(self):
        path = self.dir / "old.json"
        path.write_text('{"format": 1, "name": "old", "joints": ["joint1", "joint2", "joint3", '
                        '"joint4", "joint5"], "rate_hz": 50, "points": [[0, 0, 0, 0, 0, 0], '
                        '[0.02, 0, 0.1, 0, 0, 0]]}')
        rec = tr.load_recording(path)
        self.assertIsNone(rec.velocities)
        self.assertEqual(rec.events, ())
        self.assertEqual(tr.list_library(self.dir)[0].format, 1)

    def test_library_listing_title_description_and_trash(self):
        tr.save_recording(self.raw(), self.dir, name="a")
        time.sleep(0.01)
        tr.save_recording(self.raw(), self.dir, name="b", title="stir once")
        (self.dir / "broken.json").write_text("{")
        entries = tr.list_library(self.dir)
        self.assertEqual({e.name for e in entries}, {"a", "b", "broken"})
        broken = next(e for e in entries if e.name == "broken")
        self.assertTrue(broken.error)
        b = next(e for e in entries if e.name == "b")
        self.assertEqual(b.label, "stir once")
        self.assertAlmostEqual(b.duration, 2.4, places=3)
        before = tr.load_recording(self.dir / "a.json").positions
        tr.update_info("a", title="  pick   up  ", description="lid, slow", directory=self.dir)
        rec = tr.load_recording(self.dir / "a.json")
        self.assertEqual((rec.title, rec.description), ("pick up", "lid, slow"))
        self.assertEqual(rec.positions, before)                 # data untouched
        order = [p.stem for p in tr.list_recordings(self.dir) if p.stem != "broken"]
        self.assertEqual(order, ["b", "a"])                     # order kept after renaming
        with self.assertRaises(tr.RecordingError):
            tr.update_info("a", title="   ", directory=self.dir)
        moved = tr.delete_recording("a", self.dir)
        self.assertEqual(moved.parent.name, tr.TRASH)
        self.assertNotIn("a", {e.name for e in tr.list_library(self.dir)})
        tr.save_recording(self.raw(), self.dir, name="a")
        self.assertNotEqual(tr.delete_recording("a", self.dir), moved)   # no overwrite in the trash

    def test_check_replay(self):
        ok, note, duration = tr.check_replay(tr.load_recording(tr.save_recording(self.raw(), self.dir, name="c")))
        self.assertTrue(ok, note)
        self.assertGreater(duration, 0.0)
        still = [(k * 0.01, (0, 0.5, 0.5, 0, 0)) for k in range(100)]
        ok, note, _ = tr.check_replay(tr.load_recording(tr.save_recording(still, self.dir, name="d")))
        self.assertFalse(ok)
        self.assertIn("motion", note)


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


class ReplayTimingTest(unittest.TestCase):
    def test_maps_the_replay_clock_onto_the_recording(self):
        with tempfile.TemporaryDirectory() as tmp:
            rec = tr.load_recording(tr.save_recording(sweep(), Path(tmp), name="s"))
            first, last, duration = tr.replay_timing(rec)
            self.assertAlmostEqual(first, 0.20, places=2)      # the 10 still samples (0.02 s each) are trimmed
            self.assertGreater(last, first)
            self.assertAlmostEqual(duration, tr.replay_points(rec)[-1][0])


if __name__ == "__main__":
    unittest.main()
