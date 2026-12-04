"""Offline tests for remibot_console.trajectory_edit."""

import math
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from remibot_console import teach_recording as tr  # noqa: E402
from remibot_console import trajectory_edit as te  # noqa: E402

HOME = (0.0, 0.0, 0.0, 0.0, 0.0)
PREP = (0.0, 0.471, 0.6, 0.0, 0.0)


def smoothstep(s):
    s = min(max(s, 0.0), 1.0)
    return 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5


def demo(rate=100.0):
    """1 s still at PREP, 2 s move J1 +0.4 and J2 +0.3, 2 s pause, 2 s back, 1 s still."""
    samples = []
    n = int(8 * rate) + 1
    for k in range(n):
        t = k / rate
        s = smoothstep((t - 1) / 2) - smoothstep((t - 5) / 2)
        q = (PREP[0] + 0.4 * s, PREP[1] + 0.3 * s, PREP[2], PREP[3], PREP[4])
        samples.append((t, q))
    return samples


def track_of(samples):
    return te.Track(np.array([t for t, _ in samples]), np.array([q for _, q in samples]))


class OpsTest(unittest.TestCase):
    def setUp(self):
        self.track = track_of(demo())

    def test_trim_keeps_the_window_and_restarts_at_zero(self):
        out = te.op_trim(self.track, 1.0, 3.0)
        self.assertAlmostEqual(out.t[0], 0.0)
        self.assertAlmostEqual(out.duration, 2.0)
        np.testing.assert_allclose(out.q[0], te.sample(self.track, 1.0))
        np.testing.assert_allclose(out.q[-1], te.sample(self.track, 3.0))
        with self.assertRaises(te.EditError):
            te.op_trim(self.track, 2.0, 2.05)

    def test_cut_joins_both_sides_smoothly(self):
        out = te.op_cut(self.track, 2.0, 6.0)
        qa, qb = te.sample(self.track, 2.0), te.sample(self.track, 6.0)
        blend = te.blend_duration(qb - qa)
        self.assertAlmostEqual(out.duration, self.track.duration - 4.0 + blend, places=6)
        np.testing.assert_allclose(te.sample(out, 2.0), qa, atol=1e-9)
        np.testing.assert_allclose(te.sample(out, 2.0 + blend), qb, atol=1e-9)
        steps = np.abs(np.diff(out.q, axis=0)).max()
        self.assertLess(steps, te.JUMP)
        # the blend keeps the speed limit
        r = te.finalize(out)
        self.assertTrue(r.ok, r.issues)

    def test_cut_must_be_inside(self):
        with self.assertRaises(te.EditError):
            te.op_cut(self.track, 0.0, 1.0)
        with self.assertRaises(te.EditError):
            te.op_cut(self.track, 7.0, 8.0)

    def test_cut_pauses_shortens_every_still_stretch(self):
        out = te.op_cut_pauses(self.track, min_pause=0.6, keep=0.2)
        # three still stretches of about 1, 2 and 1 s become about 0.2 s each
        self.assertLess(out.duration, 5.2)
        self.assertGreater(out.duration, 3.5)   # the slow starts of each move count as still too
        np.testing.assert_allclose(out.q[0], PREP, atol=1e-3)
        np.testing.assert_allclose(out.q[-1], PREP, atol=1e-3)
        self.assertAlmostEqual(float(out.q[:, 0].max()), 0.4, places=3)

    def test_cut_pauses_leaves_short_pauses(self):
        out = te.op_cut_pauses(self.track, min_pause=2.5, keep=0.2)
        self.assertAlmostEqual(out.duration, self.track.duration)

    def test_freeze_holds_one_joint(self):
        out = te.op_freeze(self.track, 1)
        self.assertTrue(np.all(out.q[:, 1] == PREP[1]))
        np.testing.assert_allclose(out.q[:, 0], self.track.q[:, 0])
        with self.assertRaises(te.EditError):
            te.op_freeze(self.track, 5)

    def test_smooth_removes_noise_and_keeps_the_ends(self):
        rng = np.random.default_rng(1)
        noisy = self.track.copy()
        noisy.q[:, 0] += rng.normal(0, 0.005, len(noisy.t))
        out = te.op_smooth(noisy, 0.05)
        self.assertLess(np.std(out.q[:, 0] - self.track.q[:, 0]), 0.5 * np.std(noisy.q[:, 0] - self.track.q[:, 0]))
        np.testing.assert_allclose(out.q[0], noisy.q[0])
        np.testing.assert_allclose(out.q[-1], noisy.q[-1])

    def test_speed_scales_time(self):
        out = te.op_speed(self.track, 2.0)
        self.assertAlmostEqual(out.duration, 4.0)
        with self.assertRaises(te.EditError):
            te.op_speed(self.track, 10)

    def test_apply_in_order_and_describe(self):
        ops = [{"op": "trim", "start": 0.5, "end": 7.5}, {"op": "cut_pauses"}, {"op": "speed", "factor": 0.5}]
        out = te.apply(self.track, ops)
        self.assertGreater(out.duration, 2 * 3.5)
        for op in ops:
            self.assertTrue(te.describe(op))
        with self.assertRaises(te.EditError):
            te.apply(self.track, [{"op": "explode"}])

    def test_events_follow_the_timeline(self):
        track = self.track.copy()
        track.events = [(0.5, "DRAG", ""), (4.0, "HOLD", ""), (7.0, "EXIT", "")]
        out = te.op_cut(track, 3.5, 4.5)
        self.assertEqual([p for _, p, _ in out.events], ["DRAG", "EXIT"])
        self.assertLess(out.events[-1][0], 7.0)
        out = te.op_trim(track, 1.0, 8.0)
        self.assertEqual([p for _, p, _ in out.events], ["HOLD", "EXIT"])


class FinalizeTest(unittest.TestCase):
    def test_a_clean_demo_passes_and_replays_at_its_own_timing(self):
        r = te.finalize(track_of(demo()))
        self.assertTrue(r.ok, r.issues)
        self.assertAlmostEqual(r.slowed, 1.0)
        self.assertTrue(np.allclose(np.diff(r.track.t), te.DT))

    def test_too_fast_is_slowed_until_the_replay_keeps_it(self):
        fast = te.op_speed(track_of(demo()), 4.0)
        r = te.finalize(fast)
        self.assertGreater(r.slowed, 1.5)
        for v, vmax in zip(r.peak_speed, tr.REPLAY_MAX_SPEED):
            self.assertLessEqual(v, vmax + 1e-9)
        with tempfile.TemporaryDirectory() as tmp:
            src = tr.load_recording(tr.save_recording(demo(), Path(tmp), name="raw"))
            path = te.save_version(src, [{"op": "speed", "factor": 4.0}], r, "fast")
            rec = tr.load_recording(path)
            ok, msg, duration = tr.check_replay(rec)
            self.assertTrue(ok, msg)
            self.assertNotIn("slowed", msg)

    def test_drive_limits_are_errors(self):
        track = track_of(demo())
        track.q[:, 2] = 2.17          # J3 just under its replay limit, past the drive limit
        r = te.finalize(track)
        self.assertFalse(r.ok)
        self.assertTrue(any("J3" in text for level, text in r.issues if level == "error"))

    def test_home_is_allowed(self):
        track = track_of(demo())
        track.q[:, 1:4] = 0.0          # J2..J4 at home, only J1 moves
        r = te.finalize(track)
        self.assertTrue(r.ok, r.issues)

    def test_drive_limits_follow_the_95_percent_rule(self):
        lo, hi = te.DRIVE_LIMITS[2]
        self.assertAlmostEqual(lo, -0.01)
        self.assertAlmostEqual(hi, 2.1274, places=3)
        lo, hi = te.DRIVE_LIMITS[3]
        self.assertAlmostEqual(lo, -1.7566, places=3)
        self.assertAlmostEqual(hi, 1.1456, places=3)

    def test_moving_end_is_a_warning(self):
        r = te.finalize(te.op_trim(track_of(demo()), 0.0, 2.0))
        self.assertTrue(r.ok)
        self.assertTrue(any(level == "warning" and "ends while" in text for level, text in r.issues))

    def test_no_motion_is_an_error(self):
        track = track_of([(k * 0.01, PREP) for k in range(200)])
        self.assertFalse(te.finalize(track).ok)


class VersionTest(unittest.TestCase):
    def test_save_and_reopen_on_the_raw_recording(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            src = tr.load_recording(tr.save_recording(demo(), d, name="teach_x", title="Pour"))
            ops = [{"op": "cut_pauses"}]
            r = te.finalize(te.apply(te.from_recording(src), ops))
            path = te.save_version(src, ops, r, "Pour (edited)", directory=d)
            self.assertEqual(path.stem, "teach_x_v1")
            version = tr.load_recording(path)
            self.assertEqual(version.title, "Pour (edited)")
            self.assertEqual(version.meta["derived_from"], "teach_x")
            self.assertEqual(version.meta["edits"], ops)
            self.assertIsNotNone(version.velocities)
            # reopening an edited version starts from its raw recording and its ops
            root, again = te.root_and_ops(version, d)
            self.assertEqual(root.name, "teach_x")
            self.assertEqual(again, ops)
            # a second version of the same source, and of the version itself
            self.assertEqual(te.save_version(src, ops, r, "b", directory=d).stem, "teach_x_v2")
            self.assertEqual(te.next_version_name("teach_x_v2", d), "teach_x_v3")
            # the source was not touched
            self.assertEqual(tr.load_recording(src.path).title, "Pour")

    def test_versions_in_the_trash_keep_their_number(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            src = tr.load_recording(tr.save_recording(demo(), d, name="teach_y"))
            r = te.finalize(te.from_recording(src))
            te.save_version(src, [], r, "v1", directory=d)
            tr.delete_recording("teach_y_v1", d)
            self.assertEqual(te.next_version_name("teach_y", d), "teach_y_v2")

    def test_reopen_falls_back_when_the_source_is_gone(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            src = tr.load_recording(tr.save_recording(demo(), d, name="teach_z"))
            r = te.finalize(te.from_recording(src))
            version = tr.load_recording(te.save_version(src, [{"op": "speed", "factor": 1.0}], r, "v", directory=d))
            tr.delete_recording("teach_z", d)
            root, ops = te.root_and_ops(version, d)
            self.assertEqual(root.name, "teach_z_v1")
            self.assertEqual(ops, [])

    def test_errors_block_saving(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = tr.load_recording(tr.save_recording(demo(), Path(tmp), name="teach_e"))
            track = te.from_recording(src)
            track.q[:, 2] = 2.17
            with self.assertRaises(te.EditError):
                te.save_version(src, [], te.finalize(track), "bad", directory=Path(tmp))

    def test_from_recording_drops_repeated_samples(self):
        samples = [(0.0, PREP), (0.01, PREP), (0.02, (0.01,) + PREP[1:]), (0.03, (0.01,) + PREP[1:]),
                   (0.04, (0.02,) + PREP[1:])]
        with tempfile.TemporaryDirectory() as tmp:
            rec = tr.load_recording(tr.save_recording(samples, Path(tmp), name="r"))
            track = te.from_recording(rec)
            self.assertEqual(len(track.t), 3)
            self.assertAlmostEqual(track.t[-1], 0.04)


if __name__ == "__main__":
    unittest.main()
