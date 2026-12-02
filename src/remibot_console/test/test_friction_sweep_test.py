"""Offline tests for scripts/friction_sweep_test.py (no ROS needed)."""

import io
import math
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[3] / "scripts"
sys.path.insert(0, str(SCRIPTS))

import friction_sweep_test as fs  # noqa: E402
import gravity_hold_test as gh  # noqa: E402
import gravity_model as gm  # noqa: E402
import sweep_preview as sp  # noqa: E402


class TrapezoidTest(unittest.TestCase):
    def test_reaches_end_with_peak_speed_and_marks_steady_middle(self):
        p = fs.Trapezoid(0.2, 0.7, 0.1, 1.0)
        self.assertAlmostEqual(p.at(p.duration)[0], 0.7, places=9)
        self.assertAlmostEqual(p.at(0.0)[0], 0.2, places=9)
        _, v, steady = p.at(p.duration / 2)
        self.assertAlmostEqual(v, 0.1)
        self.assertTrue(steady)
        self.assertFalse(p.at(0.01)[2])
        self.assertFalse(p.at(p.duration - 0.01)[2])

    def test_downward_profile_has_negative_speed(self):
        p = fs.Trapezoid(0.7, 0.2, 0.3, 1.0)
        pos, v, _ = p.at(p.duration / 2)
        self.assertLess(v, 0)
        self.assertAlmostEqual(pos, 0.45, places=6)

    def test_short_move_never_exceeds_requested_speed(self):
        p = fs.Trapezoid(0.0, 0.01, 0.3, 1.0)
        peak = max(abs(p.at(t / 100 * p.duration)[1]) for t in range(101))
        self.assertLessEqual(peak, 0.3 + 1e-9)
        self.assertAlmostEqual(p.at(p.duration)[0], 0.01)

    def test_skip_excludes_travel_after_the_start(self):
        p = fs.Trapezoid(0.0, 0.5, 0.05, 1.0, skip=0.1)
        for k in range(1001):
            pos, _, steady = p.at(k / 1000 * p.duration)
            if steady:
                self.assertGreaterEqual(pos, 0.1 - 1e-9)


class ConfigTest(unittest.TestCase):
    def test_default_config_is_valid_and_starts_at_turned_prep(self):
        cfg = fs.load_config()
        self.assertEqual(cfg["base"][1:4], gh.PREP[1:4])
        for name, (lo, hi) in cfg["ranges"].items():
            limit_lo, limit_hi = gh.LIMITS[gh.JOINTS.index(name)]
            self.assertTrue(limit_lo <= lo < hi <= limit_hi)

    def test_plan_turns_j1_only_at_prep_and_sweeps_both_directions(self):
        cfg = fs.load_config()
        plan = fs.build_plan(cfg, cfg["order"])
        self.assertEqual(plan[0][1], gh.PREP)
        self.assertEqual(plan[1][1], gh.with_joint1(gh.PREP, cfg["base"][0]))
        sweeps = [s[1] for s in plan if s[0] == "sweep"]
        self.assertEqual(len(sweeps), 2 * len(cfg["speeds"]) * len(cfg["order"]))
        for name in cfg["order"]:
            mine = [s for s in sweeps if gh.JOINTS[s.joint] == name]
            self.assertEqual({s.direction for s in mine}, {1, -1})

    def test_range_outside_limits_is_rejected(self):
        text = fs.CONFIG_FILE.read_text().replace("joint2: [0.25, 0.75]", "joint2: [-0.5, 0.75]")
        with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as handle:
            handle.write(text)
        with self.assertRaises(ValueError):
            fs.load_config(Path(handle.name))

    def test_dry_run_prints_plan_without_hardware(self):
        out = io.StringIO()
        with redirect_stdout(out):
            self.assertEqual(fs.main(["--dry-run", "--joints", "joint1"]), 0)
        self.assertIn("joint1", out.getvalue())
        self.assertNotIn("joint2:", out.getvalue())


class FitTest(unittest.TestCase):
    def test_line_fit_recovers_coefficients(self):
        a, b, r2 = fs.fit_line([0.05, 0.1, 0.2, 0.3], [0.6 + 2 * v for v in (0.05, 0.1, 0.2, 0.3)])
        self.assertAlmostEqual(a, 0.6)
        self.assertAlmostEqual(b, 2.0)
        self.assertAlmostEqual(r2, 1.0)

    def test_line_fit_needs_two_speeds(self):
        self.assertTrue(math.isnan(fs.fit_line([0.1], [1.0])[0]))


def synthetic_passes(joint, fc, fv, take_up, g_scale, model, cfg):
    """Sweeps through a joint with Coulomb + viscous friction that swings over `take_up`."""
    lo, hi = cfg["ranges"][gh.JOINTS[joint]]
    base = cfg["base"]
    passes, s_state = [], -1.0
    for speed in cfg["speeds"]:
        for start, end in ((lo, hi), (hi, lo)):
            prof = fs.Trapezoid(start, end, speed, cfg["accel"], cfg["skip"])
            p = fs.Pass(joint, speed, 1 if end > start else -1)
            q_prev = start
            for k in range(int(prof.duration * 100) + 1):
                pos, v, steady = prof.at(k / 100)
                s_state = max(-1.0, min(1.0, s_state + (pos - q_prev) / take_up))
                q_prev = pos
                q = tuple(pos if i == joint else x for i, x in enumerate(base))
                g = model.holding_torque_from_lists(list(gh.JOINTS), list(q))[gh.JOINTS[joint]]
                p.samples.append(fs.Sample(q, v, g_scale * g + fc * s_state + fv * v, steady))
            passes.append(p)
    return passes


class AnalysisTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = gm.GravityModel.from_urdf()
        cls.cfg = fs.load_config()

    def test_recovers_friction_and_gravity_scale_on_loaded_joint(self):
        passes = synthetic_passes(1, 0.9, 2.0, 0.01, 1.3, self.model, self.cfg)
        r = fs.analyze_joint(passes, self.model, 1)
        self.assertAlmostEqual(r.fit_sym[0], 0.9, delta=0.03)
        self.assertAlmostEqual(r.fit_sym[1], 2.0, delta=0.1)
        self.assertAlmostEqual(r.gravity_scale, 1.3, delta=0.03)

    def test_backlash_shows_as_longer_reversal_travel(self):
        tight = fs.analyze_joint(synthetic_passes(0, 0.65, 1.0, 0.01, 1.0, self.model, self.cfg), self.model, 0)
        loose = fs.analyze_joint(synthetic_passes(0, 0.65, 1.0, 0.06, 1.0, self.model, self.cfg), self.model, 0)
        self.assertAlmostEqual(loose.fit_sym[0], 0.65, delta=0.03)
        self.assertTrue(math.isnan(tight.gravity_scale))  # J1 carries no gravity
        self.assertGreater(loose.reversal, 3 * tight.reversal)
        self.assertAlmostEqual(loose.reversal, 0.06 * 1.5, delta=0.02)

    def test_report_lists_fits(self):
        r = fs.analyze_joint(synthetic_passes(2, 0.45, 1.2, 0.01, 1.0, self.model, self.cfg), self.model, 2)
        text = "\n".join(fs.format_results([r]))
        self.assertIn("joint3", text)
        self.assertIn("F_c", text)
        self.assertIn("reversal travel", text)


class PreviewPathTest(unittest.TestCase):
    def test_path_is_continuous_covers_ranges_and_returns_home(self):
        cfg = fs.load_config()
        samples = sp.plan_samples(cfg, ["joint3", "joint4"])
        self.assertEqual(samples[0][1], gh.HOME)
        self.assertEqual(tuple(samples[-1][1]), gh.HOME)
        steps = [max(abs(a - b) for a, b in zip(x[1], y[1])) for x, y in zip(samples, samples[1:])]
        self.assertLess(max(steps), 0.03)
        for name in ("joint3", "joint4"):
            k = gh.JOINTS.index(name)
            values = [q[k] for _, q, label in samples if label.startswith(name)]
            self.assertAlmostEqual(min(values), cfg["ranges"][name][0], places=6)
            self.assertAlmostEqual(max(values), cfg["ranges"][name][1], places=6)
        checks = sp.states_to_check(samples)
        self.assertLess(len(checks), len(samples))
        self.assertEqual(checks[-1], samples[-1])


if __name__ == "__main__":
    unittest.main()
