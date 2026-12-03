"""Offline tests for scripts/teach_controller.py (TeachCore, no ROS)."""

import sys
import tempfile
import unittest
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[3] / "scripts"
sys.path.insert(0, str(SCRIPTS))

import gravity_hold_test as gh  # noqa: E402
import gravity_model as gm  # noqa: E402
import impedance_test as it  # noqa: E402
import teach_controller as tc  # noqa: E402
from remibot_console import teach_recording as tr  # noqa: E402

DT = 1.0 / tc.RATE_HZ


class Plant:
    """Joints follow the target exactly unless a hand position overrides them."""

    def __init__(self):
        self.q = list(gh.HOME)
        self.dq = [0.0] * 5
        self.hand = None
        self.outputs = []

    def apply(self, out):
        self.outputs.append(out)
        new = list(self.hand) if self.hand is not None else (list(out.target) if out.target is not None else self.q)
        self.dq = [(a - b) / DT for a, b in zip(new, self.q)]
        self.q = new


class CoreTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        cfg = it.load_config()
        self.core = tc.TeachCore(cfg, gm.GravityModel.from_urdf(payloads=cfg["payloads"]), teach_dir=Path(self.tmp.name))
        self.plant = Plant()
        self.now = 100.0

    def tearDown(self):
        self.tmp.cleanup()

    def run_for(self, seconds, fresh=True, mode_ok=True):
        for _ in range(int(round(seconds / DT))):
            self.now += DT
            out = self.core.tick(self.now, self.plant.q, self.plant.dq, fresh)
            if out.mode:
                self.core.mode_result(mode_ok)
            self.plant.apply(out)

    def enter(self):
        ok, _ = self.core.request_enter(self.plant.q, True, self.now)
        self.assertTrue(ok)
        self.run_for(1.0)
        self.assertEqual(self.core.phase, "ENTER_MOVE")
        self.run_for(30.0)
        self.assertEqual(self.core.phase, "DRAG")

    def test_enter_needs_home_and_feedback(self):
        self.plant.q = [0.0, 0.3, 0.0, 0.0, 0.0]
        self.assertFalse(self.core.request_enter(self.plant.q, True, self.now)[0])
        self.assertFalse(self.core.request_enter(gh.HOME, False, self.now)[0])
        self.assertFalse(self.core.active)

    def test_full_cycle_switches_modes_only_at_home(self):
        self.enter()
        modes = [(o.mode, tuple(self.plant.outputs[i - 1].target)) for i, o in enumerate(self.plant.outputs) if o.mode]
        self.assertEqual(modes, [("IMPEDANCE", gh.HOME)])
        first_gains = next(o.gains for o in self.plant.outputs if o.gains)
        expected = it.switch_limits(self.core.g_hat(gh.HOME), self.core.cfg["max_torque"])
        self.assertEqual(list(first_gains[2]), list(expected))  # low ceiling while switching
        self.assertAlmostEqual(first_gains[2][0], it.SWITCH_MARGIN)  # J1 carries no gravity
        self.assertEqual(self.core.event, "entered")
        for a, b in zip(self.plant.q, self.core.cfg["pose"]):
            self.assertAlmostEqual(a, b, places=6)

        # drag J1 and J2 by hand while recording
        self.assertTrue(self.core.request_record(True, self.now)[0])
        start = list(self.plant.q)
        for k in range(100):
            self.plant.hand = [start[0] - 0.005 * k, start[1] + 0.002 * k] + start[2:]
            self.run_for(DT)
        self.plant.hand = None
        ok, msg = self.core.request_record(False, self.now)
        self.assertTrue(ok, msg)
        rec = tr.load_recording(Path(self.tmp.name) / self.core.last_file)
        self.assertGreater(len(rec.times), 40)

        q_before_exit = list(self.plant.q)
        self.assertTrue(self.core.request_exit(self.plant.q, self.now)[0])
        self.assertAlmostEqual(self.core._route[0].goal[0], q_before_exit[0])  # retract keeps J1
        self.assertEqual(self.core._route[0].goal[1:], gh.PREP[1:])
        self.run_for(40.0)
        self.assertEqual(self.core.phase, "IDLE")
        self.assertFalse(self.core.active)
        self.assertEqual(self.core.event, "exited")
        modes = [(o.mode, tuple(self.plant.outputs[i - 1].target)) for i, o in enumerate(self.plant.outputs) if o.mode]
        self.assertEqual(modes[-1], ("POSITION_PID", gh.HOME))
        last_gains = [o.gains for o in self.plant.outputs if o.gains][-1]
        self.assertAlmostEqual(last_gains[2][3], 7.0 / 1.5)  # J4 maxTorque restored, joint side

    def test_jump_after_switch_disables(self):
        self.core.request_enter(self.plant.q, True, self.now)
        self.run_for(0.25)
        self.assertEqual(self.core.phase, "ENTER_WATCH")
        self.plant.hand = [0.0, 0.05, 0.0, 0.0, 0.0]
        self.run_for(0.05)
        self.assertEqual(self.core.phase, "FAULT")
        self.assertTrue(any(o.disable for o in self.plant.outputs))
        self.assertFalse(self.core.active)

    def test_refused_switch_returns_to_position_pid(self):
        self.core.request_enter(self.plant.q, True, self.now)
        self.run_for(0.2, mode_ok=False)
        self.assertEqual(self.core.phase, "EXIT_SWITCH")
        self.run_for(2.0)
        self.assertEqual(self.core.phase, "IDLE")
        self.assertIn("enter failed", self.core.detail)

    def test_catch_pulls_back_inside_the_range_then_resumes(self):
        self.enter()
        hi = self.core.cfg["drag"]["range"][1][1]
        self.plant.hand = list(self.plant.q)
        self.plant.hand[1] = hi + 0.07
        self.run_for(DT)
        self.plant.hand = None
        self.run_for(DT)
        self.assertEqual(self.core.phase, "CATCH")
        self.run_for(tc.CATCH_RETURN_SEC)
        self.assertAlmostEqual(self.plant.q[1], hi, places=2)
        self.run_for(tc.CATCH_SETTLE_SEC + 0.05)
        self.assertEqual(self.core.phase, "DRAG")

    def test_folding_j3_catches_a_low_wrist_and_lifts_it(self):
        self.enter()
        self.plant.hand = list(self.plant.q)

        def slide(joint, value, speed=0.3):
            # Slowly, so the speed limit does not catch the arm first.
            while abs(self.plant.hand[joint] - value) > 1e-9:
                step = speed * DT
                d = value - self.plant.hand[joint]
                self.plant.hand[joint] += max(-step, min(step, d))
                self.run_for(DT)

        slide(3, -1.3)              # allowed with the forearm open (J3 0.436)
        self.assertEqual(self.core.phase, "DRAG")
        slide(2, 0.25)              # folding the forearm raises J4's lower end (to -0.8 at 0.25)
        self.plant.hand = None
        self.run_for(DT)
        self.assertEqual(self.core.phase, "CATCH")
        self.run_for(tc.CATCH_RETURN_SEC)
        # Pulled back inside the J4 range that belongs to where J3 ended up.
        drag = self.core.cfg["drag"]
        self.assertGreaterEqual(self.plant.q[3], it.drag_ranges(self.plant.q, drag)[3][0] - 1e-3)
        self.assertGreater(self.plant.q[3], -1.3 + 0.05)

    def test_a_joint_that_ignores_the_catch_stops_the_loop(self):
        # 3 Dec: J3's drive went limp, sagged past its wall and was re-caught every
        # 1.5 s, which locked J2 as well. Now the second check holds and reports it.
        self.enter()
        self.plant.hand = list(self.plant.q)
        self.plant.hand[2] = 0.10           # J3 below its catch point and not moving
        self.run_for(DT * 2)
        self.assertEqual(self.core.phase, "CATCH")
        self.run_for(tc.CATCH_RETURN_SEC + tc.CATCH_SETTLE_SEC + 0.05)
        self.assertEqual(self.core.phase, "HOLD")
        self.assertIn("joint3 did not follow the catch", self.core.detail)

    def test_hold_and_feedback_loss(self):
        self.enter()
        self.assertTrue(self.core.request_hold(self.plant.q, self.now)[0])
        self.run_for(0.1)
        self.assertEqual(self.core.phase, "HOLD")
        self.run_for(0.5, fresh=False)
        self.assertEqual(self.core.phase, "FAULT")
        self.assertEqual(self.core.event, "fault")

    def test_exit_saves_an_open_recording(self):
        self.enter()
        self.core.request_record(True, self.now)
        start = list(self.plant.q)
        for k in range(30):
            self.plant.hand = [start[0]] + [start[1] + 0.003 * k] + start[2:]
            self.run_for(DT)
        self.plant.hand = None
        self.core.request_exit(self.plant.q, self.now)
        self.assertTrue(self.core.last_file)
        self.assertFalse(self.core.recording)


if __name__ == "__main__":
    unittest.main()
