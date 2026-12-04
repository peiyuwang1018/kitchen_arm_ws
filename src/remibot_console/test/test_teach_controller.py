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

    def run_for(self, seconds, fresh=True, mode_ok=True, alive=None, torque=None):
        for _ in range(int(round(seconds / DT))):
            self.now += DT
            tau = torque() if torque else None
            out = self.core.tick(self.now, self.plant.q, self.plant.dq, fresh, alive=alive, tau=tau)
            if out.mode:
                self.core.mode_result(mode_ok)
            self.plant.apply(out)

    def drive_torque(self, broken=None, brake=11.6):
        """Measured joint torque: the impedance law of the last command, as a drive
        computes it; a broken drive only brakes (3 Dec: about -11.6 N*m per rad/s)."""
        def torque():
            last = next((o for o in reversed(self.plant.outputs) if o.target is not None), None)
            gains = next((o.gains for o in reversed(self.plant.outputs) if o.gains is not None), None)
            if last is None or gains is None:
                return None
            K, D, limit = gains
            out = []
            for k in range(5):
                if k == broken:
                    out.append(-brake * self.plant.dq[k])
                    continue
                t = K[k] * (last.target[k] - self.plant.q[k]) - D[k] * self.plant.dq[k] + last.tau[k]
                out.append(max(-limit[k], min(limit[k], t)))
            return out
        return torque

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
        for a, b in zip(self.plant.q, self.core.cfg["teach_pose"]):
            self.assertAlmostEqual(a, b, places=4)
        # 4 Dec: teaching starts at prep; J1 never turned on the way in
        self.assertEqual(tuple(self.core.cfg["teach_pose"]), tuple(gh.PREP))
        self.assertTrue(all(abs(o.target[0]) < 1e-9 for o in self.plant.outputs if o.target is not None))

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

    def test_recording_keeps_velocity_torque_and_phase_changes(self):
        self.enter()
        torque = self.drive_torque()
        self.assertTrue(self.core.request_record(True, self.now)[0])
        self.plant.hand = list(self.plant.q)
        for _ in range(50):
            self.plant.hand[1] += 0.002
            self.run_for(DT, torque=torque)
        lo = it.drag_ranges(self.plant.q, self.core.cfg["drag"])[2][0]
        self.plant.hand[2] = lo - 0.1                 # pushed past the J3 catch point
        self.run_for(0.3, torque=torque)
        self.plant.hand = None
        self.run_for(2.0, torque=torque)
        self.assertTrue(self.core.request_record(False, self.now)[0])
        rec = tr.load_recording(Path(self.tmp.name) / self.core.last_file)
        self.assertEqual(rec.rate_hz, 100.0)
        self.assertGreater(len(rec.times), 200)
        self.assertIsNotNone(rec.velocities)
        self.assertIsNotNone(rec.torques)
        self.assertAlmostEqual(rec.velocities[25][1], 0.2, places=1)
        self.assertIn("CATCH", [e[1] for e in rec.events])
        self.assertEqual(rec.meta["source"], "teach_controller")

    def test_a_joint_carried_past_the_catch_target_has_followed(self):
        # 3 Dec, 16:31: J3 was caught below its range and lifted by hand to 0.238,
        # past its 0.200 target; that was reported as "did not follow the catch".
        self.enter()
        lo = it.drag_ranges(self.plant.q, self.core.cfg["drag"])[2][0]
        self.plant.hand = list(self.plant.q)
        self.plant.hand[2] = lo - 0.04
        self.run_for(DT * 2)
        self.assertEqual(self.core.phase, "CATCH")
        self.plant.hand[2] = lo + 0.04        # carried past the target and held there
        self.run_for(tc.CATCH_RETURN_SEC + tc.CATCH_SETTLE_SEC + 0.05)
        self.assertNotEqual(self.core.phase, "HOLD")

    def test_exit_switch_accepts_a_joint_resting_short_of_home(self):
        # 3 Dec, 16:32: the spring left J2 at +0.040 against static friction; the
        # watch compared with home and refused the exit as a jump.
        self.enter()
        self.assertTrue(self.core.request_exit(self.plant.q, self.now)[0])
        while self.core.phase == "EXIT_MOVE":
            self.run_for(DT)
        self.plant.hand = list(gh.HOME)
        self.plant.hand[1] = 0.040
        self.run_for(3.0)
        self.assertEqual(self.core.phase, "IDLE", self.core.detail)

    def exit_to_switch(self, j2_rest):
        self.enter()
        self.assertTrue(self.core.request_exit(self.plant.q, self.now)[0])
        while self.core.phase == "EXIT_MOVE":
            self.run_for(DT)
        self.plant.hand = list(gh.HOME)
        self.plant.hand[1] = j2_rest
        while self.core.phase == "EXIT_SWITCH":
            self.run_for(DT)
        self.assertEqual(self.core.phase, "EXIT_WATCH")

    def test_exit_switch_accepts_the_pid_closing_the_gap_to_home(self):
        # 4 Dec, 17:12: J2 rested at about +0.039, POSITION_PID pulled it to +0.009
        # and the watch faulted with "joint2 moved 0.030 rad".
        self.exit_to_switch(0.039)
        self.plant.hand = None                  # the drive now follows its target, home
        self.run_for(1.0)
        self.assertEqual(self.core.phase, "IDLE", self.core.detail)

    def test_exit_switch_still_catches_a_jump(self):
        self.exit_to_switch(0.039)
        self.plant.hand[1] = 0.039 + it.SWITCH_TOL + 0.01     # away from home
        self.run_for(0.2)
        self.assertEqual(self.core.phase, "FAULT")
        self.assertIn("joint2 moved to", self.core.detail)

    def test_exit_switch_catches_an_overshoot_past_home(self):
        self.exit_to_switch(0.039)
        self.plant.hand[1] = -(it.SWITCH_TOL + 0.01)
        self.run_for(0.2)
        self.assertEqual(self.core.phase, "FAULT")

    def test_hold_and_feedback_loss(self):
        self.enter()
        self.assertTrue(self.core.request_hold(self.plant.q, self.now)[0])
        self.run_for(0.1)
        self.assertEqual(self.core.phase, "HOLD")
        self.run_for(0.5, fresh=False)
        self.assertEqual(self.core.phase, "FAULT")
        self.assertEqual(self.core.event, "fault")

    def test_a_silent_drive_leaves_the_others_held(self):
        # 3 Dec run 3: drive 12 went silent mid-drag. The controller used to stop
        # publishing, so J1, J3 and J4 kept the last drag command (K = 0).
        self.enter()
        self.core.request_record(True, self.now)
        self.run_for(0.2)
        q0 = list(self.plant.q)
        alive = [True, False, True, True, True]
        self.run_for(tc.FEEDBACK_TIMEOUT + 0.05, fresh=False, alive=alive)
        self.assertEqual(self.core.phase, "LOST")
        self.assertTrue(self.core.active)
        self.assertEqual(self.core.event, "fault")
        self.assertIn("joint2 (drive 12)", self.core.detail)
        self.assertEqual(self.core.status()["lost"], ["joint2"])
        self.assertTrue(self.core.last_file)              # the open recording was saved
        K, _, _ = [o.gains for o in self.plant.outputs if o.gains][-1]
        hold_K = self.core.cfg["hold"]["K"]
        self.assertEqual(K[1], 0.0)
        for k in (0, 2, 3, 4):
            self.assertEqual(K[k], hold_K[k])
        last = self.plant.outputs[-1]
        self.assertEqual(last.tau[1], 0.0)
        for a, b in zip(last.target, q0):
            self.assertAlmostEqual(a, b, places=6)
        # Still holding a while later, also if the drive answers again.
        self.run_for(1.0, fresh=False, alive=alive)
        self.run_for(0.5)
        self.assertEqual(self.core.phase, "LOST")
        self.assertIsNotNone(self.plant.outputs[-1].target)
        self.assertTrue(self.core.request_hold(self.plant.q, self.now)[0])
        self.assertEqual(self.core.phase, "LOST")
        # Supply cut: every drive silent -> released, nothing more is sent.
        self.run_for(tc.FEEDBACK_TIMEOUT + 0.05, fresh=False, alive=[False] * 5)
        self.assertEqual(self.core.phase, "FAULT")
        self.assertFalse(self.core.active)
        self.run_for(0.1, fresh=False, alive=[False] * 5)
        self.assertIsNone(self.plant.outputs[-1].target)

    def test_exit_releases_the_controller_after_a_lost_drive(self):
        self.enter()
        self.run_for(tc.FEEDBACK_TIMEOUT + 0.05, fresh=False, alive=[True, True, True, False, True])
        self.assertEqual(self.core.phase, "LOST")
        ok, msg = self.core.request_exit(self.plant.q, self.now)
        self.assertTrue(ok, msg)
        self.assertEqual(self.core.phase, "FAULT")
        self.assertFalse(self.core.active)
        self.run_for(0.1)
        self.assertIsNone(self.plant.outputs[-1].target)

    def test_all_drives_silent_is_still_a_plain_fault(self):
        self.enter()
        self.run_for(tc.FEEDBACK_TIMEOUT + 0.05, fresh=False, alive=[False] * 5)
        self.assertEqual(self.core.phase, "FAULT")
        self.assertFalse(self.core.active)
        self.assertEqual(self.core.event, "fault")

    def test_obeying_drives_pass_the_torque_check(self):
        self.enter()
        torque = self.drive_torque()
        start = list(self.plant.q)
        for k in range(300):          # drag J1..J4 back and forth for 3 s
            s = 0.15 * (1 - abs((k % 100) - 50) / 50)
            self.plant.hand = [start[0] + s, start[1] + 0.5 * s, start[2] - 0.5 * s, start[3] + s, start[4]]
            self.run_for(DT, torque=torque)
        self.plant.hand = None
        self.assertTrue(self.core.request_hold(self.plant.q, self.now)[0])
        self.run_for(2.0, torque=torque)
        self.assertEqual(self.core.phase, "HOLD")
        self.assertEqual(self.core.status()["lost"], [])

    def test_a_drive_that_stops_obeying_counts_as_lost(self):
        # 3 Dec run 2: J3's drive kept answering after its firmware position limit,
        # but its torque only braked; the catch could not move it.
        self.enter()
        self.plant.hand = list(self.plant.q)
        torque = self.drive_torque(broken=2)
        t0 = self.now
        while self.core.phase == "DRAG" and self.now - t0 < 3.0:
            # Standing still it gives no torque at all (0.02 N*m for 0.59 commanded
            # at 40.3 s), then sinks slowly under gravity.
            if self.now - t0 > 0.3:
                self.plant.hand[2] -= 0.04 * DT
            self.run_for(DT, torque=torque)
        self.assertEqual(self.core.phase, "LOST")
        self.assertLess(self.now - t0, 1.0)
        self.assertIn("joint3 (drive 13)", self.core.detail)
        self.assertIn("not following its commands", self.core.detail)
        self.assertEqual(self.core.status()["lost"], ["joint3"])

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
