"""Teaching and replay transitions of DemoStateMachine (pure logic)."""

import unittest

from remibot_console.system_state_manager import DemoStateMachine, JoystickEdgeMapper


def effects(result):
    return [effect.name for effect in result.effects]


class TeachingTest(unittest.TestCase):
    def setUp(self):
        self.m = DemoStateMachine()
        self.m.on_motors_ready(True)
        self.m.request_transition("CALIBRATING")
        self.m.on_calibration_complete(True)
        self.assertEqual(self.m.layer2_state, "STOWED")

    def enter(self):
        result = self.m.request_transition("TEACHING")
        self.assertTrue(result.accepted, result.reason)
        self.assertEqual(effects(result), ["TEACH_ENTER"])
        self.assertEqual(self.m.layer2_state, "TEACH_ENTERING")
        self.assertTrue(self.m.on_teach_event("entered").accepted)
        self.assertEqual(self.m.layer2_state, "TEACHING")

    def test_enter_and_exit_only_through_stowed(self):
        self.enter()
        self.assertFalse(self.m.request_transition("READY").accepted)
        result = self.m.request_transition("STOWED")
        self.assertEqual(effects(result), ["TEACH_EXIT"])
        self.assertEqual(self.m.layer2_state, "TEACH_EXITING")
        self.assertTrue(self.m.on_teach_event("exited").accepted)
        self.assertEqual(self.m.layer2_state, "STOWED")
        self.assertFalse(self.m.teach_active)

    def test_teaching_is_not_reachable_from_ready(self):
        self.m.request_transition("READY")
        self.assertFalse(self.m.request_transition("TEACHING").accepted)

    def test_refused_entry_returns_to_stowed(self):
        self.m.request_transition("TEACHING")
        self.assertTrue(self.m.on_teach_refused("not at home").accepted)
        self.assertEqual(self.m.layer2_state, "STOWED")
        self.assertFalse(self.m.teach_active)

    def test_recording_requests_only_while_teaching(self):
        self.assertFalse(self.m.request_transition("TEACH_RECORD_START").accepted)
        self.enter()
        result = self.m.request_transition("TEACH_RECORD_START")
        self.assertEqual(effects(result), ["TEACH_RECORD"])
        self.assertTrue(result.effects[0].data["start"])
        self.m.on_teach_recording(True)
        self.assertTrue(self.m.snapshot()["teach_recording"])

    def test_estop_while_teaching_holds_and_reset_exits_teaching(self):
        self.enter()
        result = self.m.request_estop("operator")
        self.assertEqual(effects(result), ["STOP_ALL", "TEACH_HOLD"])
        result = self.m.reset_estop()
        self.assertEqual(effects(result), ["TEACH_EXIT"])
        self.assertEqual(self.m.layer2_state, "TEACH_EXITING")
        self.m.on_teach_event("exited")
        self.assertEqual(self.m.layer2_state, "STOWED")

    def test_teach_fault_requires_reinitialisation(self):
        self.enter()
        self.m.on_teach_event("fault", "J2 moved after set_mode")
        self.assertEqual(self.m.layer2_state, "EMERGENCY_STOP")
        self.assertTrue(self.m.drive_reinit_required)
        self.assertFalse(self.m.teach_active)
        result = self.m.reset_estop()
        self.assertEqual(self.m.layer2_state, "BOOT")
        self.assertEqual(effects(result), ["RECHECK_MOTORS"])

    def test_fault_hold_latches_estop_and_keeps_teaching_active(self):
        self.enter()
        self.m.on_teach_event("fault_hold", "tracking error")
        self.assertEqual(self.m.layer2_state, "EMERGENCY_STOP")
        self.assertTrue(self.m.teach_active)


class ReplayTest(unittest.TestCase):
    def setUp(self):
        self.m = DemoStateMachine()
        self.m.on_motors_ready(True)
        self.m.request_transition("CALIBRATING")
        self.m.on_calibration_complete(True)
        self.m.request_transition("READY")

    def to_prep(self):
        self.m.request_transition("PREP_POSE")
        self.m.on_arm_motion_complete(True)
        self.assertEqual(self.m.layer3_state, "PREP_POSE")

    def test_replay_from_prep_and_back(self):
        self.assertFalse(self.m.request_transition("REPLAYING").accepted)  # IDLE, not PREP_POSE
        self.to_prep()
        result = self.m.request_transition("REPLAYING", name="teach_1")
        self.assertEqual(effects(result), ["REPLAY"])
        self.assertEqual(result.effects[0].data["name"], "teach_1")
        self.assertEqual(self.m.layer3_state, "REPLAYING")
        self.assertFalse(self.m.request_transition("OVER_POT").accepted)
        self.assertFalse(self.m.toggle_mode().accepted)
        self.m.on_replay_complete(True)
        self.assertEqual(self.m.layer3_state, "PREP_POSE")
        self.assertTrue(self.m.request_transition("OVER_POT").accepted)

    def test_failed_replay_latches_estop(self):
        self.to_prep()
        self.m.request_transition("REPLAYING")
        self.m.on_replay_complete(False, "MoveIt error_code=-1")
        self.assertEqual(self.m.layer2_state, "EMERGENCY_STOP")

    def test_refused_replay_stays_at_prep(self):
        self.to_prep()
        self.m.request_transition("REPLAYING")
        self.m.on_replay_refused("no recordings")
        self.assertEqual(self.m.layer3_state, "PREP_POSE")
        self.assertEqual(self.m.layer2_state, "READY")

    def test_replay_needs_auto(self):
        self.to_prep()
        self.m.toggle_mode()
        self.assertFalse(self.m.request_transition("REPLAYING").accepted)


class JoystickTest(unittest.TestCase):
    SHARE, L1 = 8, 4

    def press(self, mapper, index, snapshot):
        buttons = [0] * 13
        mapper.map([0.0] * 8, buttons, snapshot)
        buttons[index] = 1
        command, _ = mapper.map([0.0] * 8, buttons, snapshot)
        return command

    def test_share_toggles_teaching_and_l1_toggles_recording(self):
        mapper = JoystickEdgeMapper()
        self.assertEqual(self.press(mapper, self.SHARE, {"layer2_state": "STOWED"}).target, "TEACHING")
        self.assertEqual(self.press(mapper, self.SHARE, {"layer2_state": "TEACHING"}).target, "STOWED")
        self.assertEqual(
            self.press(mapper, self.L1, {"layer2_state": "TEACHING", "teach_recording": False}).target,
            "TEACH_RECORD_START",
        )
        self.assertEqual(
            self.press(mapper, self.L1, {"layer2_state": "TEACHING", "teach_recording": True}).target,
            "TEACH_RECORD_STOP",
        )

    def test_share_replays_from_prep_in_auto_only(self):
        mapper = JoystickEdgeMapper()
        ready = {"layer2_state": "READY", "layer3_state": "PREP_POSE", "mode": "AUTO"}
        self.assertEqual(self.press(mapper, self.SHARE, ready).target, "REPLAYING")
        self.assertIsNone(self.press(mapper, self.SHARE, dict(ready, mode="MANUAL")))
        self.assertIsNone(self.press(mapper, self.SHARE, dict(ready, layer3_state="OVER_POT")))


if __name__ == "__main__":
    unittest.main()
