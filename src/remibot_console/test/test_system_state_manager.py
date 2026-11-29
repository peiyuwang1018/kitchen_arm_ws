from pathlib import Path
import math
import time
import unittest

from sensor_msgs.msg import JointState

from remibot_console.system_state_manager import (
    DemoStateMachine,
    JoystickEdgeMapper,
    JoystickHeartbeat,
    PoseConfigurationError,
    STIR_INTER_ROTATION_FEEDBACK_TIMEOUT_SEC,
    STIR_START_MOVE_TIMEOUT_SEC,
    SystemStateManager,
    TransitionReplayCache,
    TransitionDebouncer,
    TransitionResult,
    cartesian_attempt_can_retry,
    joint_state_is_complete_and_fresh,
    joint_state_is_newer_complete_and_fresh,
    joint_position_errors,
    inter_rotation_feedback_ready,
    lift_state_is_trusted_bottom,
    load_pose_configuration,
    manual_joint_target_from_axes,
    ordered_joint_positions,
    ordered_planning_joint_state,
)


POSES_FILE = (
    Path(__file__).resolve().parents[2]
    / "remibot_bringup"
    / "config"
    / "poses.yaml"
)


class DemoStateMachineTest(unittest.TestCase):
    def setUp(self):
        self.machine = DemoStateMachine(safe_lifting_available=True)

    def boot_to_lift_unknown(self):
        self.assertTrue(self.machine.on_motors_ready(True).accepted)
        self.assertEqual(self.machine.layer2_state, "WAITING_MANUAL_INIT")
        result = self.machine.request_transition("CALIBRATING")
        self.assertEqual([effect.name for effect in result.effects], ["START_CALIBRATION"])
        result = self.machine.on_calibration_complete(True)
        self.assertEqual(self.machine.layer2_state, "CHECK_LIFT_STATE")
        self.assertEqual([effect.name for effect in result.effects], ["CHECK_LIFT_STATE"])
        self.machine.on_lift_state_checked(False)
        self.assertEqual(self.machine.layer2_state, "LIFT_UNKNOWN")

    def reach_stowed_through_homing(self):
        self.boot_to_lift_unknown()
        result = self.machine.request_transition("MOVING_TO_SAFE_LIFTING")
        self.assertTrue(result.accepted)
        self.assertEqual(self.machine.next_action, "HOMING")
        self.assertEqual(result.effects[0].data["pose"], "safe_lifting")
        result = self.machine.on_arm_motion_complete(True)
        self.assertEqual(self.machine.layer2_state, "HOMING_LIFT")
        self.assertEqual(result.effects[0].name, "LIFT_HOME")
        result = self.machine.on_lift_event("homed")
        self.assertEqual(self.machine.layer2_state, "MOVING_TO_HOME")
        self.assertEqual(self.machine.next_action, "TO_STOWED")
        self.assertEqual(result.effects[0].data["pose"], "home")
        self.machine.on_arm_motion_complete(True)
        self.assertEqual(self.machine.layer2_state, "STOWED")

    def reach_ready(self):
        self.reach_stowed_through_homing()
        result = self.machine.request_transition("READY")
        self.assertEqual(self.machine.layer2_state, "MOVING_TO_SAFE_LIFTING")
        self.assertEqual(self.machine.next_action, "RAISE")
        self.assertEqual(result.effects[0].data["pose"], "safe_lifting")
        result = self.machine.on_arm_motion_complete(True)
        self.assertEqual(self.machine.layer2_state, "LIFTING_UP")
        self.assertEqual(result.effects[0].name, "LIFT_GOTO_UP")
        self.machine.on_lift_event("reached", 65000)
        self.assertEqual(self.machine.layer2_state, "MOVING_TO_HOME")
        self.assertEqual(self.machine.next_action, "TO_READY")
        self.machine.on_arm_motion_complete(True)
        self.assertEqual(self.machine.layer2_state, "READY")
        self.assertEqual(self.machine.layer3_state, "IDLE")

    def test_full_layer2_homing_raise_and_stow_routes(self):
        self.reach_ready()
        result = self.machine.request_transition("STOWED")
        self.assertTrue(result.accepted)
        self.assertEqual(self.machine.next_action, "STOW")
        self.assertEqual(result.effects[0].data["pose"], "safe_lifting")
        result = self.machine.on_arm_motion_complete(True)
        self.assertEqual(self.machine.layer2_state, "LIFTING_DOWN")
        self.assertEqual(result.effects[0].name, "LIFT_GOTO_DOWN")
        self.machine.on_lift_event("limit_hit")
        self.assertEqual(self.machine.next_action, "TO_STOWED")
        self.machine.on_arm_motion_complete(True)
        self.assertEqual(self.machine.layer2_state, "STOWED")

    def test_lift_check_requires_homed_and_physical_limit(self):
        cases = (
            (True, True, True),
            (False, True, False),
            (True, False, False),
            (False, False, False),
        )
        for homed, limit_triggered, expected in cases:
            with self.subTest(homed=homed, limit_triggered=limit_triggered):
                lift_state = {
                    "homed": homed,
                    "limit_triggered": limit_triggered,
                    "position": 0,
                }
                trusted_bottom = lift_state_is_trusted_bottom(lift_state)
                self.assertEqual(trusted_bottom, expected)

                machine = DemoStateMachine(safe_lifting_available=True)
                machine._set_layer2("CHECK_LIFT_STATE")
                machine.on_lift_state_checked(trusted_bottom)
                self.assertEqual(
                    machine.layer2_state,
                    "STOWED" if expected else "LIFT_UNKNOWN",
                )

    def test_declare_up_uses_trust_up_then_home(self):
        self.boot_to_lift_unknown()
        result = self.machine.request_transition("READY")
        self.assertEqual(self.machine.layer2_state, "MOVING_TO_HOME")
        self.assertEqual(self.machine.next_action, "TO_READY")
        self.assertEqual(
            [effect.name for effect in result.effects],
            ["LIFT_TRUST_UP", "MOVE_JOINT_POSE"],
        )
        self.machine.on_arm_motion_complete(True)
        self.assertEqual(self.machine.layer2_state, "MOVING_TO_HOME")
        self.machine.on_lift_event("trusted_up")
        self.assertEqual(self.machine.layer2_state, "READY")

    def test_layer3_pose_round_trip_and_auto_guard(self):
        self.reach_ready()
        result = self.machine.request_transition("PREP_POSE")
        self.assertEqual(result.effects[0].data["pose"], "prep")
        self.assertEqual(self.machine.layer3_state, "IDLE")
        self.machine.on_arm_motion_complete(True)
        self.assertEqual(self.machine.layer3_state, "PREP_POSE")
        self.machine.toggle_mode()
        self.assertFalse(self.machine.request_transition("OVER_POT").accepted)
        auto_result = self.machine.toggle_mode()
        self.assertEqual(
            [effect.name for effect in auto_result.effects],
            ["EXIT_MANUAL_CONTROL", "MOVE_JOINT_POSE"],
        )
        self.machine.on_arm_motion_complete(True)
        self.machine.request_transition("OVER_POT")
        self.machine.on_arm_motion_complete(True)
        self.assertEqual(self.machine.layer3_state, "OVER_POT")
        self.machine.request_transition("PREP_POSE")
        self.machine.on_arm_motion_complete(True)
        self.assertEqual(self.machine.layer3_state, "PREP_POSE")

    def test_stirring_checks_stop_only_between_atomic_rotations(self):
        self.reach_ready()
        self.machine.request_transition("PREP_POSE")
        self.machine.on_arm_motion_complete(True)
        self.machine.request_transition("OVER_POT")
        self.machine.on_arm_motion_complete(True)
        result = self.machine.request_transition("STIRRING", stir_direction="CCW")
        self.assertEqual(result.effects[0].data["direction"], "CCW")
        result = self.machine.on_stir_rotation_complete(True)
        self.assertEqual(self.machine.layer3_state, "STIRRING")
        self.assertEqual(result.effects[0].name, "START_STIR_ROTATION")
        stop = self.machine.request_transition("OVER_POT")
        self.assertTrue(stop.accepted)
        self.assertEqual(self.machine.layer3_state, "STIRRING")
        result = self.machine.on_stir_rotation_complete(True)
        self.assertEqual(self.machine.layer3_state, "OVER_POT")
        self.assertEqual(result.effects, ())

    def test_stop_during_inter_rotation_wait_skips_next_start_motion(self):
        self.reach_ready()
        self.machine.request_transition("PREP_POSE")
        self.machine.on_arm_motion_complete(True)
        self.machine.request_transition("OVER_POT")
        self.machine.on_arm_motion_complete(True)
        self.machine.request_transition("STIRRING")

        completed = self.machine.on_stir_rotation_complete(True)
        self.assertEqual(completed.effects[0].name, "START_STIR_ROTATION")
        stop = self.machine.request_transition("OVER_POT")
        self.assertTrue(stop.accepted)

        boundary = self.machine.complete_stir_boundary_if_stop_requested()
        self.assertIsNotNone(boundary)
        self.assertEqual(self.machine.layer3_state, "OVER_POT")
        self.assertEqual(boundary.effects, ())

    def test_adapter_consumes_boundary_stop_before_any_ik_or_move_access(self):
        self.reach_ready()
        self.machine.request_transition("PREP_POSE")
        self.machine.on_arm_motion_complete(True)
        self.machine.request_transition("OVER_POT")
        self.machine.on_arm_motion_complete(True)
        self.machine.request_transition("STIRRING")
        self.machine.on_stir_rotation_complete(True)
        self.machine.request_transition("OVER_POT")

        class BoundaryAdapter:
            def __init__(adapter, machine):
                adapter.machine = machine
                adapter._inter_rotation_waiting = True
                adapter._stir_start_ready = True
                adapter.applied = []
                adapter.phase = "WAITING_FOR_ROTATION_SETTLE"

            def _clear_inter_rotation_wait(adapter):
                adapter._inter_rotation_waiting = False

            def _apply_result(adapter, result, *, internal=False):
                adapter.applied.append((result, internal))

            def _set_stir_phase(adapter, phase):
                adapter.phase = phase

        adapter = BoundaryAdapter(self.machine)
        handled = SystemStateManager._start_stir_rotation(adapter, "CW")
        self.assertTrue(handled)
        self.assertFalse(adapter._inter_rotation_waiting)
        self.assertFalse(adapter._stir_start_ready)
        self.assertEqual(adapter.phase, "")
        self.assertEqual(self.machine.layer3_state, "OVER_POT")
        self.assertEqual(adapter.applied[0][0].effects, ())

    def test_stow_during_stirring_waits_for_rotation_boundary(self):
        self.reach_ready()
        self.machine.request_transition("PREP_POSE")
        self.machine.on_arm_motion_complete(True)
        self.machine.request_transition("OVER_POT")
        self.machine.on_arm_motion_complete(True)
        self.machine.request_transition("STIRRING")
        queued = self.machine.request_transition("STOWED")
        self.assertTrue(queued.accepted)
        self.assertEqual(queued.effects, ())
        self.assertEqual(self.machine.layer3_state, "STIRRING")
        result = self.machine.on_stir_rotation_complete(True)
        self.assertEqual(self.machine.layer2_state, "MOVING_TO_SAFE_LIFTING")
        self.assertEqual(self.machine.next_action, "STOW")
        self.assertEqual(result.effects[0].data["pose"], "safe_lifting")

    def test_mode_toggle_matches_exact_stable_state_whitelist(self):
        for layer2 in ("STOWED", "LIFT_UNKNOWN"):
            with self.subTest(layer2=layer2):
                machine = DemoStateMachine(safe_lifting_available=True)
                machine._set_layer2(layer2)
                self.assertTrue(machine.toggle_mode().accepted)

        for layer3 in ("IDLE", "PREP_POSE", "OVER_POT", "HOLDING_TOOL"):
            with self.subTest(layer3=layer3):
                machine = DemoStateMachine(safe_lifting_available=True)
                machine._set_layer2("READY")
                machine.layer3_state = layer3
                self.assertTrue(machine.toggle_mode().accepted)

        self.machine._set_layer2("WAITING_MANUAL_INIT")
        self.assertFalse(self.machine.toggle_mode().accepted)
        self.assertEqual(self.machine.mode, "AUTO")

    def test_manual_to_auto_always_reestablishes_prep_pose(self):
        self.reach_ready()
        self.machine.request_transition("PREP_POSE")
        self.machine.on_arm_motion_complete(True)
        entered = self.machine.toggle_mode()
        self.assertEqual(entered.effects[0].name, "ENTER_MANUAL_CONTROL")

        result = self.machine.toggle_mode()

        self.assertTrue(result.accepted)
        self.assertEqual(self.machine.mode, "AUTO")
        self.assertEqual(
            [effect.name for effect in result.effects],
            ["EXIT_MANUAL_CONTROL", "MOVE_JOINT_POSE"],
        )
        self.assertEqual(result.effects[1].data["pose"], "prep")
        self.assertFalse(self.machine.request_transition("OVER_POT").accepted)
        completed = self.machine.on_arm_motion_complete(True)
        self.assertTrue(completed.accepted)
        self.assertEqual(self.machine.layer3_state, "PREP_POSE")

    def test_mode_toggle_rejects_all_lift_and_calibration_transitional_states(self):
        transitional_states = (
            "MOVING_TO_SAFE_LIFTING",
            "LIFTING_UP",
            "LIFTING_DOWN",
            "MOVING_TO_HOME",
            "CALIBRATING",
            "HOMING_LIFT",
        )
        for layer2 in transitional_states:
            with self.subTest(layer2=layer2):
                machine = DemoStateMachine(safe_lifting_available=True)
                machine._set_layer2(layer2)
                result = machine.toggle_mode()
                self.assertFalse(result.accepted)
                self.assertIn("stable state", result.reason)
                self.assertEqual(machine.mode, "AUTO")

    def test_estop_is_latched_and_reset_returns_to_boot(self):
        self.boot_to_lift_unknown()
        result = self.machine.request_estop("test")
        self.assertEqual(self.machine.layer2_state, "EMERGENCY_STOP")
        self.assertEqual(result.effects[0].name, "STOP_ALL")
        self.assertFalse(self.machine.request_transition("STOWED").accepted)
        result = self.machine.reset_estop()
        self.assertEqual(self.machine.layer2_state, "BOOT")
        self.assertEqual(result.effects[0].name, "RECHECK_MOTORS")

    def test_demo_rejects_tool_states(self):
        self.reach_ready()
        for target in ("HOLDING_TOOL", "APPROACHING_TOOL_1", "DOCKING", "UNDOCKING"):
            with self.subTest(target=target):
                self.assertFalse(self.machine.request_transition(target).accepted)
                self.assertEqual(self.machine.current_tool, 0)

    def test_uncalibrated_core_blocks_ready_motion(self):
        machine = DemoStateMachine(safe_lifting_available=False)
        machine.on_motors_ready(True)
        machine.request_transition("CALIBRATING")
        machine.on_calibration_complete(True)
        machine.on_lift_state_checked(False)
        result = machine.request_transition("READY")
        self.assertFalse(result.accepted)
        self.assertIn("not calibrated", result.reason)


class JoystickMappingTest(unittest.TestCase):
    def setUp(self):
        self.mapper = JoystickEdgeMapper()
        self.axes = [0.0] * 8
        self.snapshot = {
            "layer2_state": "READY",
            "layer3_state": "IDLE",
            "mode": "AUTO",
            "stir_direction": "CW",
        }

    def press(self, button):
        buttons = [0] * 10
        buttons[button] = 1
        command, _ = self.mapper.map(self.axes, buttons, self.snapshot)
        self.mapper.map(self.axes, [0] * 10, self.snapshot)
        return command

    def test_preset_and_stir_buttons_map_to_requests(self):
        self.assertEqual(self.press(2).target, "PREP_POSE")
        self.snapshot["layer3_state"] = "PREP_POSE"
        self.assertEqual(self.press(3).target, "OVER_POT")
        self.snapshot["layer3_state"] = "OVER_POT"
        self.assertEqual(self.press(4).stir_direction, "CW")
        self.assertEqual(self.press(5).stir_direction, "CCW")

    def test_opposite_shoulder_stops_current_stir_direction(self):
        self.snapshot["layer3_state"] = "STIRRING"
        self.snapshot["stir_direction"] = "CW"
        self.assertIsNone(self.press(4))
        self.assertEqual(self.press(5).target, "OVER_POT")

        self.snapshot["stir_direction"] = "CCW"
        self.assertIsNone(self.press(5))
        self.assertEqual(self.press(4).target, "OVER_POT")

    def test_square_remains_backup_stir_stop(self):
        self.snapshot["layer3_state"] = "STIRRING"
        self.assertEqual(self.press(3).target, "OVER_POT")

    def test_options_has_estop_priority(self):
        buttons = [0] * 10
        buttons[2] = 1
        buttons[9] = 1
        command, _ = self.mapper.map(self.axes, buttons, self.snapshot)
        self.assertEqual(command.kind, "ESTOP")

    def test_manual_mode_ignores_all_preset_buttons(self):
        self.snapshot["mode"] = "MANUAL"
        self.assertIsNone(self.press(2))
        self.snapshot["layer3_state"] = "PREP_POSE"
        self.assertIsNone(self.press(3))
        self.snapshot["layer3_state"] = "OVER_POT"
        self.assertIsNone(self.press(0))

    def test_dpad_is_reported_for_debug_only(self):
        self.axes[6] = -1.0
        command, dpad = self.mapper.map(self.axes, [0] * 10, self.snapshot)
        self.assertIsNone(command)
        self.assertEqual(dpad, (-1, 0))


class HeartbeatAndConfigTest(unittest.TestCase):
    def test_manual_axes_use_legacy_mapping_and_joint_limits(self):
        current = (0.0, 1.0, 1.0, 0.0, 0.0)
        axes = [0.5, -1.0, 1.0, -0.5, 0.25, -1.0, 0.0, 0.0]

        target, active = manual_joint_target_from_axes(current, axes)

        self.assertTrue(active)
        expected = (0.012, 0.976, 1.006, -0.024, -0.012)
        for actual, wanted in zip(target, expected):
            self.assertAlmostEqual(actual, wanted)

        limited, active = manual_joint_target_from_axes(
            (-math.pi, 0.0, 0.0, -1.833, -2.0 * math.pi),
            [-1.0, -1.0, 1.0, -1.0, -1.0, -1.0],
        )
        self.assertTrue(active)
        self.assertEqual(
            limited,
            (-math.pi, 0.0, 0.0, -1.833, -2.0 * math.pi),
        )

    def test_inter_rotation_gate_continues_on_first_complete_new_feedback(self):
        message = JointState()
        message.name = ["joint1", "joint2", "joint3", "joint4", "joint5"]
        message.position = [0.0] * 5

        self.assertEqual(STIR_INTER_ROTATION_FEEDBACK_TIMEOUT_SEC, 2.0)
        self.assertFalse(
            inter_rotation_feedback_ready(message, 11.9, 11.9, 10, 10)
        )
        self.assertTrue(
            inter_rotation_feedback_ready(message, 11.9, 11.9, 11, 10)
        )

    def test_joint_position_errors_reports_reordered_five_axis_residuals(self):
        message = JointState()
        message.name = ["joint5", "joint3", "joint1", "joint4", "joint2"]
        message.position = [5.1, 3.1, 1.1, 4.1, 2.1]

        errors = joint_position_errors(message, (1.0, 2.0, 3.0, 4.0, 5.0))
        self.assertIsNotNone(errors)
        for name in ("joint1", "joint2", "joint3", "joint4", "joint5"):
            self.assertAlmostEqual(errors[name], -0.1)

    def test_stir_start_move_timeout_includes_hardware_timing_margin(self):
        self.assertEqual(STIR_START_MOVE_TIMEOUT_SEC, 20.0)

    def test_cartesian_start_state_requires_complete_fresh_feedback(self):
        message = JointState()
        message.name = ["joint5", "joint3", "joint1", "joint4", "joint2"]
        message.position = [5.0, 3.0, 1.0, 4.0, 2.0]
        message.velocity = [0.5, 0.3, 0.1, 0.4, 0.2]
        now = time.monotonic()

        self.assertTrue(joint_state_is_complete_and_fresh(message, now, now + 0.49))
        self.assertFalse(joint_state_is_complete_and_fresh(message, now, now + 0.51))

        incomplete = JointState()
        incomplete.name = ["joint1", "joint2", "joint3", "joint4"]
        incomplete.position = [1.0, 2.0, 3.0, 4.0]
        self.assertFalse(joint_state_is_complete_and_fresh(incomplete, now, now))
        self.assertFalse(
            joint_state_is_newer_complete_and_fresh(message, now, now, 10, 10)
        )
        self.assertTrue(
            joint_state_is_newer_complete_and_fresh(message, now, now, 11, 10)
        )

        ordered = ordered_planning_joint_state(message)
        self.assertEqual(ordered.name, ["joint1", "joint2", "joint3", "joint4", "joint5"])
        self.assertEqual(list(ordered.position), [1.0, 2.0, 3.0, 4.0, 5.0])
        self.assertEqual(list(ordered.velocity), [0.1, 0.2, 0.3, 0.4, 0.5])
        self.assertEqual(
            ordered_joint_positions(message),
            (1.0, 2.0, 3.0, 4.0, 5.0),
        )

        missing_ik_joint = JointState()
        missing_ik_joint.name = ["joint1", "joint2", "joint3", "joint4"]
        missing_ik_joint.position = [1.0, 2.0, 3.0, 4.0]
        with self.assertRaisesRegex(ValueError, "joint5"):
            ordered_joint_positions(missing_ik_joint)

    def test_cartesian_failure_allows_exactly_one_retry(self):
        self.assertTrue(cartesian_attempt_can_retry(1))
        self.assertFalse(cartesian_attempt_can_retry(2))

    def test_heartbeat_uses_monotonic_deadline_and_exempts_boot_estop(self):
        heartbeat = JoystickHeartbeat(3.0)
        self.assertFalse(heartbeat.expired(10.0, "BOOT"))
        self.assertFalse(heartbeat.expired(20.0, "WAITING_MANUAL_INIT"))
        self.assertFalse(heartbeat.expired(22.9, "WAITING_MANUAL_INIT"))
        self.assertTrue(heartbeat.expired(23.1, "WAITING_MANUAL_INIT"))
        heartbeat.observe(30.0)
        self.assertFalse(heartbeat.expired(32.9, "READY"))
        self.assertTrue(heartbeat.expired(33.1, "READY"))
        self.assertFalse(heartbeat.expired(100.0, "EMERGENCY_STOP"))

    def test_pose_loader_enforces_safe_lifting_latch_and_distinct_prep(self):
        with self.assertRaises(PoseConfigurationError):
            load_pose_configuration(POSES_FILE)
        config = load_pose_configuration(POSES_FILE, allow_uncalibrated=True)
        self.assertFalse(config.safe_lifting_calibrated)
        self.assertEqual(config.lift_up_position, 76500)
        self.assertEqual(config.lift_timeout_sec, 120.0)
        self.assertEqual(
            config.poses["safe_lifting"],
            (0.0, 0.244, 0.785, 1.047, 0.0),
        )
        self.assertEqual(config.poses["prep"], (0.0, 0.471, 0.436, 0.035, 0.0))
        self.assertNotEqual(config.poses["prep"], config.poses["safe_lifting"])

    def test_transition_request_ids_are_idempotent_and_payload_bound(self):
        cache = TransitionReplayCache(max_entries=2)
        result = TransitionResult(True, "mode changed")
        cache.remember("request-1", ("TOGGLE_MODE", "CW"), result)
        self.assertIs(
            cache.lookup("request-1", ("TOGGLE_MODE", "CW")),
            result,
        )
        with self.assertRaises(ValueError):
            cache.lookup("request-1", ("READY", "CW"))

    def test_duplicate_payloads_are_debounced_even_with_different_ids(self):
        debounce = TransitionDebouncer(0.25)
        fingerprint = ("TOGGLE_MODE", "CW")
        self.assertTrue(debounce.accept(fingerprint, 10.0))
        self.assertFalse(debounce.accept(fingerprint, 10.1))
        self.assertTrue(debounce.accept(fingerprint, 10.35))


if __name__ == "__main__":
    unittest.main()
