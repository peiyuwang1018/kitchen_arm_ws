"""Qt-driven state-machine stand-in for hardware-free UI development."""

from __future__ import annotations

from typing import Callable

from PySide6.QtCore import QTimer

from .base import StateBackend, StateCallback, SystemStateSnapshot


class MockStateDriver(StateBackend):
    """Implement the design graph without ROS2 or robot hardware."""

    MOVING_DELAY_MS = 2000
    CALIBRATION_DELAY_MS = 500
    TOOL_APPROACH_DELAY_MS = 1500
    TOOL_ACTION_DELAY_MS = 1500
    STIR_ROTATION_DELAY_MS = 2000

    LAYER2_STABLE_STATES = {"STOWED", "READY"}
    LAYER3_STABLE_STATES = {"IDLE", "PREP_POSE", "OVER_POT", "HOLDING_TOOL"}
    TOOL_NAMES = {0: "NONE", 1: "SPOON", 2: "GRIPPER", 3: "SPATULA"}

    # The values record the event and guard from docs/state_machine_design.md.
    LAYER2_TRANSITIONS = {
        ("BOOT", "WAITING_MANUAL_INIT"): ("motors_ready", None),
        ("WAITING_MANUAL_INIT", "CALIBRATING"): ("user_confirm_init", None),
        ("CALIBRATING", "STOWED"): ("encoders_zeroed", None),
        ("STOWED", "READY"): ("user_enter_working", None),
        ("READY", "MOVING_TO_HOME"): ("user_stow", None),
        ("MOVING_TO_HOME", "STOWED"): ("arrived", None),
        ("*", "EMERGENCY_STOP"): ("estop_request", None),
        ("EMERGENCY_STOP", "BOOT"): ("user_reset", None),
    }
    LAYER3_TRANSITIONS = {
        ("IDLE", "PREP_POSE"): ("user_prep", None),
        ("PREP_POSE", "IDLE"): ("user_home", None),
        ("PREP_POSE", "OVER_POT"): ("user_over_pot", "mode == AUTO"),
        ("OVER_POT", "PREP_POSE"): ("user_prep", None),
        ("OVER_POT", "IDLE"): ("user_home", None),
        ("OVER_POT", "STIRRING"): (
            "user_stir",
            "mode == AUTO and tool in {0, 1}",
        ),
        ("STIRRING", "OVER_POT"): ("rotation_complete", "stop_requested"),
        ("STIRRING", "STIRRING"): (
            "rotation_complete",
            "not stop_requested",
        ),
        ("PREP_POSE", "APPROACHING_TOOL_N"): ("dock_or_undock", "tool guard"),
        ("APPROACHING_TOOL_N", "DOCKING"): ("at_waypoint", "next_action == DOCK"),
        ("APPROACHING_TOOL_N", "UNDOCKING"): (
            "at_waypoint",
            "next_action == UNDOCK",
        ),
        ("DOCKING", "APPROACHING_TOOL_N"): ("trajectory_complete", None),
        ("UNDOCKING", "APPROACHING_TOOL_N"): ("trajectory_complete", None),
        ("APPROACHING_TOOL_N", "PREP_POSE"): ("exit_sequence_complete", None),
    }
    TRANSITION_TABLE = {
        "layer2": LAYER2_TRANSITIONS,
        "layer3": LAYER3_TRANSITIONS,
    }

    def __init__(self, delay_scale: float = 1.0, auto_boot: bool = True) -> None:
        super().__init__()
        if delay_scale < 0:
            raise ValueError("delay_scale must be non-negative")
        self.delay_scale = delay_scale
        self.system_state = "BOOT"
        self.substate: str | None = None
        self.current_tool = 0
        self.mode = "AUTO"
        self.emergency_stop = False
        self.next_action: str | None = None
        self.operation_phase = ""
        self.replay_name = ""
        self._target_tool: int | None = None
        self._stop_stirring = False
        self._callbacks: list[StateCallback] = []
        self._timer = QTimer(self)
        self._timer.setSingleShot(True)
        self._pending_callback: Callable[[], None] | None = None
        self._timer.timeout.connect(self._complete_delay)
        if auto_boot:
            self._schedule(0, lambda: self._set_layer2("WAITING_MANUAL_INIT"))

    def state_snapshot(self) -> SystemStateSnapshot:
        return SystemStateSnapshot(
            layer2_state=self.system_state,
            layer3_state=self.substate,
            current_tool=self.current_tool,
            mode=self.mode,
            emergency_stop=self.emergency_stop,
            operation_phase=self.operation_phase if self.substate == "REPLAYING" else "",
            replay_name=self.replay_name if self.substate == "REPLAYING" else "",
            simulated=True,
        )

    def subscribe_state(self, callback: StateCallback) -> None:
        if callback not in self._callbacks:
            self._callbacks.append(callback)
        callback(self.state_snapshot())

    def request_transition(self, target_state: str, name: str = "") -> tuple[bool, str]:
        target = target_state.strip().upper()
        if not target:
            return False, "Target state is empty"
        if target == "SHUTDOWN" and (self.emergency_stop or self.system_state in {"BOOT", "WAITING_MANUAL_INIT"}):
            self._quit_soon()
            return True, "Mock: closing the console"
        if self.emergency_stop:
            return False, "Transitions are blocked during EMERGENCY_STOP"
        if self._timer.isActive():
            if self.substate == "STIRRING" and target == "OVER_POT":
                self._stop_stirring = True
                return True, "Stirring will stop after the current rotation"
            return False, f"Transition in progress: {self.system_state}"
        if target == "SHUTDOWN":
            return self._request_shutdown()
        if self.mode == "MANUAL":
            return False, "Motion transitions are disabled in MANUAL mode"
        if target == "REPLAYING":
            return self._mock_replay(name)

        handler = self._layer2_request(target)
        if handler is not None:
            return handler
        if self.system_state == "READY":
            handler = self._layer3_request(target)
            if handler is not None:
                return handler
        return False, (
            f"Transition to {target} is not valid from "
            f"{self.system_state}.{self.substate or '-'}"
        )

    def preview_trajectory(self, joint_names, times, positions) -> tuple[bool, str]:
        self.last_preview = (list(joint_names), list(times), list(positions))
        duration = times[-1] - times[0] if len(times) > 1 else 0.0
        return True, f"mock backend: {duration:.1f} s preview not shown (no RViz)"

    def request_estop(self) -> tuple[bool, str]:
        if self.emergency_stop:
            return False, "EMERGENCY_STOP is already active"
        self._cancel_delay()
        self.emergency_stop = True
        self.next_action = None
        self._target_tool = None
        self._stop_stirring = False
        self._set_layer2("EMERGENCY_STOP")
        return True, "Emergency stop latched"

    def reset_from_estop(self) -> tuple[bool, str]:
        if not self.emergency_stop:
            return False, "Reset is only valid in EMERGENCY_STOP"
        self.emergency_stop = False
        self.mode = "AUTO"
        self._set_layer2("BOOT")
        self._schedule(0, lambda: self._set_layer2("WAITING_MANUAL_INIT"))
        return True, "Reset accepted; full calibration is required"

    def toggle_mode(self) -> tuple[bool, str]:
        if self.emergency_stop:
            return False, "Mode changes are blocked during EMERGENCY_STOP"
        if not self._is_stable():
            return False, "Mode changes are permitted only in stable states"
        self.mode = "MANUAL" if self.mode == "AUTO" else "AUTO"
        self._notify()
        return True, f"Mode changed to {self.mode}"

    def _layer2_request(self, target: str) -> tuple[bool, str] | None:
        current = self.system_state
        if current == "BOOT" and target == "WAITING_MANUAL_INIT":
            self._set_layer2(target)
            return True, "Motor readiness simulated"
        if current == "WAITING_MANUAL_INIT" and target == "CALIBRATING":
            self._set_layer2("CALIBRATING")
            self._schedule(self.CALIBRATION_DELAY_MS, self._finish_calibration)
            return True, "Calibration started"
        if current == "STOWED" and target == "READY":
            self._set_layer2("READY")
            return True, "Arm is at home; entered READY"
        if current == "READY" and target == "STOWED":
            self.next_action = "TO_STOWED"
            self._set_layer2("MOVING_TO_HOME")
            self._schedule(self.MOVING_DELAY_MS, self._finish_moving_home)
            return True, "Stow started; moving arm home"
        return None

    def _layer3_request(self, target: str) -> tuple[bool, str] | None:
        current = self.substate
        if current == "IDLE" and target == "PREP_POSE":
            self._set_substate("PREP_POSE")
            return True, "Entered prep pose"
        if current in {"PREP_POSE", "OVER_POT"} and target == "IDLE":
            self._set_substate("IDLE")
            return True, "Returned to home/IDLE"
        if current == "PREP_POSE" and target == "OVER_POT":
            self._set_substate("OVER_POT")
            return True, "Entered over-pot pose"
        if current == "OVER_POT" and target == "PREP_POSE":
            self._set_substate("PREP_POSE")
            return True, "Returned to prep pose"
        if current == "OVER_POT" and target == "STIRRING":
            if self.current_tool not in {0, 1}:
                return False, "STIRRING requires NONE or SPOON"
            self._stop_stirring = False
            self._set_substate("STIRRING")
            self._schedule(self.STIR_ROTATION_DELAY_MS, self._finish_stir_rotation)
            return True, "Stirring rotation started"
        if current == "PREP_POSE" and target.startswith("APPROACHING_TOOL_"):
            try:
                tool = int(target.rsplit("_", 1)[1])
            except ValueError:
                return False, f"Invalid tool target: {target}"
            if tool not in self.TOOL_NAMES or tool == 0:
                return False, f"Invalid tool target: {tool}"
            if self.current_tool == 0:
                intent = "DOCK"
            elif self.current_tool == tool:
                intent = "UNDOCK"
            else:
                return False, "Undock the current tool before selecting another"
            self.next_action = intent
            self._target_tool = tool
            self._set_substate(f"APPROACHING_TOOL_{tool}")
            self._schedule(self.TOOL_APPROACH_DELAY_MS, self._arrive_at_tool)
            return True, f"{intent.title()} tool {tool} flow started"
        return None

    def _mock_replay(self, name: str) -> tuple[bool, str]:
        """ui-dev stand-in for the state manager's replay: the same phases, no motion."""
        if self.system_state != "READY" or self.substate != "PREP_POSE":
            return False, "replay starts from PREP_POSE"
        from remibot_console import teach_recording as tr
        try:
            rec = tr.load_recording(tr.resolve_recording(name))
            duration = tr.replay_points(rec)[-1][0]
        except (tr.RecordingError, OSError) as exc:
            return False, f"replay not started: {exc}"
        self.replay_name = rec.name
        self._set_substate("REPLAYING")
        steps = [("REPLAY_TURN_J1", 600), ("REPLAY_APPROACH", 900), ("REPLAY_RUN", int(duration * 1000)),
                 ("REPLAY_RETRACT", 900)]

        def run(index: int) -> None:
            if index == len(steps):
                self.operation_phase = ""
                self._set_substate("PREP_POSE")
                return
            self.operation_phase = steps[index][0]
            self._notify()
            self._schedule(steps[index][1], lambda: run(index + 1))
        run(0)
        return True, f"Mock: replaying {rec.label}"

    def _finish_calibration(self) -> None:
        self._set_layer2("STOWED")

    def _finish_moving_home(self) -> None:
        self.next_action = None
        self._set_layer2("STOWED")
        if getattr(self, "_shutdown_after_stow", False):
            self._shutdown_after_stow = False
            self._quit_soon()

    def _request_shutdown(self) -> tuple[bool, str]:
        # ui-dev stand-in for the state manager's SHUTDOWN: close the GUI.
        if self.system_state == "STOWED":
            self._quit_soon()
            return True, "Mock: closing the console"
        if self.system_state == "READY" and self.substate in {"IDLE", "PREP_POSE"} and self.mode == "AUTO":
            accepted, reason = self.request_transition("STOWED")
            if accepted:
                self._shutdown_after_stow = True
                return True, "Mock: stowing, then closing the console"
            return accepted, reason
        return False, "Shut down from STOWED, MANUAL INIT or ESTOP, or from READY at IDLE or PREP_POSE"

    @staticmethod
    def _quit_soon() -> None:
        from PySide6.QtWidgets import QApplication

        QTimer.singleShot(800, QApplication.quit)

    def _arrive_at_tool(self) -> None:
        action_states = {"DOCK": "DOCKING", "UNDOCK": "UNDOCKING"}
        self._set_substate(action_states[self.next_action])
        self._schedule(self.TOOL_ACTION_DELAY_MS, self._finish_tool_action)

    def _finish_tool_action(self) -> None:
        if self.next_action == "DOCK":
            self.current_tool = int(self._target_tool)
        else:
            self.current_tool = 0
        approach_state = f"APPROACHING_TOOL_{self._target_tool}"
        self._set_substate(approach_state)
        self._schedule(self.TOOL_APPROACH_DELAY_MS, self._finish_tool_return)

    def _finish_tool_return(self) -> None:
        self.next_action = None
        self._target_tool = None
        self._set_substate("PREP_POSE")

    def _finish_stir_rotation(self) -> None:
        if self._stop_stirring:
            self._stop_stirring = False
            self._set_substate("OVER_POT")
            return
        self._notify()
        self._schedule(self.STIR_ROTATION_DELAY_MS, self._finish_stir_rotation)

    def _set_layer2(self, state: str) -> None:
        was_ready = self.system_state == "READY"
        self.system_state = state
        if state == "READY" and not was_ready:
            self.substate = "IDLE"
        elif state != "READY":
            self.substate = None
        self._notify()

    def _set_substate(self, state: str) -> None:
        self.substate = state
        self._notify()

    def _is_stable(self) -> bool:
        if self.system_state not in self.LAYER2_STABLE_STATES:
            return False
        if self.system_state != "READY":
            return True
        return self.substate in self.LAYER3_STABLE_STATES

    def _schedule(self, delay_ms: int, callback: Callable[[], None]) -> None:
        self._pending_callback = callback
        scaled_delay = max(0, round(delay_ms * self.delay_scale))
        self._timer.start(scaled_delay)

    def _complete_delay(self) -> None:
        callback = self._pending_callback
        self._pending_callback = None
        if callback is not None and not self.emergency_stop:
            callback()

    def _cancel_delay(self) -> None:
        self._timer.stop()
        self._pending_callback = None

    def _notify(self) -> None:
        snapshot = self.state_snapshot()
        for callback in tuple(self._callbacks):
            callback(snapshot)
