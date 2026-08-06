# Iteration 3a summary

## Shipped

Iteration 3a establishes the profile-driven bringup and a hardware-free GUI
skeleton for the state design in `docs/state_machine_design.md`.

The seven launch profiles are:

- `hardware`: full physical-arm stack, ROS2 GUI, recorder, joystick, and MoveIt.
- `sim`: MoveIt fake hardware, ROS2 GUI, joystick, scene, and recorder.
- `lift-only`: isolated ROS2 GUI, joystick input, and recorder preparation.
- `arm-inspect`: CANdle, motor initialization, and read-only ROS2 GUI.
- `ui-dev`: mock GUI only, with no ROS graph or hardware.
- `hardware-legacy`: the pre-console hardware/MoveIt/joystick path.
- `preview`: preview stack with documented fake-hardware fallback until the
  MuJoCo controller bridge exists.

Both `kitchen_arm_system.launch.py` and `start_kitchen_arm.sh` consume the same
profile definitions. Explicit `start_*` launch values override profile
defaults, and tmux creates panes only for enabled components.

The GUI now includes:

- an always-visible Layer 2 strip with compact labels and full-name tooltips;
- a conditional Layer 3 READY-substate strip;
- a single Layer 4 tool indicator;
- tuple-driven state controls and the initialization and LIFT_UNKNOWN dialogs;
- a single bottom emergency-stop panel;
- inline Layer 2 and Layer 3 SVG state graphs displayed by `QWebEngineView`,
  with software rendering enforced across launch, tmux, and direct entry-point
  startup paths to avoid GPU compositor incompatibilities;
- a read-only five-joint Diagnostics panel; and
- a mock `StateBackend` implementing the design transitions and configurable
  visual delays for the `ui-dev` workflow.

The motor controller selector is labeled `Motor: Position PID`, while the
orthogonal state-machine mode is labeled `Operation: AUTO`, preventing the two
concepts from appearing to be one state level. `ui-dev` opens directly on the
System State tab.

`kitchen_qt/joy_mapping.py` records the design-document PS4 mapping for future
shared use. The existing `scripts/joy_arm_control.py` remains unchanged.

## Deferred to Iteration 3b

- the real `system_state_manager` ROS2 node;
- the lift driver and Arduino serial protocol;
- joystick integration with the new state model;
- MoveIt controller wiring used by the real state manager;
- real emergency-stop request, heartbeat, reset, and hardware safety wiring.

The GUI is not the safety authority. Until these 3b components exist, the new
state controls are a mock-only workflow; ROS2 profiles do not claim to enforce
the documented state machine.

## Verification

- Parsed every Python source file under `src/remibot_console` with `ast`.
- Built `remibot_console` and `remibot_bringup` with `colcon`.
- Confirmed the QtWebEngine document loads under the default software-rendering
  environment and updates Layer 2 and Layer 3 highlights in place.
- Exercised `ui-dev` end to end through Initialize, LIFT_UNKNOWN, Declare DOWN,
  STOWED, Enter Working, READY.IDLE, PREP_POSE, OVER_POT, STIRRING, and back to
  OVER_POT; button guards, tool indicator, state highlights, and diagnostics
  placeholders updated as expected.
- Validated each of the seven profile dictionaries, launch action plans, launch
  overrides, and tmux dry-run pane plans. Physical hardware profiles were not
  executed while the arm was under repair; their validation was deliberately
  non-actuating.
