# Remibot State Machine Design

Status: **Active (source of truth for Iterations 3a and 3b)**

This document defines the three-layer state model for the Remibot kitchen-arm
system. All state machine code, mock drivers, and GUI panel logic must reference
this document. If implementation reveals gaps or contradictions, update this
document — do not silently deviate.

## Scope and terminology

The Remibot system consists of a 5-DOF arm mounted on a single-axis lift column,
controlled through a Qt GUI, a PS4-style joystick, and (in the future) MoveIt2
motion planning. The state model must express:

- Whether the system is ready to do work (Layer 2)
- What kind of work is happening within the ready state (Layer 3)
- Which tool, if any, is currently attached (Layer 4)
- Whether joystick input is treated as automatic-mode preset triggers or
  manual-mode continuous control (orthogonal AUTO/MANUAL attribute)

Terminology:
- **Stable state**: a state the system can remain in indefinitely, waiting for
  user input. Stable states accept joystick and GUI commands.
- **Transitional state**: a state representing a motion or physical process in
  progress. Transitional states are atomic — they ignore all user input except
  emergency stop.
- **home / init pose**: the joint configuration to which each motor's encoder
  is zeroed during manual calibration. Same joint values whether the lift is
  UP or DOWN.
- **safe_lifting pose**: an arm pose considered safe to hold while the lift
  column moves. Identical for lifting up and lifting down.
- **prep pose**: an elevated ready-to-work arm pose, distinct from home.
- **over_pot pose**: a pre-coded pose above the induction pot, used for
  stirring.

## Three-layer state model

The three layers operate in parallel. Layer 2 is the top-level system state.
Layer 3 exists only when Layer 2 is READY. Layer 4 is a scalar attribute that
can change at any time independently of Layer 2 or Layer 3, but is only
mutated by DOCKING and UNDOCKING transitions.

### Layer 2: System-level state

| State | Kind | Meaning |
|---|---|---|
| `BOOT` | transitional | ROS2 nodes starting up. |
| `WAITING_MANUAL_INIT` | stable | System requests user to manually align the arm to init pose. |
| `CALIBRATING` | transitional | User has confirmed. Motor encoders being zeroed. Short duration. |
| `CHECK_LIFT_STATE` | transitional | Reading Arduino limit switch to decide next branch. |
| `LIFT_UNKNOWN` | stable | Lift limit switch not triggered. Waiting for user to declare position or run homing. |
| `HOMING_LIFT` | transitional | Arm moved to safe_lifting, lift descending to trigger bottom switch. |
| `STOWED` | stable | Lift at bottom, arm at home. System is calibrated but not raised. |
| `MOVING_TO_SAFE_LIFTING` | transitional | Planning arm to safe_lifting pose (used in both up and down flows). |
| `LIFTING_UP` | transitional | Lift column ascending. Arm held in safe_lifting. |
| `LIFTING_DOWN` | transitional | Lift column descending to bottom switch. Arm held in safe_lifting. |
| `MOVING_TO_HOME` | transitional | Planning arm back to home pose. |
| `READY` | stable (superstate) | System raised and ready. Layer 3 substate machine is active. |
| `EMERGENCY_STOP` | stable (latched) | Any state can enter this via ESTOP request. Requires manual reset. |

#### Layer 2 state diagram

```mermaid
stateDiagram-v2
    [*] --> BOOT
    BOOT --> WAITING_MANUAL_INIT: motors_ready = true
    WAITING_MANUAL_INIT --> CALIBRATING: user confirms init pose
    CALIBRATING --> CHECK_LIFT_STATE: encoders zeroed
    CHECK_LIFT_STATE --> STOWED: lift switch triggered
    CHECK_LIFT_STATE --> LIFT_UNKNOWN: lift switch not triggered
    LIFT_UNKNOWN --> STOWED: user declares DOWN
    LIFT_UNKNOWN --> READY: user declares UP + confirms
    LIFT_UNKNOWN --> MOVING_TO_SAFE_LIFTING: user chooses run_homing
    MOVING_TO_SAFE_LIFTING --> HOMING_LIFT: arm at safe_lifting (homing path)
    HOMING_LIFT --> MOVING_TO_HOME: bottom switch triggered
    MOVING_TO_HOME --> STOWED: from HOMING_LIFT branch
    STOWED --> MOVING_TO_SAFE_LIFTING: user requests raise
    MOVING_TO_SAFE_LIFTING --> LIFTING_UP: arm at safe_lifting (raise path)
    LIFTING_UP --> MOVING_TO_HOME: lift reached top
    MOVING_TO_HOME --> READY: from LIFTING_UP branch
    READY --> MOVING_TO_SAFE_LIFTING: user requests stow
    MOVING_TO_SAFE_LIFTING --> LIFTING_DOWN: arm at safe_lifting (stow path)
    LIFTING_DOWN --> MOVING_TO_HOME: bottom switch triggered
    MOVING_TO_HOME --> STOWED: from LIFTING_DOWN branch
    
    WAITING_MANUAL_INIT --> EMERGENCY_STOP: estop
    CALIBRATING --> EMERGENCY_STOP: estop
    STOWED --> EMERGENCY_STOP: estop
    READY --> EMERGENCY_STOP: estop
    LIFT_UNKNOWN --> EMERGENCY_STOP: estop
    MOVING_TO_SAFE_LIFTING --> EMERGENCY_STOP: estop
    LIFTING_UP --> EMERGENCY_STOP: estop
    LIFTING_DOWN --> EMERGENCY_STOP: estop
    HOMING_LIFT --> EMERGENCY_STOP: estop
    MOVING_TO_HOME --> EMERGENCY_STOP: estop
    
    EMERGENCY_STOP --> BOOT: user reset
```

Note: `MOVING_TO_SAFE_LIFTING` and `MOVING_TO_HOME` are reused across three
different transition flows (homing / raising / stowing). The state machine
implementation must remember which flow it is in via an internal `next_action`
field so the completion event routes to the correct successor.

### Layer 3: READY substates

Layer 3 is only active when Layer 2 == READY. Entering READY starts in `IDLE`.
Exiting READY (to stow) discards Layer 3.

| Substate | Kind | Meaning |
|---|---|---|
| `IDLE` | stable | Arm at home pose (post-raise default). |
| `PREP_POSE` | stable (hub) | Arm at prep pose. Joystick AUTO mode entry point. |
| `OVER_POT` | stable | Arm at pre-coded pose above the induction pot. |
| `STIRRING` | transitional (loopable) | Executing stirring trajectory. Each rotation is atomic. Between rotations, □ button (or GUI stop) exits the loop. |
| `APPROACHING_TOOL_1` | transitional | MoveIt planning to above_tool_1 waypoint. |
| `APPROACHING_TOOL_2` | transitional | MoveIt planning to above_tool_2 waypoint. |
| `APPROACHING_TOOL_3` | transitional | MoveIt planning to above_tool_3 waypoint. |
| `DOCKING` | transitional | Pre-coded descent to grasp tool. Fixed trajectory replay. |
| `UNDOCKING` | transitional | Pre-coded descent to release tool. Fixed trajectory replay. |
| `HOLDING_TOOL` | stable | Sub-attribute of PREP_POSE indicating tool is attached. Same physical pose. |

`HOLDING_TOOL` is not a separate physical pose from `PREP_POSE`. It is a
convenience label indicating that the user has completed a dock. In
implementation, `HOLDING_TOOL == (PREP_POSE and tool != 0)`.

`APPROACHING_TOOL_N` states are shared between docking and undocking flows. An
internal `next_action ∈ {DOCK, UNDOCK}` field decides what runs after arrival.

PREP_POSE is the hub: all Layer 3 branches originate from and return to it.

#### Layer 3 state diagram

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> PREP_POSE: user requests prep (△)
    PREP_POSE --> IDLE: user requests home (×)
    PREP_POSE --> OVER_POT: user requests pot (□, AUTO mode)
    OVER_POT --> PREP_POSE: user requests prep (△)
    OVER_POT --> IDLE: user requests home (×)
    OVER_POT --> STIRRING: user requests stir (L1 CW / R1 CCW)
    STIRRING --> OVER_POT: rotation completes AND stop requested
    STIRRING --> OVER_POT: rotation completes AND no stop requested (auto-loop)
    
    PREP_POSE --> APPROACHING_TOOL_1: dpad LEFT, tool == 0
    PREP_POSE --> APPROACHING_TOOL_2: dpad UP, tool == 0
    PREP_POSE --> APPROACHING_TOOL_3: dpad RIGHT, tool == 0
    APPROACHING_TOOL_1 --> DOCKING: at waypoint (dock intent)
    APPROACHING_TOOL_2 --> DOCKING: at waypoint (dock intent)
    APPROACHING_TOOL_3 --> DOCKING: at waypoint (dock intent)
    DOCKING --> APPROACHING_TOOL_1: dock complete (tool 0 to 1)
    DOCKING --> APPROACHING_TOOL_2: dock complete (tool 0 to 2)
    DOCKING --> APPROACHING_TOOL_3: dock complete (tool 0 to 3)
    APPROACHING_TOOL_1 --> PREP_POSE: exit sequence complete
    APPROACHING_TOOL_2 --> PREP_POSE: exit sequence complete
    APPROACHING_TOOL_3 --> PREP_POSE: exit sequence complete
    
    PREP_POSE --> APPROACHING_TOOL_1: dpad DOWN, tool == 1
    PREP_POSE --> APPROACHING_TOOL_2: dpad DOWN, tool == 2
    PREP_POSE --> APPROACHING_TOOL_3: dpad DOWN, tool == 3
    APPROACHING_TOOL_1 --> UNDOCKING: at waypoint (undock intent)
    APPROACHING_TOOL_2 --> UNDOCKING: at waypoint (undock intent)
    APPROACHING_TOOL_3 --> UNDOCKING: at waypoint (undock intent)
    UNDOCKING --> APPROACHING_TOOL_1: undock complete (tool 1 to 0)
    UNDOCKING --> APPROACHING_TOOL_2: undock complete (tool 2 to 0)
    UNDOCKING --> APPROACHING_TOOL_3: undock complete (tool 3 to 0)
```

Note: STIRRING is a loopable transitional state. Each full rotation of the
stirring trajectory is atomic. Between rotations, if the user has pressed □ or
clicked GUI stop, the state exits to OVER_POT. Otherwise it starts the next
rotation. This satisfies the "one rotation is unbreakable, but the loop is
exitable" rule.

### Layer 4: Tool state

Layer 4 is a scalar attribute: `current_tool ∈ {0, 1, 2, 3}`.

| Value | Name | Meaning |
|---|---|---|
| 0 | NONE | No tool attached. Empty end effector. |
| 1 | SPOON | Stirring spoon / stir stick. |
| 2 | GRIPPER | Two-finger gripper. |
| 3 | SPATULA | Spatula. Not part of the initial demo. |

Layer 4 changes only at the moment of DOCKING or UNDOCKING completion. It is
otherwise persistent.

STIRRING is permitted when `current_tool ∈ {0, 1}`:
- `tool == 0`: empty stir (demonstration mode, arm mimics stirring motion
  without contacting anything)
- `tool == 1`: real stir (spoon in pot)

STIRRING is rejected when `current_tool ∈ {2, 3}`. GUI stirring buttons are
grayed and joystick L1/R1 are ignored when the current tool disallows it.

#### Layer 4 state diagram

```mermaid
stateDiagram-v2
    NONE --> SPOON: DOCKING with tool 1 completes
    NONE --> GRIPPER: DOCKING with tool 2 completes
    NONE --> SPATULA: DOCKING with tool 3 completes
    SPOON --> NONE: UNDOCKING completes
    GRIPPER --> NONE: UNDOCKING completes
    SPATULA --> NONE: UNDOCKING completes
```

## Full transition table

Format: `(from_state, event, guard) → to_state`. `guard` may reference
`current_tool`, `mode`, and internal `next_action`.

### Layer 2 transitions

| From | Event | Guard | To |
|---|---|---|---|
| BOOT | motors_ready received | — | WAITING_MANUAL_INIT |
| WAITING_MANUAL_INIT | user_confirm_init | — | CALIBRATING |
| CALIBRATING | encoders_zeroed | — | CHECK_LIFT_STATE |
| CHECK_LIFT_STATE | lift_switch_triggered | — | STOWED |
| CHECK_LIFT_STATE | lift_switch_not_triggered | — | LIFT_UNKNOWN |
| LIFT_UNKNOWN | user_declare_down | — | STOWED |
| LIFT_UNKNOWN | user_declare_up_confirmed | — | READY (via internal MOVING_TO_HOME) |
| LIFT_UNKNOWN | user_run_homing | — | MOVING_TO_SAFE_LIFTING (next_action=HOMING) |
| MOVING_TO_SAFE_LIFTING | arrived | next_action == HOMING | HOMING_LIFT |
| MOVING_TO_SAFE_LIFTING | arrived | next_action == RAISE | LIFTING_UP |
| MOVING_TO_SAFE_LIFTING | arrived | next_action == STOW | LIFTING_DOWN |
| HOMING_LIFT | bottom_switch_triggered | — | MOVING_TO_HOME (next_action=TO_STOWED) |
| LIFTING_UP | top_reached | — | MOVING_TO_HOME (next_action=TO_READY) |
| LIFTING_DOWN | bottom_switch_triggered | — | MOVING_TO_HOME (next_action=TO_STOWED) |
| MOVING_TO_HOME | arrived | next_action == TO_STOWED | STOWED |
| MOVING_TO_HOME | arrived | next_action == TO_READY | READY |
| STOWED | user_enter_working | — | MOVING_TO_SAFE_LIFTING (next_action=RAISE) |
| READY | user_stow | — | MOVING_TO_SAFE_LIFTING (next_action=STOW) |
| any except EMERGENCY_STOP | estop_request | — | EMERGENCY_STOP |
| EMERGENCY_STOP | user_reset | — | BOOT |

### Layer 3 transitions (only valid when Layer 2 == READY)

| From | Event | Guard | To |
|---|---|---|---|
| IDLE | user_prep OR joystick △ | — | PREP_POSE (via MoveIt) |
| PREP_POSE | user_home OR joystick × | — | IDLE (via MoveIt) |
| PREP_POSE | user_over_pot OR joystick □ | mode == AUTO | OVER_POT (via MoveIt) |
| OVER_POT | user_prep OR joystick △ | — | PREP_POSE |
| OVER_POT | user_home OR joystick × | — | IDLE |
| OVER_POT | joystick L1 | mode == AUTO AND tool ∈ {0, 1} | STIRRING (direction=CW) |
| OVER_POT | joystick R1 | mode == AUTO AND tool ∈ {0, 1} | STIRRING (direction=CCW) |
| STIRRING | rotation_completes AND stop_requested | — | OVER_POT |
| STIRRING | rotation_completes AND NOT stop_requested | — | STIRRING (next rotation) |
| PREP_POSE | dpad_LEFT | tool == 0 | APPROACHING_TOOL_1 (next_action=DOCK) |
| PREP_POSE | dpad_UP | tool == 0 | APPROACHING_TOOL_2 (next_action=DOCK) |
| PREP_POSE | dpad_RIGHT | tool == 0 | APPROACHING_TOOL_3 (next_action=DOCK) |
| PREP_POSE | dpad_DOWN | tool != 0 | APPROACHING_TOOL_{tool} (next_action=UNDOCK) |
| APPROACHING_TOOL_N | at_waypoint | next_action == DOCK | DOCKING (target=tool N) |
| APPROACHING_TOOL_N | at_waypoint | next_action == UNDOCK | UNDOCKING (target=tool N) |
| DOCKING | trajectory_complete | — | APPROACHING_TOOL_N (return path), then PREP_POSE. Sets tool = N. |
| UNDOCKING | trajectory_complete | — | APPROACHING_TOOL_N (return path), then PREP_POSE. Sets tool = 0. |

## Joystick mapping

The mapping was verified against Peiyu's third-party PS4-style controller
using `jstest`. Button numbers and axis indices match the `/joy` message on
this specific hardware.

| Input | Button/Axis | Function | State restriction |
|---|---|---|---|
| × (Cross) | button 0 | Go to IDLE (home pose) | PREP_POSE / OVER_POT / (READY only) |
| ○ (Circle) | button 1 | Toggle AUTO/MANUAL mode | Any stable state |
| △ (Triangle) | button 2 | Go to PREP_POSE | IDLE / OVER_POT |
| □ (Square) | button 3 | OVER_POT (from PREP), or backup stop for STIRRING | PREP_POSE (AUTO) or STIRRING |
| L1 | button 4 | Start clockwise; stop an active counterclockwise stir | OVER_POT (AUTO) AND tool ∈ {0, 1}, or CCW STIRRING |
| R1 | button 5 | Start counterclockwise; stop an active clockwise stir | OVER_POT (AUTO) AND tool ∈ {0, 1}, or CW STIRRING |
| Share | button 8 | Reserved | — |
| **Options** | **button 9** | **EMERGENCY STOP** | **Any state** |
| PS | button 10 | Reserved (system may capture) | — |
| Back paddle L | button 11 | Reserved (may be missing on some controllers) | — |
| Back paddle R | button 12 | Reserved | — |
| D-pad ← | axis 6 == -1 | Dock tool 1 (SPOON) | PREP_POSE AND tool == 0 |
| D-pad → | axis 6 == +1 | Dock tool 3 (SPATULA) | PREP_POSE AND tool == 0 |
| D-pad ↑ | axis 7 == -1 | Dock tool 2 (GRIPPER) | PREP_POSE AND tool == 0 |
| D-pad ↓ | axis 7 == +1 | Undock current tool | PREP_POSE AND tool != 0 |
| Left stick | axes 0, 1 | Manual joint control | MANUAL mode, READY stable Layer 3 only |
| Right stick | axes 3, 4 | Manual joint control | MANUAL mode, READY stable Layer 3 only |
| L2 / R2 | axes 2, 5 | Manual J4 control | MANUAL mode, READY stable Layer 3 only |

The dpad tool mapping follows the physical left/center/right layout of the tool
rack: SPOON on the left, GRIPPER in the center, SPATULA on the right.

## Emergency stop semantics

Trigger sources:
- Joystick Options button (button 9)
- GUI Emergency Stop button
- (Iteration 3b) Joystick heartbeat timeout: state manager subscribes to `/joy`,
  if no message received for > 3 seconds, auto-trigger ESTOP
- (Future) Physical mushroom button hardware ESTOP

Entry:
- Any state except EMERGENCY_STOP itself immediately transitions to
  EMERGENCY_STOP on estop_request.
- Any in-progress motion is stopped:
  - Arm: cancel active MoveIt goal, halt trajectory controller
  - Lift: send STOP command to Arduino firmware
  - Stirring: rotation atomicity is honored — do not attempt hard stop
    mid-rotation, but no further rotations start

While in EMERGENCY_STOP:
- All GUI operation buttons disabled except "Reset from ESTOP"
- All joystick inputs ignored except a special reset combination (see below)
- ESTOP indicator red and prominent
- Motor drivers may be power-cycled or left enabled depending on hardware
  policy — Iteration 3b decides

Reset:
- User must click "Reset from ESTOP" in GUI (single-click, no confirmation
  required — accepted as an intentional deliberate act)
- Reset transitions to BOOT, requiring a full re-calibration sequence
- Rationale: after an ESTOP the physical state of the arm is unknown; forcing
  re-calibration guarantees the encoders re-align with the mechanical zero

Reset is deliberately NOT resumable to the pre-ESTOP state. This is a
safety-conservative choice.

## AUTO and MANUAL mode

Mode is an orthogonal attribute on top of the state machine, not a state.
Values: `AUTO` (default) or `MANUAL`.

Semantics:
- **AUTO mode**: joystick preset buttons (×, △, □, L1, R1, dpad) trigger state
  transitions. Joystick sticks are ignored. GUI buttons behave normally.
- **MANUAL mode**: joystick sticks control individual joint velocities. Preset
  buttons are ignored (except ○ to toggle back to AUTO, and Options for
  emergency stop). GUI buttons that trigger motions are grayed out.

Mode changes are permitted only in stable states:
- Layer 2: STOWED, LIFT_UNKNOWN, READY
- Layer 3 (when in READY): IDLE, PREP_POSE, OVER_POT, HOLDING_TOOL

Mode changes are ignored in transitional states. If a user presses ○ during
STIRRING or MOVING_TO_HOME, nothing happens.

The mode attribute persists across ordinary state transitions. Switching from
PREP_POSE to OVER_POT does not reset mode. Because manual motion invalidates
the semantic Layer 3 pose label, switching from MANUAL back to AUTO while
Layer 2 is READY always disables manual output and commands the configured
`prep` pose through MoveIt before another automatic preset can run. This also
applies when the stale Layer 3 label already says PREP_POSE.

Mode is not affected by ESTOP entry. On reset from ESTOP, mode returns to
default AUTO.

## Implementation notes and deferred behavior

### Iteration 3a (mock driver)

The `mock_state_driver` in Iteration 3a implements the full state graph
above, including all transitions, guards, and orthogonal Layer 4 / mode
attributes. Transitional states use QTimer delays to simulate motion duration:

- MOVING_TO_SAFE_LIFTING / MOVING_TO_HOME: 2 seconds
- LIFTING_UP / LIFTING_DOWN / HOMING_LIFT: 3 seconds
- CALIBRATING: 0.5 seconds (fast, just encoder zeroing)
- APPROACHING_TOOL_N: 1.5 seconds
- DOCKING / UNDOCKING: 1.5 seconds
- STIRRING (per rotation): 2 seconds

Delays are class constants and can be tuned. `ui-dev` profile is the primary
verification path for the mock driver.

### Iteration 3b-demo Scope

Iteration 3b-demo connects the 3a GUI skeleton to the real ROS2 control stack
while deliberately limiting the state graph to the paths needed for the
hardware demonstration. The implemented scope is:

- The complete Layer 2 initialization, lift, working, stow, and ESTOP flow.
- Layer 3 `IDLE`, `PREP_POSE`, `OVER_POT`, and `STIRRING`. Tool docking,
  undocking, approach states, and `HOLDING_TOOL` are rejected in this demo
  scope.
- Tool state remains `NONE` (`0`). The demo does not change tools.
- `system_state_manager` drives MoveIt goals, the lift driver, and joystick
  requests. Its `/remibot/system_state` output is JSON in `std_msgs/String`
  with transient-local QoS.
- GUI requests use the paired JSON topics `/remibot/transition_cmd` and
  `/remibot/transition_result`. Each command has a UUID `request_id`; the GUI
  matches only its pending IDs and reports a timeout after five seconds. The
  state manager caches recent IDs and debounces repeated joystick requests.
- The lift uses `/lift/goto_cmd` (`std_msgs/Int32`) for asynchronous position
  commands, `/lift/state` and `/lift/events` for feedback, and Trigger services
  for home, stop, and trust-up.
- The joystick mapping above is implemented for the demo transitions. A
  monotonic three-second `/joy` heartbeat is armed outside `BOOT` and
  `EMERGENCY_STOP`; expiry requests ESTOP.
- Stirring executes one atomic 36-waypoint Cartesian circle at a time. A stop
  or stow request is checked between circles, so an in-progress circle is not
  interrupted by an ordinary stop request. The opposite shoulder button stops
  the active direction at the next circle boundary (R1 stops CW; L1 stops
  CCW); Square remains a direction-independent backup stop.
- Continuous MANUAL joystick control is arbitrated by `system_state_manager`.
  It seeds targets from complete, fresh real `/joint_states`, applies the
  hardware-verified legacy five-axis mapping and software joint limits, then
  publishes position targets on `/arm/joint_targets`. Preset buttons are
  ignored in MANUAL except Circle (return to AUTO via PREP) and Options
  (ESTOP).

`prep` is the pose previously named `safe_height`; it is the normal working
preparation pose. `safe_lifting` is a new, separate stow pose used only while
the lift column moves. It is intentionally uncalibrated in `poses.yaml`, and
the hardware profile refuses to start the state manager until it has been
physically measured and marked `calibrated: true`. The
`allow_uncalibrated` override exists for software-only validation, not for
real motion.

The GUI uses `ros2_state_driver` (`--backend ros2_state`) for this implementation.
The complete graph earlier in this document remains the target design; states
outside the list above are deferred to 3b-full.

### Deferred to Iteration 3b-full

- Layer 3 tool approach, docking, undocking, and `HOLDING_TOOL` transitions.
- Layer 4 tool detection and real tool-state changes.
- D-pad tool-selection requests and the remainder of the joystick mapping.
- Full hardware validation and tuning after arm repair and safe-lifting pose
  calibration.

### Deferred beyond 3b

- MuJoCo bridge for `preview` profile (currently stub, falls back to
  fake_hardware)
- Motor parameter read/write UI (Iteration 4)
- Motor debug and tuning mode (Iteration 4)
- `motor_params.py` abstraction layer
- Fullscreen demo mode
- Gravity compensation toggle
- Teaching mode for imitation learning data collection
- Physical mushroom-button ESTOP hardware
- Top micro-switch for lift column (currently uses a firmware POS_MAX of
  77000 and a software target of 76500)
- Multi-step recipe execution / task sequences
