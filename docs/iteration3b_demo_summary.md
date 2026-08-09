# Iteration 3b-demo Hardware Integration Summary

## Delivery checklist

- `src/remibot_bringup/config/poses.yaml` separates `prep` (the former
  `safe_height` working pose) from the new lift-only `safe_lifting` stow pose.
  The unmeasured pose is guarded by `calibrated: false`.
- `lift_driver` implements the Arduino serial protocol, reconnects without
  crashing, publishes lift state and events, and exposes home, stop, trust-up,
  and asynchronous goto interfaces.
- `system_state_manager` implements the full Layer 2 flow and the demo Layer 3
  path: `IDLE`, `PREP_POSE`, `OVER_POT`, and `STIRRING`.
- `ros2_state_driver` connects the Qt console to the state manager through
  request/result topics with UUID matching and request timeouts.
- The hardware launch profile and tmux launcher start the lift driver, state
  manager, and `ros2_state` GUI in a dependency-aware sequence.
- Existing simulation, inspection, legacy, preview, and UI-development
  profiles remain available.

The demo software is integrated, but real motion is not considered validated
until the repaired arm and the dedicated `safe_lifting` pose have been checked
on hardware.

## Manual `safe_lifting` calibration

`safe_lifting` is the compact arm pose used before and during lift-column
movement. It is not the same pose as `prep`: `prep` is the previously named
`safe_height` working pose and must not be copied into `safe_lifting` without a
physical clearance check.

1. Complete the arm repair, support the mechanism, clear the workspace, and
   keep the physical stop path immediately accessible.
2. Start the low-level inspection path first:

   ```bash
   ./start_kitchen_arm.sh arm-inspect
   ```

   Confirm all five CAN devices, motor readiness, joint ordering, and the
   absence of faults before enabling motion.
3. Using the approved low-speed, limited-axis hardware procedure, move the arm
   into a compact pose whose entire envelope clears the lift column travel,
   pot, table, cables, and nearby fixtures. Do not use the full state-manager
   demo flow to discover this pose.
4. Record and independently verify the five joint values in the same URDF
   joint-space convention used by MoveIt. Test entry into and exit from the
   pose with the lift stationary.
5. Update `poses.safe_lifting.joints` in
   `src/remibot_bringup/config/poses.yaml`, describe the measured pose, and set
   `calibrated: true`.
6. Rebuild and source the workspace so the installed launch configuration is
   refreshed:

   ```bash
   source /opt/ros/${ROS_DISTRO:-humble}/setup.bash
   colcon build --packages-select remibot_console remibot_bringup
   source install/setup.bash
   ```

7. Validate the arm move to `safe_lifting` with the lift disabled. Then test
   the lift one direction at a time at reduced risk, checking clearance and
   both state/event feedback paths before attempting the complete flow.

The `allow_uncalibrated` option is for dry-run and software validation only.
Do not use it to bypass calibration for real hardware motion.

## Demo walkthrough

### 1. Start and initialize

1. Source the motor workspace and this workspace, connect the joystick, CANdle,
   and lift controller, then launch the `hardware` profile.
2. Check that lift state, motor readiness, MoveIt, and the GUI are available.
3. Select **Initialize System**. Align and confirm the arm zero pose when
   prompted. If the lift position is unknown, use the explicit declaration
   dialog only after physically verifying whether the lift is up or down.
4. Initialization ends in `STOWED`. Any failed dependency or motion must stop
   the walkthrough and be diagnosed; do not click through an unexpected state.

### 2. Enter Working

Select **Enter Working State**. The manager moves the arm to `safe_lifting`,
raises the lift, and moves the arm to `home`, ending in `READY.IDLE`.

### 3. Prep

Select **Enter Prep Pose**. The arm moves to `prep`, the former
`safe_height` working pose, and the state becomes `READY.PREP_POSE`.

### 4. Pot

With operation mode set to `AUTO`, select **Go to Over Pot**. The arm moves to
`over_pot` and the state becomes `READY.OVER_POT`.

### 5. Stir

Select **Start Stirring** (or use the mapped joystick shoulder button). The
manager executes repeated atomic Cartesian circles. **Stop Stirring** requests
an exit after the current circle; the state then returns to
`READY.OVER_POT`.

### 6. Stow

Select **Stow** from any implemented READY substate. If stirring is active,
the current circle finishes first. The manager then moves through
`safe_lifting`, lowers the lift, returns the arm to `home`, and ends in
`STOWED`.

## ESTOP behavior

ESTOP can be requested by the GUI or joystick and is also entered on monitored
failures, including loss of motor readiness, failed arm/lift motion, lift
timeout, or more than three seconds without `/joy` heartbeat after the state
manager has left `BOOT`.

On ESTOP, the state manager requests cancellation of active arm motion and
sends lift stop. Stirring does not start another circle. ESTOP is latched; reset
returns the state machine to `BOOT`, so initialization and physical checks must
be repeated. The GUI and ROS2 state manager are supervisory layers, not the
final safety authority: the physical stop path and hardware-level protections
must remain available throughout the demo.

## Deferred to Iteration 3b-full

- Tool approach, docking, undocking, and `HOLDING_TOOL` Layer 3 states.
- Layer 4 tool detection and real tool-state updates.
- D-pad tool selection and the remaining joystick transition mappings.
- Continuous MANUAL joystick control under state-manager arbitration.
- Full repaired-hardware validation, motion-speed tuning, and final calibrated
  `safe_lifting` values.
- Broader recovery handling based on the findings from on-site integration.
- Replace the emergency trajectory playback loop with true interpolation.
- Move blocking trajectory execution onto a multi-threaded/non-blocking runtime.
- Add a state-manager preflight gate that requires fresh, complete arm feedback
  before requesting motion.
- Investigate any recurring CAN Watchdog Warning after the temporary
  `candletool clear` recovery, including CAN bus load and the physical terminal
  resistance/topology at both ends of the bus.

The demo hotfix intentionally keeps these items deferred. Its minimum
feedback loop separates `/arm/joint_targets` commands from measured
`/joint_states`, which are published at 20 Hz only while all five CANdle motor
feedback samples are present and no older than 0.5 seconds.

Motor parameter abstraction and tuning UI remain Iteration 4 work rather than
part of 3b-full.
