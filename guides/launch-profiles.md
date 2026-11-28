---
layout: handbook
lang: en
translation_key: launch-profiles
title: Launch profiles
section: Robot reference
nav_order: 3
permalink: /guides/launch-profiles/
legacy: launch-profiles
summary: Choose the process set for simulation, hardware inspection or the original kitchen demo.
---

## Profile reference

| Profile | What actually starts | When to use it |
| --- | --- | --- |
| `ui-dev` | Mock console, no CANdle | Learn the UI without hardware |
| `sim` | MoveIt fake hardware, joystick path, recorder and ROS console | Inspect planning and logging |
| `preview` | Falls back to fake hardware for control | UI preview, including the optional MuJoCo viewport |
| `hardware` | Physical CANdle, motor initialization, feedback, bridge, state manager, lift (removed on `lab/console-no-lift`) and console | Commissioned five-axis course apparatus |
| `arm-inspect` | CANdle and **motor initialization**, with no motion mapper | Hardware service session. Initialization zeros and enables the motors |
| `hardware-legacy` | CANdle, mapper, trajectory bridge and joystick, without the feedback bridge, recorder or state manager | Historical command path |
| `lift-only` | ROS console, recorder and joystick. Lift driver defaults to off | Historical isolated UI; deleted on `lab/console-no-lift` |

## Before hardware bringup

An unqualified integrated launch defaults to `hardware`. The old initialization assumes the arm is already in its mechanical reference pose. For an existing live graph, the topic and action inspection commands in the [quick start](../quick-start/) are read-only. On the robot, use its actual ROS domain and source the installed CANdle workspace for custom motor message types. The current launch defaults to `~/motor_test_ws` for that separate workspace.


## Lift-free bringup check (`lab/console-no-lift`)

**Status (2026-11-28):** committed ([`a8c2c03`](https://github.com/peiyuwang1018/kitchen_arm_ws/tree/a8c2c03911006921fe8b5d53e94d7445f1a99f61)), offline tests pass (107 tests in a cloud workspace with ROS message stubs), **not verified on hardware**. The branch sits on `lab/gravity-compensation` and removes the lift driver, the `lift-only` profile, the `safe_lifting` pose and the `allow_uncalibrated` parameter. Layer 2 becomes:

`BOOT → WAITING_MANUAL_INIT → CALIBRATING → STOWED ⇄ READY`

**Enter Working** goes from `STOWED` to `READY` without motion; **Stow** returns home through `MOVING_TO_HOME`. Check the following in order before first use on the robot.

1. **Offline**: from the workspace root, after sourcing ROS and `install/setup.bash`, run `python3 -m unittest discover -s src/remibot_console/test -p "test_*.py"`. Expect all OK.
2. **Mock**: `./start_kitchen_arm.sh ui-dev`. Click Initialize → Zero → Enter Working → Enter Prep Pose → Stow. The state strip should read `MANUAL INIT → CALIB → STOWED → READY(IDLE) → PREP_POSE → MOV→HOME → STOWED`, with no LIFT state.
3. **Hardware, operator approval**: `./start_kitchen_arm.sh hardware`. tmux should no longer show a "Lift driver" pane. `ros2 topic echo /arm/feedback_status` should keep reporting `"state":"ok"`, and the console top bar shows `Feedback OK`. Repeat the sequence from step 2; after Stow the arm must reach home before `STOWED` appears.
4. **Feedback fault check (optional, operator's call)**: when the bridge reports missing axes, stale data or all-zero frames, the top bar and the System State → Feedback and Torque banner turn red and the τ meas column shows `--`. This is display only and gates no command; motion safety stays with the state machine and the drives.

| Observation | Next step |
| --- | --- |
| The state manager exits at start and mentions `poses.yaml` | This branch needs only `home`, `prep` and `over_pot`. Check for a stale install directory and rebuild with `colcon build` |
| State stays in `CALIBRATING` | `/arm/motors_ready` is not true; check the motor_init pane |
| After Stow the state stays in `MOV→HOME` or enters ESTOP | MoveIt or the trajectory bridge did not finish the home goal; check the state manager log |
| Top bar shows `Feedback partial` | `/joint_states` is fresh but `/arm/feedback_status` is absent: an older feedback bridge is running, or this is simulation |

**Fallback:** `git switch lab/gravity-compensation` (or `main`) and rebuild. Recorded data is unaffected.

[Profile definitions](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_bringup/remibot_bringup/profile.py) · [Integrated launch](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_bringup/launch/kitchen_arm_system.launch.py) · [Motor initialization](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/motor_init.py)
