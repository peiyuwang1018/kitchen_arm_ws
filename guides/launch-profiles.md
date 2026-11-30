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
| `hardware` | Physical CANdle, motor initialization, feedback, bridge, state manager, lift (removed in `main` since 30 Nov 2026) and console | Commissioned five-axis course apparatus |
| `arm-inspect` | CANdle and **motor initialization**, with no motion mapper | Hardware service session. Initialization zeros and enables the motors |
| `hardware-legacy` | CANdle, mapper, trajectory bridge and joystick, without the feedback bridge, recorder or state manager | Historical command path |
| `lift-only` | ROS console, recorder and joystick. Lift driver defaults to off | Historical isolated UI; deleted in `main` since 30 Nov 2026 |

## Before hardware bringup

An unqualified integrated launch defaults to `hardware`. The old initialization assumes the arm is already in its mechanical reference pose. For an existing live graph, the topic and action inspection commands in the [quick start](../quick-start/) are read-only. On the robot, use its actual ROS domain and source the installed CANdle workspace for custom motor message types. The current launch defaults to `~/motor_test_ws` for that separate workspace.


## Lift-free bringup check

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

**Fallback:** `git switch --detach v0.3-5dof-lift` (the course version with the lift) and rebuild. Recorded data is unaffected.

**Update (2026-11-30):** merged into `main`. On 29–30 Nov the flow `MANUAL INIT → CALIB → STOWED → READY → PREP_POSE → OVER_POT` ran on hardware without the lift; results of the Stow check and the feedback-loss check are not recorded yet.

[Profile definitions](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_bringup/remibot_bringup/profile.py) · [Integrated launch](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_bringup/launch/kitchen_arm_system.launch.py) · [Motor initialization](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/motor_init.py)


## Manual mode and ESTOP recovery

**Status (2026-11-30):** committed ([`add24c8`](https://github.com/peiyuwang1018/kitchen_arm_ws/commit/add24c8eac663e9b58ef5f172f89cfb7fecb4cfe)), offline tests pass (131 tests in a cloud workspace with ROS message stubs), **not verified on hardware**.

**Manual mode (joystick jog).** After ○ switches to MANUAL, the sticks jog the joints directly (through `/arm/joint_targets`) while the system is `READY` and resting in `IDLE`, `PREP_POSE` or `OVER_POT`:

| Input | Joint | Full-stick speed |
| --- | --- | --- |
| Left stick left-right / up-down | J1 / J2 | 0.3 rad/s |
| Right stick up-down / left-right | J3 / J5 | 0.3 / 0.6 rad/s |
| L2 / R2 triggers | J4 positive / negative | 0.3 rad/s |

Targets stay within the joint limits and at most 0.15 rad ahead of the measured joint, so a blocked joint does not jump when the stick is released. The sticks do nothing while a MoveIt motion or stirring runs. Before 30 November, MANUAL only set a flag: no node read the sticks in the hardware profile.

**What ESTOP reset does.**

| ESTOP cause | Drive calibration | After Reset |
| --- | --- | --- |
| Planning failure, joystick Options, joystick heartbeat timeout, ... | still valid (the drives kept answering) | MoveIt plans home, `MOV→HOME` → `STOWED` |
| Drive feedback lost: power cut, CAN dropout, drive reboot | lost (encoder zero is gone) | back to `MANUAL INIT`: place the arm at the home markers and press Initialize |

A drive that stays silent on `/md/joint_states` (all-zero frame or missing) for more than 0.3 s counts as lost, and the ESTOP reason lists its ID. The need to re-initialise is also recorded when ESTOP is already latched (for example a planning failure followed by a power cut). Re-initialisation in `CALIBRATING` runs: a 2 s settle check (aborts if any drive moves more than 0.01 rad) → disable → zero → POSITION_PID → target 0 → enable → check every drive reads close to 0. A failure names the step in the ESTOP reason. The console ESTOP bar shows the reason, and the Reset button says what reset will do.

First hardware check (operator approval required):

1. Start normally, switch to MANUAL in READY, nudge the left stick: J1 turns slowly and stops on release.
2. In `OVER_POT`, press Options for ESTOP, then Reset: the arm plans home and ends in `STOWED`.
3. With the arm near home, switch the supply OUTPUT off for about 3 s and back on: ESTOP with `drive feedback lost` in the reason. Reset, place the arm at the home markers, press Initialize, keep still for 2 s: `STOWED` without any joint jumping.

| Symptom | Next step |
| --- | --- |
| ESTOP after Initialize, reason contains `candle_ros2 is not importable` | The state manager pane did not source `motor_test_ws`; restart with the new `start_kitchen_arm.sh` |
| Reason contains `moved ... during the settle check` | A drive moved during the settle check; steady the arm or rest it on the stops and retry |
| Reason contains `/md/zero success=[...]` | md_node refused to zero in this state; keep the log and fall back to a full restart |
| Sticks do nothing in manual mode | Check the header shows MANUAL, Layer 3 is IDLE / PREP_POSE / OVER_POT and no motion is running |

Stop the whole system with `bash scripts/stop_kitchen_arm.sh`. It ends the tmux session and leftover background processes such as `rsp.launch.py` and `robot_state_publisher`; `start_kitchen_arm.sh` now calls it before starting. Recordings now also contain `/rosout`, `/remibot/system_state` and the transition topics, so a planning failure can be explained afterwards.
