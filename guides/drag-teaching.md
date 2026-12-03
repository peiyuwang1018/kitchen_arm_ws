---
layout: handbook
lang: en
translation_key: drag-teaching
title: Drag teaching in the console
nav_title: "Drag teaching"
section: Robot reference
subgroup: features
nav_order: 7
permalink: /guides/drag-teaching/
summary: Enter teaching from STOWED, move the arm by hand with gravity and friction compensation, record, and replay the recording from PREP_POSE. How it works, what is safe, and how to test it.
---

## 0. Status (3 Dec 2026)
{: #status}

Implemented on `feat/impedance-control` (commit `ebaf2d1`), offline tests and simulation passed, **not yet run on the arm through the console**. The drag behaviour itself was tuned on 2 Dec with `scripts/impedance_test.sh` (see [gravity report](../gravity-report/)); the console uses the same settings file, `scripts/impedance_test.yaml`.

## 1. Operating it
{: #operate}

| Step | GUI (State Controls) | Joystick |
| --- | --- | --- |
| Start from STOWED, AUTO | **Enter Teaching** | **Share** |
| Wait: IMPEDANCE at home, then home → prep → J1 to 1.867 → teach pose | state `TEACH_ENTERING` | |
| Drag J1–J4 by hand (J5 held) | state `TEACHING` | |
| Record | **Start Recording** / **Stop Recording** | **L1** toggles |
| Leave: back to prep, home, POSITION_PID | **Exit Teaching** | **Share** |
| Replay the newest recording (READY, PREP_POSE, AUTO) | **Replay Latest** | **Share** |

Recordings are written to `~/remibot_teach/teach_<date>_<time>.json` when recording stops (or teaching is left while recording).

While dragging, a joint pushed past its range end meets a soft wall (10 N·m/rad); 0.06 rad further, or above the speed limit (0.8 rad/s, J4/J5 1.5), the arm is **caught**: the stiff spring pulls it back inside the range within 1 s and drag resumes 0.5 s later.

## 2. How it is built
{: #design}

```
GUI / joystick ──/remibot/transition_cmd──▶ system_state_manager ──Trigger──▶ teach_controller
                                                 ▲                                  │
                        /remibot/teach/status ───┘          /md/motion_command, /md/impedance_command, /md/set_mode
                                                                                    │
arm_joint_mapper ◀── /arm/teach_active (true: stop forwarding /arm/joint_targets)  ┘
```

* **teach_controller** (`scripts/teach_controller.py`, started by the launch file with the mapper) is idle until asked. Its services are `/remibot/teach/{enter,exit,hold,record_start,record_stop}`; its status topic carries the phase, recording flag, last file and an event counter (`entered`, `exited`, `recorded`, `fault`, `fault_hold`).
* **State manager**: `STOWED → TEACH_ENTERING → TEACHING → TEACH_EXITING → STOWED`. Teaching is reachable only from STOWED, i.e. with the arm at home.
* **Replay** (layer 3 `REPLAYING`, from `PREP_POSE`): turn J1 at prep to the recording's first J1, MoveIt to the first point, play the recording through the trajectory bridge in POSITION_PID (resampled at 20 Hz, slowed to ≤ 0.5 rad/s, J4/J5 0.8), retract to prep at the final J1, back to prep. Still stretches at the start and end are trimmed; a recording outside the joint limits is refused before anything moves.

## 3. Safety rules built in
{: #safety}

1. **The drive mode changes only at home.** A `set_mode` resets the drives' target to 0, which is home (2 Dec: J1 swung back from 1.85 rad when this was done at prep). Entering and leaving teaching both happen at home, under a torque ceiling of feedforward + 0.6 N·m, followed by a 0.5 s watch; a joint moving more than 0.03 rad disables the drives and requires re-initialisation.
2. **J1 turns only at prep.** Both the entry route and the exit route (J2–J5 to prep at the current J1 first) and the replay respect it.
3. **One owner of `/md/motion_command`.** The mapper stops forwarding while `/arm/teach_active` is true.
4. **ESTOP while teaching** holds the arm with the stiff spring (IMPEDANCE stays on); **reset** then leaves teaching through the normal exit to STOWED. Lost drive feedback or a failed switch latches ESTOP with re-initialisation required.
5. **Drive maxTorque** (24/24/24/7/4.1 N·m) is written back when teaching ends.

## 4. First test on the arm (proposed)
{: #test}

1. Pull `feat/impedance-control`, `colcon build --packages-select remibot_console remibot_bringup`, start the console as usual, go to STOWED.
2. **Enter Teaching**; watch the arm go to the teach pose. Hand on the supply.
3. Drag a little, **Exit Teaching**: the arm must retract, return home and end in STOWED. Repeat with ESTOP while dragging, then reset.
4. Enter again, record 10–20 s of slow motion, exit. Check the file in `~/remibot_teach`.
5. READY → PREP_POSE → **Replay Latest**: first run with the hand on the supply; the replay is slowed to ≤ 0.5 rad/s.
