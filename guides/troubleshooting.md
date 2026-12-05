---
layout: handbook
lang: en
translation_key: troubleshooting
title: Troubleshooting
nav_title: "Troubleshooting"
section: Start here
nav_order: 3
permalink: /guides/troubleshooting/
summary: Problems that have actually happened on Remibot, by where they show up, each with the cause and what fixed it.
---

<ul class="chapter-map">
<li class="cm-learn"><strong>This page</strong>Symptom first: find what you see, then the cause and the fix. Every entry happened on this arm</li>
<li class="cm-next"><strong>Not listed?</strong>Keep the log, write down what you saw, and add an entry here once it is solved</li>
</ul>

Search the page (`Ctrl+F`) for the words of your error message. Each entry says where it applies: <span class="env hw">hardware</span>, <span class="env mock">mock</span> or <span class="env mac">no robot</span>.

## Starting the system
{: #start}

### `./start_kitchen_arm.sh: Permission denied`
<span class="env mac">any</span> **Cause.** The script lost its executable bit, for example after being copied by a tool that does not keep file modes (git then shows `mode change 100755 => 100644`). **Fix.** `chmod +x start_kitchen_arm.sh scripts/stop_kitchen_arm.sh`, and commit the change so the next checkout has it.

### Not all five drives are found
<span class="env hw">hardware</span> **Cause.** The system only starts when drives 11–15 all answer on the CAN bus, and the CANdle sometimes registers only some of them. Once all five are found, they stay. **Fix.** Stop the system, check the supply and the CAN connectors, start again. If one ID is missing every time, see [a drive does not answer](#drive-silent).

### The console does not open
<span class="env mock">mock</span> <span class="env hw">hardware</span> **Cause.** The console starts about 18 s after the other panes and waits for the state manager. **Fix.** Wait; then look at the *System state manager* and *GUI* panes in tmux (`Ctrl+B` and the arrow keys) for the first error.

### A second computer's nodes appear, or the arm reacts to a laptop
<span class="env mock">mock</span> **Cause.** Both are on the same network and the same ROS domain. **Fix.** Give the mock laptop its own `ROS_DOMAIN_ID` ([quick start](../quick-start/#start)).

## Initialize and ESTOP reasons
{: #estop}

The console's ESTOP bar shows the reason. Search for its words here.

### `candle_ros2 is not importable`
<span class="env hw">hardware</span> **Cause.** The state manager's pane did not source `motor_test_ws`. **Fix.** Restart with the current `start_kitchen_arm.sh`, which sources it for the hardware profiles.

### `moved ... during the settle check`
<span class="env hw">hardware</span> **Cause.** Re-initialisation first checks for 2 s that no drive moves more than 0.01 rad. **Fix.** Steady the arm, or rest it on its stops, and press Initialize again.

### `/md/zero success=[...]`
<span class="env hw">hardware</span> **Cause.** md_node refused to zero in this state. **Fix.** Keep the log, then stop the whole system and start again.

### `drive feedback lost` or `drives [12] are not answering`
{: #drive-silent}
<span class="env hw">hardware</span> **Cause.** A drive was silent on `/md/joint_states` for more than 0.3 s: power cut, CAN dropout, drive reboot, or a drive that has failed. **Fix.**

1. Stop the system, then read the drive **before** switching anything off: `candletool md -i 12 info` (errors are cleared by a power cycle; [reading a drive](../hardware-resources/#candletool)).
2. Check its power connector and CAN cable.
3. Power-cycle, start, rest the arm at the home markers, Initialize.
4. If the drive no longer appears in a bus scan at all, it is a hardware fault: stop testing that joint and contact the vendor. This happened to drive 12 (J2) on 4 Dec 2026.

### `joint2 moved 0.030 rad after set_mode POSITION_PID`
<span class="env hw">hardware</span> **Cause.** After a mode switch the drives' target is 0; if the arm is not at home, the PID pulls it there. **Fix.** Fixed on 4 Dec: the watch now accepts motion between the rest point and the target. If it appears again, note the joint and pose.

## Moving the arm
{: #moving}

### A button is grey
<span class="env mock">mock</span> <span class="env hw">hardware</span> **Cause.** Not a fault: the state machine would refuse the request in the current state. **Fix.** The *Next:* row lists what is possible now; the table in [the operator console](../operator-console/#system-state) says where each button is enabled.

### The joystick sticks do nothing
<span class="env hw">hardware</span> **Cause.** Jogging works only in MANUAL, in READY at IDLE, PREP_POSE or OVER_POT, with no motion running. **Fix.** Check the header shows MANUAL and the state strip one of those three states.

### MoveIt motions are faster than the scaling factor suggests
<span class="env mock">mock</span> <span class="env hw">hardware</span> **Cause.** The joint velocity and acceleration limits are not set, so MoveIt times every trajectory at 1 rad/s and 1 rad/s² and ignores the scaling factor. **Fix.** Set real limits in `joint_limits.yaml` ([motion planning](../motion-planning/)).

### J5 stops near 5.97 rad and ignores later commands
<span class="env hw">hardware</span> **Cause.** Most likely a drive position limit (29–30 Nov 2026). **Fix.** Prep now uses J5 = 0. Read the J5 limits (`candletool md -i 15 info`) before using J5 beyond ±π.

### The CANdle drops drives after a long session
<span class="env hw">hardware</span> **Cause.** Not established. Random IDs dropped during long runs, unrelated to the drives and their wiring; once a ROS 2 process crashed. **Fix.** Rebooting the lab PC cleared it. Note the duration and time if it happens again.

## Tools
{: #tools}

### `candletool`: `Resource busy … Segmentation fault`
<span class="env hw">hardware</span> **Cause.** `candle_ros2` holds the CANdle adapter while the system runs. **Fix.** Stop the system (`pgrep -af candle` should print nothing), then run `candletool` ([details](../hardware-resources/#candletool)).

### Recordings made in mock are not in the library on the arm
<span class="env mock">mock</span> **Cause.** By design: mock saves to `~/remibot_teach_mock/`, the arm to `~/remibot_teach/`, so a recording never played on the arm cannot be replayed there by mistake. **Fix.** Copy a file across on purpose if you want to replay it on the arm.

### *Feedback N/A* in the console
<span class="env mock">mock</span> **Cause.** Expected in mock: the feedback bridge reads the drives, and there are none. In the hardware profile it means the bridge is not running.
