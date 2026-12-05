---
layout: handbook
lang: en
translation_key: safety
title: Safety and lab rules
nav_title: "Safety and lab rules"
section: Start here
nav_order: 1.5
permalink: /guides/safety/
summary: What to check before the arm is powered, the motion rules the arm itself imposes, how to stop it, and what to do after a fault. Read before your first session on the hardware.
---

<ul class="chapter-map">
<li class="cm-pre"><strong>Before</strong>A session in <a href="../quick-start/">mock</a>, so you know the buttons before they move something</li>
<li class="cm-learn"><strong>This page</strong>The rules for working with the real arm <span class="env hw">hardware</span>, and the reason for each</li>
<li class="cm-next"><strong>Next</strong><a href="../operator-console/">The operator console</a>, <a href="../drag-teaching/">drag teaching</a></li>
</ul>

The five drives together can deliver up to 24 N·m at the shoulder and elbow ([hardware index](../hardware-resources/)), enough to pinch a hand. Most rules below come from something that happened on the bench; the linked report says what.

## 1. Before you power the arm
{: #before}

1. **Know how to cut the power.** The arm is supplied by a bench power supply; its **OUTPUT** switch cuts the drives at once. Have it within reach for the whole session. The physical emergency stop on the rig has not yet been verified ([actuator control modes](../mab-control-modes/)), so do not rely on it.
2. **Rest the arm at the home markers.** Initialize zeroes every encoder where the arm is; a wrong start pose shifts every later angle.
3. **Clear the reach.** Nothing on the table inside the arm's reach that is not part of the task, and no one leaning over it.
4. **Two people for anything new.** One at the console, one at the supply switch, for every first run of a new feature, profile or recording.
5. **One Remibot session per arm.** On the lab PC, `start_kitchen_arm.sh` first stops the running session, including one that is controlling the arm. Agree who is working before anyone starts a profile.

## 2. Motion rules the arm imposes
{: #motion}

The software enforces these; know them anyway, because they explain why the arm takes the routes it takes and what not to do by hand.

| Rule | Why |
| --- | --- |
| <span class="jt j1">J1</span> turns only at the prep pose | The base yaw is mechanically blocked when the arm is folded. Every route (teaching entry and exit, replay) moves J2–J5 to prep first ([drag teaching](../drag-teaching/#safety)) |
| Near home, <span class="jt j2">J2</span> stays a margin above home | The stow slot: with J1 close to home, J2 cannot lean all the way back; with J1 turned away it can |
| The drive mode changes only at home | Switching mode resets the drives' target to 0, which is home. On 2 Dec J1 swung back from 1.85 rad when this happened at prep |
| <span class="jt j5">J5</span> stays within ±π until its limits are read | On 29–30 Nov J5 stopped near 5.97 rad and ignored later commands; a drive position limit is the likely cause |
| One program commands the drives | `/md/motion_command` has one owner at a time: the mapper, or the teach controller while teaching. No second publisher, no `candletool` while the system runs |

## 3. Stopping the arm
{: #stop}

| How | When | What happens |
| --- | --- | --- |
| **Emergency Stop** in the console, or **Options** on the joystick | Something looks wrong | ESTOP latches in any state: motions are cancelled; while teaching, the stiff spring holds the arm where it is |
| Joystick out of range or switched off | Automatically | Heartbeat timeout, same ESTOP |
| A drive goes silent for 0.3 s | Automatically | ESTOP with the drive's ID in the reason; the encoder zero counts as lost |
| Supply **OUTPUT** off | The arm does not stop, or ESTOP is not enough | Drives lose power at once and the arm falls under its own weight |

> Cutting the power, or **Shut Down** from ESTOP, releases the joints: the arm drops. Support it by hand first whenever you can. On 3 Dec J2 fell forward after its drive reset during teaching ([drag teaching, first test](../drag-teaching/)).
{: .danger}

After ESTOP, the console's amber reset button says what comes next: **Reset (arm moves home)** when the drives kept their calibration, **Reset (re-init at home markers)** when they did not. In the second case, rest the arm at the home markers and press **Initialize** again ([operator console](../operator-console/#estop)).

## 4. After a fault
{: #fault}

1. **Read the drive before you power-cycle it.** A power cycle clears the drive's error registers. Stop the Remibot system, then `candletool md -i <ID> info` ([reading a drive](../hardware-resources/#candletool)).
2. **Keep the data.** The data recorder writes every `/md/*` topic; note the time of the fault and the segment.
3. **Write it down.** Add an entry to the work log on the [project board](../project-board/): what happened, what you saw, what you changed.
4. **Do not repeat a failed step unchanged.** If the cause is not understood, the next attempt is a test, and it needs the two-person rule above.

## 5. Things that look harmless but are not
{: #traps}

> **Replay to ROS** in the console's Data Recorder tab plays a recorded bag back onto the ROS graph, including `/md/motion_command` and `/remibot/transition_cmd`. With the arm's stack running, that commands the arm. Use it only with the system stopped.
{: .danger}

> A laptop running the `mock` profile on the lab network joins the arm's ROS graph unless it uses a different `ROS_DOMAIN_ID` ([quick start](../quick-start/#start)).
{: .caution}

> `candletool` while the system runs fails with "Resource busy … Segmentation fault", because `candle_ros2` holds the adapter. It is harmless, but stop the system before reading a drive.
{: .caution}

## 6. Leaving the lab
{: #leaving}

**Shut Down** from STOWED, check that every pane closed, supply **OUTPUT** off, arm resting at home. If you leave the arm in another pose, write why on the bench.
