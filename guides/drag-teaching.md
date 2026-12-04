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

Implemented on `feat/impedance-control` (commit `ebaf2d1`), offline tests and simulation passed, **not yet run on the arm through the console**; the first run started on 3 Dec (record in [section 4](#test)). The drag behaviour itself was tuned on 2 Dec with `scripts/impedance_test.sh` (see [gravity report](../gravity-report/)); the console uses the same settings file, `scripts/impedance_test.yaml`.

<figure class="tfig ss26-plate">
  <div class="ss26-panels cols-2 portrait-pair">
    <div class="ss26-clip portrait">
      <video controls="controls" muted="muted" playsinline="playsinline" preload="metadata" data-loop width="1080" height="1512" aria-label="Arm pushed at J2 and released, then guided by the end and released" poster="{{ '/assets/drag-teaching-2026-12-03-release.jpg' | relative_url }}">
        <source src="{{ '/assets/drag-teaching-2026-12-03-release.mp4' | relative_url }}" type="video/mp4">
        <a href="{{ '/assets/drag-teaching-2026-12-03-release.mp4' | relative_url }}">Arm pushed at J2 and released, then guided by the end and released</a>
      </video>
      <span>Push J2 and let go: the arm stays. Then guided by the end and let go again.</span>
    </div>
    <div class="ss26-clip portrait">
      <video controls="controls" muted="muted" playsinline="playsinline" preload="metadata" data-loop width="1080" height="1512" aria-label="Arm guided by hand at its end through several poses" poster="{{ '/assets/drag-teaching-2026-12-03-guide.jpg' | relative_url }}">
        <source src="{{ '/assets/drag-teaching-2026-12-03-guide.mp4' | relative_url }}" type="video/mp4">
        <a href="{{ '/assets/drag-teaching-2026-12-03-guide.mp4' | relative_url }}">Arm guided by hand at its end through several poses</a>
      </video>
      <span>Guided by the end through several poses; J4 follows the hand.</span>
    </div>
  </div>
  <figcaption><b>Drag teaching on the arm, 3 Dec, 16:33</b> (session of 16:26, two minutes before drive 12 reset). Both clips play at 2× speed, marked in the corner; phone video converted from HDR, no sound.</figcaption>
</figure>

## 1. Operating it
{: #operate}

| Step | GUI (State Controls) | Joystick |
| --- | --- | --- |
| Start from STOWED, AUTO | **Enter Teaching** | **Share** |
| Wait: IMPEDANCE at home, then home → prep, where teaching starts (since 4 Dec; before, J1 also turned to 1.867) | state `TEACH_ENTERING` | |
| Drag J1–J4 by hand (J5 held) | state `TEACHING` | |
| Record | **Start Recording** / **Stop Recording** | **L1** toggles |
| Leave: back to prep, home, POSITION_PID | **Exit Teaching** | **Share** |
| Replay the newest recording (READY, PREP_POSE, AUTO) | **Replay Latest** | **Share** |
| Name, inspect or replay any recording | tab **Trajectories** ([section 5](#library)) | |
| Tidy a recording into a clean version | tab **Trajectory Editor** ([section 6](#editor)) | |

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
6. **A lost drive** (written 3 Dec evening, offline tests only, not yet on the arm). A drive counts as lost when it is silent for 0.3 s, or when it still answers but its measured torque has differed from what its command demands (K × position error − D × speed + feedforward) by more than 0.4 N·m for 0.4 s. Teaching then goes to `LOST`: the other joints are held by the stiff spring at their last position, the lost joint gets neither spring nor feedforward, and commands leave the lost drive out. ESTOP is latched with re-initialisation required. The controller stops publishing once every drive is silent (supply cut) or when the state manager starts re-initialisation. On the 3 Dec data the torque check stayed quiet on healthy drives (at most 0.18 s above the limit) and would have caught J3 1.8 s after it stopped obeying.

## 4. First test on the arm (3 Dec 2026)
{: #test}

Under test: `feat/impedance-control` at `ebaf2d1`, plus the launcher fix below. The result column is filled in after the run.

**Launcher fix found before the run.** `start_kitchen_arm.sh hardware` did not start `teach_controller.py`; only the ROS launch file did. The state manager would have found no `/remibot/teach/*` services and **Enter Teaching** would have failed. The script now opens a pane *Teach controller* whenever the mapper runs (hardware profile: 11 panes, number 06).

**Preparation**

```
cd ~/kitchen_arm_ws
git pull
colcon build --packages-select remibot_console remibot_bringup
source install/setup.bash
python3 -m unittest discover -s src/remibot_console/test -p "test_*.py"
./start_kitchen_arm.sh hardware
```

Keep one hand near the supply switch for every step that moves the arm. Stop at the first failed step.

| # | Action | Expected | Cut power or ESTOP if | Result |
| --- | --- | --- | --- | --- |
| 0 | Offline tests on the lab PC | all OK (first run in the real ROS environment) | — | passed: 201/202; the one failure was test isolation, fixed |
| 1 | Start, **Initialize → Zero** to STOWED | pane 06 prints `teach controller idle`; top bar `Feedback OK` | not all five drives found: restart | passed; needs the joystick on (3 s heartbeat → ESTOP) |
| 2 | **Enter Teaching** | `TEACH_ENTERING`: IMPEDANCE switched at home (0.5 s watch), then prep → J1 to 1.867 → teach pose; then `TEACHING` | a joint jumps at the switch; J1 turns outside prep | passed |
| 3 | Drag J1–J4 gently, let go | same feel as the 2 Dec bench test; J5 held; arm stays where released | the arm sags or drifts when released | passed (run 1) |
| 4 | **Exit Teaching** | J2–J5 retract to prep at the current J1, J1 turns back at prep, then home, POSITION_PID and `STOWED` | as step 2 | run 1 passed; run 2 ESTOP, see findings |
| 5 | Enter again, **Emergency Stop** while dragging, then **Reset from ESTOP** | stiff spring holds the arm (still IMPEDANCE); after reset the normal exit to `STOWED` | the arm drops after ESTOP | pending |
| 6 | Push J2 or J3 slowly towards its limit, then past it | soft wall felt first; 0.06 rad beyond, the arm is pulled back within 1 s and released after 0.5 s | the pull-back is violent | run 1: walls too tight; see findings |
| 7 | Enter, **Start Recording**, drag slowly 10–20 s, **Stop Recording**, exit | new `~/remibot_teach/teach_<date>_<time>.json` | — | passed (teach_20261203_143319, 68.6 s) |
| 8 | **Enter Working State → Enter Prep Pose → Replay Latest** | J1 turns to the start angle at prep, MoveIt to the first point, replay at ≤ 0.5 rad/s, back to prep | the MoveIt segment is faster than expected (see below) | pending |
{: .test-record}

**Watch the MoveIt segment in step 8.** With no velocity limits in the URDF, TOTG falls back to 1 rad/s and 1 rad/s² and ignores the scaling factor ([Motion planning, section 6](../motion-planning/)). Check the *MoveIt* pane for a warning that joint velocity limits are not defined; this closes the open item on the board either way.

**Keep after the run:** the recording file, the newest file in `data/recordings`, and the state manager and teach controller panes if anything fails.

### Findings (3 Dec)
{: #findings}

**Run 1 (14:30).** Entry, drag, exit and recording worked. The drag ranges were the box around prep from the 2 Dec bench test: J2 spent 36 s of the 69 s recording against its wall at 0.85 and was caught five times, J3 five times, J4 twice. The ranges were widened from a URDF self-collision scan, with J4's lower end following J3.

**Run 2 (15:13, `teach_20261203_151313`, 211 s).** Three symptoms: J3 "stopped moving", J2 got hard to drag, and Exit Teaching ended in ESTOP (`tracking error … rad`, the 0.3 rad tracking check during the return). Root cause, confirmed from the drive's torque data:

1. At 40 s J3 reached +2.127 rad. That is exactly the position limit `set_hardware_limits.py` writes into the drive (95 % of the 0…2.182 software band). The widened J3 range (wall 2.10, catch 2.16) lay past it.
2. From then on drive 13 kept answering but executed no command: its torque followed only the speed (−11.6 N·m per rad/s, a braking motor), not the feedforward or the catch spring. J3 sank at a steady 0.03–0.04 rad/s, went through its wall at 0.20 down to 0.006, and could hardly be pulled back by hand ([report, section 3](../teach-report/#run2)).
3. With J3 below its catch point the controller re-caught it every 1.5 s, and a catch holds all joints with the stiff spring. Over those 37 s J2 moved a third as fast as before: that was "J2 hard to drag". The apparent J2–J3 coupling was the limp forearm swinging with J2.
4. J4's lower end was tight because it follows J3, and J3 had sagged to about 0.24. J4 also passed its firmware limit (+1.146) once, at +1.19.
5. On exit the limp J3 could not follow the return path: tracking error, hold, ESTOP.

**Changes (feat/impedance-control).** Every drag range plus its catch margin now stays 0.03 rad inside the firmware limits, checked when the settings load: J3 0.20–2.00, J4 −1.65–1.00. The J4-follows-J3 table comes from a finer scan (15 mm at the wall, 10 mm at the catch). A range catch that does not bring the joint back now holds and reports the joint instead of looping.

**Run 3 (15:32, `teach_20261203_153209`).** J2 fell forward and the supply was cut by hand. J2's drive (ID 12) stopped answering at 118.6 s and came back 5.7 s later with its position counter restarted, so it had reset; the software protections fired only after that. A gap showed up as well: when one drive is lost, the teach controller stops publishing, so the other joints were not held. Timeline, evidence and open causes: [report of 3 Dec](../teach-report/#run3).

## 5. Recordings and the trajectory library
{: #library}

Written 4 Dec, offline tests only, not yet on the arm. This is phase 1 of the teach-and-replay pipeline; the editor and camera recording follow.

**What a recording keeps (format 2).** Every 10 ms while recording: joint angles, joint velocities and the measured joint torques, plus every phase change of the teach controller (catch, hold, ...) with its time. The file also carries a fixed id (`teach_<date>_<time>`, also its file name), a title and a description, and a few facts about the set-up. The recorded data are never changed afterwards: only the title and description can be edited, and **Move to Trash** moves the file to `~/remibot_teach/.trash/`, from where it can be moved back. Format 1 files (angles only, 50 Hz, before 4 Dec) still load.

**The Trajectories tab.** Lists the recordings newest first with title, time, duration and sample count. The selected one shows its details, the five joint angles in degrees over time, dashed markers where the arm was caught or held, and whether it can be replayed (and how long the replay will take after slowing to the replay speed limits). When a recording stops, the tab selects the new file and asks for a title. **Replay** sends the selected id to the state manager; it is enabled at PREP_POSE in AUTO, like **Replay Latest**.

<figure class="report-figure">
<a href="{{ '/assets/trajectory-library-2026-12-04.png' | relative_url }}"><img src="{{ '/assets/trajectory-library-2026-12-04.png' | relative_url }}" width="1300" height="640" style="height:auto" alt="The Trajectories tab: a table of five recordings from 3 Dec on the left; on the right the selected recording teach_20261203_163029 with its id, time, 88.2 s length, data channels, replay estimate of 151.9 s, and a plot of joints J1 to J5 in degrees over 88 s, with the buttons Title and Description, Move to Trash and Replay."></a>
<figcaption>The Trajectories tab with the 3 Dec recordings (format 1, so no velocities, torques or markers).</figcaption>
</figure>

<figure class="tfig ss26-plate">
  <div class="ss26-clip landscape clip-single">
    <video controls="controls" muted="muted" playsinline="playsinline" preload="metadata" data-loop width="1280" height="720" aria-label="The console's RViz preview of a recording, then the arm replaying it" poster="{{ '/assets/drag-teaching-2026-12-04-replay.jpg' | relative_url }}">
      <source src="{{ '/assets/drag-teaching-2026-12-04-replay.mp4' | relative_url }}" type="video/mp4">
      <a href="{{ '/assets/drag-teaching-2026-12-04-replay.mp4' | relative_url }}">Replay test, 4 Dec</a>
    </video>
  </div>
  <figcaption><b>Replay test on the arm, 4 Dec, 17:55.</b> The Trajectories tab with the RViz preview of a recording, then the arm replaying it from PREP_POSE. 2× speed, no sound; filmed before drive 12 failed that evening.</figcaption>
</figure>

**Next phases.**

| Phase | Content |
| --- | --- |
| 2. Editor (written 4 Dec, [section 6](#editor)) | Five joint lanes on one time axis; trim the ends, cut pauses where all joints stand still, smooth and re-time within the speed and acceleration limits; every result checked against joint and drive limits and for self-collision, previewed in RViz, and saved as a new version that points back to its raw recording |
| 3. Joint operations | Freeze a joint that should not move (already in the editor); merge moves the operator made one joint after another into simultaneous motion; each followed by the same checks |
| 4. Camera | Record images and joint data on one clock; export for policy learning |

**Two limits of the idea, decided on 4 Dec.** Cutting one joint's track on its own shifts it in time against the others, so the end effector follows a path that was never demonstrated; per-joint edits are therefore limited to the operations in phase 3, always re-checked. A tidied trajectory replayed with a camera gives the same action for every image, which teaches a policy to ignore the image; training data for diffusion policy needs varied demonstrations (direct teaching with the camera, teleoperation, or variations generated from segmented demonstrations). Replaying tidied trajectories is for the skill library.

## 6. The trajectory editor
{: #editor}

Written 4 Dec, offline tests only, not yet on the arm. Phase 2 of the pipeline.

**Idea.** An edit never touches the recording. It is a list of operations applied in order to the raw recording; saving writes a new library file `<recording>_v1`, `_v2`, ... whose file records the source id and the operation list. Opening a saved version therefore reopens its raw recording with its operations, so a version can be edited further or rebuilt at any time. Versions appear in the library like recordings (the Id line says which recording they come from) and are replayed the same way.

**Operations.**

| Operation | What it does |
| --- | --- |
| Keep Only Selection | Trim: keep the selected time range, drop both ends |
| Cut Out Selection | Remove the selected range and join both sides with a smooth (quintic) move timed to the replay speed limits |
| Shorten Pauses | Every stretch where all joints stand still (below 0.03 rad/s) for at least 0.6 s is shortened to 0.2 s; both values adjustable |
| Smooth | Gaussian smoothing of all angles (σ in ms); the first and last pose stay exactly where they were |
| Set Speed | Play faster or slower as a whole (0.1–4 ×) |
| Freeze Joint | The joint stays at its first angle for the whole trajectory |

Select a range by dragging across the lanes (or type the start and end); hover to read all five angles at that time. Grey lines show the trajectory before the last edit. **Undo Last** and **Reset** work on the list.

**Result and checks.** After every edit the version is resampled at 100 Hz and slowed as a whole until no joint is faster than the replay speed limit (0.5 rad/s for J1–J3, 0.8 for J4–J5), measured the way the replay measures it, so the replay plays it at exactly this timing. Every version also gets a 30 ms smoothing: the drives report at about 70 Hz while the controller records at 100 Hz, and the resulting timing jitter looked like speed spikes that made the replay slow the motion by up to 2.5 × (the 3 Dec recordings); the smoothing moves the angles by well under 1°. Checks:

- **Errors (block saving):** a joint closer than 1.1° (0.02 rad) to its drive position limit (the same 95 % rule as `set_hardware_limits.py`; J2 and J3 may rest at 0 at home), a jump of more than 0.05 rad between samples, no motion left.
- **Warnings:** a joint accelerating faster than 143°/s² (J1–J3) or 229°/s² (J4–J5); a version that starts or ends while a joint still moves (the replay would start or stop with a jolt).
- **Check Self-Collision** runs `scripts/trajectory_collision_check.py` on the version: the URDF collision meshes and the link pairs MoveIt checks, every 0.05 s, margin 10 mm. Needs `pip install trimesh python-fcl` once; about 15 s for a minute of motion. Not covered: cables, the gripper, the table and the kitchen scene.

The table under Result lists each joint's range, peak speed and peak acceleration of the version as it will be replayed.

**Preview in RViz** plays the version once in the MoveIt RViz window without moving the arm: the console sends exactly the points the replay would send (still ends trimmed, every 0.05 s) to `/display_planned_path`, and the MotionPlanning display's *Planned Path* animates them at real time, the planned robot moving over the half-transparent current one. The moves from PREP_POSE to the first point and back are planned by MoveIt at replay time and are not part of the preview. A version that fails the checks can still be previewed, to see where it goes wrong. The same button in the Trajectories tab previews any recording or version; it works in every state, since nothing moves.

<figure class="report-figure">
<a href="{{ '/assets/trajectory-editor-2026-12-04.png' | relative_url }}"><img src="{{ '/assets/trajectory-editor-2026-12-04.png' | relative_url }}" width="1500" height="900" style="height:auto" alt="The Trajectory Editor tab with recording teach_20261203_163029: five lanes J1 to J5 over a 41 s time axis after shortening pauses and smoothing, a selected range from 30.5 to 33 s, a hover box with the five angles at 14 s; on the right the tools, the edit list, the result (88.2 s recording, 41.4 s edited, replays in 63.2 s, slowed 1.53 times), a table of ranges, peak speeds and accelerations, the check line, the collision button and the save fields."></a>
<figcaption>The 3 Dec run-4 recording after Shorten Pauses and Smooth: 88 s of recording become a 63 s replay; the line under the buttons is the answer to Preview in RViz (offline screenshot).</figcaption>
</figure>

**Testing recording and the editor separately.** The editor is a separate tab; recording, the library and replay do not depend on it. To start the console without it:

```bash
REMIBOT_EDITOR=0 ./start_kitchen_arm.sh hardware
```

or `ros2 run remibot_console kitchen_arm_gui --backend ros2_state --no-editor`. Without the editor the **Edit Trajectory…** button in the library is hidden. If the editor fails to load, the console starts without the tab and says so in the log.

**Not yet:** merging sequential moves into simultaneous motion (phase 3).
