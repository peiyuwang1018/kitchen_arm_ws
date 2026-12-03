---
layout: handbook
lang: en
translation_key: ss26-control
title: Control stack (SS 2026)
nav_title: "Control stack"
summary: The software that ran the arm at the end of the summer-semester course. Five layers, the MoveIt-to-CAN execution chain, the three-layer state machine, safety mechanisms, and what commissioning on the real hardware taught.
section: Project
subgroup: archive
nav_order: 24
permalink: /guides/ss26-control/
---

<ul class="chapter-map">
<li><strong>Source</strong>Course report, sections 6.2 and 7.1 (pp. 37–54); final presentation, section 3.2.1 and the technical challenges. <a href="../semester-one/">Read the illustrated report</a></li>
<li><strong>Repository state</strong>ROS 2 Humble on Ubuntu 22.04, <code>kitchen_arm_ws</code> (now <code>remibot</code>) at the end of SS 2026</li>
<li><strong>Owner</strong>Peiyu Wang (control software, operator console, commissioning)</li>
<li><strong>Today</strong>What changed since is listed in <a href="#then-and-now">section 8</a>; the current stack is in <a href="../control-architecture/">Control architecture</a>.</li>
</ul>

The course demonstration was a pre-planned stirring motion: the operator starts the task from a joystick or the console, the arm moves over the pot and stirs in repeated Cartesian circles. The demonstration is simple; the stack behind it was built to be extended, and most of it is still in use.

<figure class="tfig">
<img src="{{ '/assets/ss26/ctl-stirring-demo.jpg' | relative_url }}" alt="Slide 3.2.1 of the final presentation. Left: the node chain from joy_node and joy_arm_control.py through MoveIt2 and kitchen_scene.py to trajectory_bridge.py, arm_joint_mapper_filtered.py, motor_init.py and md_node. Right: RViz with a planned stirring motion above a pot and pan, a terminal, and a photo of the arm on the lab bench.">
<figcaption><b>Figure 1.</b> Final presentation, slide 3.2.1: the node chain from input to hardware, the planned stirring motion in RViz, and the arm on the bench.</figcaption>
</figure>

## 1. Five layers
{: #layers}

| Layer | Responsibility | Components |
| --- | --- | --- |
| L1 | Operator interfaces | Qt operator console with a motor tuning panel; PS4-style joystick with rising-edge detection and a 3 s heartbeat timeout |
| L2 | State and safety orchestration | system state manager (three-layer state machine); safety supervisor (emergency stop, request debouncing) |
| L3 | Motion planning | MoveIt 2 with pick_ik, collision-aware planning, Cartesian paths; pose library `poses.yaml` |
| L4 | Control and hardware abstraction | joint mapper; trajectory bridge (`FollowJointTrajectory` server); lift driver (Arduino serial) |
| L5 | Hardware | five CAN actuators through candle_ros2; lift column with stepper and limit-switch homing |
{: .notation}

The point of the split is that "deciding what to do" never touches "how to drive the hardware": L2 only produces state transitions and requests, L3 turns goals into trajectories, L4 turns trajectories into bus messages.

<figure class="tfig narrow">
<img src="{{ '/assets/ss26/ctl-architecture.jpg' | relative_url }}" alt="Diagram: MoveIt2 move_group and joy_arm_control.py send goals to trajectory_bridge.py, which publishes to arm_joint_mapper.py, which publishes /md/motion_command to candle_ros2 md_node; feedback flows back from md_node. Annotations: receives trajectory goals, sends signal to the motors, status feedback from the motors.">
<figcaption><b>Figure 2.</b> Motion planning to hardware mapping, as presented in the final presentation.</figcaption>
</figure>

## 2. From CAD to a planning model
{: #model}

The planning model was derived from CAD, not written by hand. Each link was first reduced to a simple body that keeps the joint axes and outer envelope and drops fasteners, internal features and belt drives, so that every collision query stays cheap. Fusion's URDF exporter had compatibility problems, so the SolidWorks exporter (SW2URDF) generated the URDF and meshes. Axes, limits and frames were checked against the DH table before the model went into the MoveIt Setup Assistant.

<figure class="tfig">
<img src="{{ '/assets/ss26/ctl-urdf-pipeline.jpg' | relative_url }}" alt="Three screenshots: the simplified arm in CAD with joint frames, the exported URDF in a web viewer with joint sliders, and the MoveIt setup in RViz with the arm next to a pot and pan.">
<figcaption><b>Figure 3.</b> (a) Simplified CAD model, (b) checking the exported URDF, (c) MoveIt 2 configuration (report Fig. 36).</figcaption>
</figure>

<figure class="tfig narrow">
<img src="{{ '/assets/ss26/ctl-rviz-plan.jpg' | relative_url }}" alt="RViz view of a planned arm motion shown as a swept series of coloured arm poses next to a pot, a pan and a back wall.">
<figcaption><b>Figure 4.</b> A collision-aware plan in RViz, with the trajectory's swept volume against the simplified collision bodies (report Fig. 37).</figcaption>
</figure>

## 3. The execution chain
{: #execution}

Commands and feedback travel on separate paths:

```text
command:   move_group → /arm_controller/follow_joint_trajectory → trajectory_bridge
           → /arm/joint_targets → arm_joint_mapper → /md/motion_command → candle_ros2 → CAN-FD → motors
feedback:  motors → candle_ros2 → /md/joint_states → arm_feedback_bridge (20 Hz) → /joint_states → MoveIt, state manager
```

**The bridge stands in for a controller.** On the hardware path no ros2_control controller manager is loaded. `trajectory_bridge.py` serves the standard `FollowJointTrajectory` action itself, so MoveIt hands its trajectory to "a controller named `arm_controller`" and does not know the other end is a custom node. Anything that speaks the same interface (MoveIt, the joystick node, the state manager) can drive the arm.

**Whole-goal pre-check.** Every waypoint of every joint is checked against the limits when the goal arrives; one violation rejects the whole goal. Executing up to the bad point would leave the arm in an unplanned pose with no guaranteed safe way back; rejecting leaves it where it was.

**Time-driven, open loop.** The bridge waits for each waypoint's `time_from_start` and republishes it unchanged, polling at 50 Hz for the time and for cancellation. It does not interpolate. This is deliberate: position, velocity and current loops are already closed inside the MD20 drives in position-PID mode, and a second position loop on the host would fight the first. The host schedules; the drive servos. The consequence is that the bridge cannot notice a tracking failure: it always reports success unless cancelled.

**All-or-nothing feedback.** The feedback bridge publishes `/joint_states` at 20 Hz, but drops the whole frame if any joint is missing or older than 0.5 s. A missing frame is better than a partly stale one, which would make MoveIt plan from a wrong start state.

**Joint mapping and zero.** One configuration file holds the mapping; command and feedback are exact inverses, locked by unit tests:

| Joint | CAN ID | Ratio | Direction |
| --- | --- | --- | --- |
| joint1 | 11 | 1.0 | +1 |
| joint2 | 12 | 1.0 | +1 |
| joint3 | 13 | 1.0 | +1 |
| joint4 | 14 | 1.5 | −1 |
| joint5 | 15 | 1.0 | +1 |
{: .notation}

J4's belt has the larger pulley on the motor side, so the drive is a 1.5× speed-up and the usable peak torque becomes about 7/1.5 ≈ 4.7 N·m. There is no software zero offset: the operator places the arm in the URDF zero pose, the initialisation node watches it for 5 s (sampling every 0.5 s), refuses to zero if any joint moves more than 0.01 rad, then calls the drives' zeroing service and announces readiness on a latched topic. This is the software half of the [gravity-defined homing pose](../ss26-arm-design/#homing).

## 4. The three-layer state machine
{: #state-machine}

| Layer | Content |
| --- | --- |
| Layer 2 | system state: calibrated or not, lift position, whether work can start; latched emergency stop |
| Layer 3 | task substate, exists only in READY: IDLE → PREP POSE → OVER POT → STIRRING |
| Layer 4 | current tool (0–3), changes only when docking or undocking completes |
| Attribute | AUTO / MANUAL: whether joystick input triggers presets or drives joints directly |
{: .notation}

The model separates *stable* states, which accept input, from *transitional* states, which represent a physical motion in progress, are atomic and ignore everything except the emergency stop. A key pressed during a motion is therefore ignored by the model itself rather than by defensive code in every callback.

Implementation choices worth keeping:

- **The core has no ROS in it.** It is a table-driven class that takes requests and returns transitions plus side effects as immutable objects; the ROS node only executes those effects. 25 unit tests covered it without a ROS graph or hardware. The report calls this the most important structural decision of the software.
- **Fail-closed calibration latch.** The lift may not move, and READY cannot be reached, until the "safe lifting" pose has been measured and flagged as calibrated.
- **Deferred retry.** An effect whose dependency is not ready (for example MoveIt not yet up) is queued and retried at 4 Hz for 30 s, then escalates to an emergency stop.
- **Stirring is atomic per rotation.** One 36-point circle is the smallest unit; stop or stow requests are taken at the boundary between rotations.
- **Tool changing was defined but not implemented.** Its states exist in the design document and are explicitly rejected in code.

<figure class="tfig">
<img src="{{ '/assets/ss26/ctl-state-graph.jpg' | relative_url }}" alt="Dark-themed state graph with Layer 2 system states in the upper row and Layer 3 READY substates in the lower row, connected by arrows.">
<figcaption><b>Figure 5.</b> The three-layer state model; Layer 3 is active only while Layer 2 is READY (report Fig. 38).</figcaption>
</figure>

## 5. Safety mechanisms
{: #safety}

**Emergency stop.** Seven triggers: the joystick Options button, joystick heartbeat expiry, motors-ready going false, a planning failure during a Layer 3 motion, a lift timeout, a dependency timeout and a calibration failure. The stop is latched: it clears the effect queue, cancels stirring timers and the active motion goal, and stops the lift. Reset goes back to boot and requires recalibration, because without joint-side encoders the arm's position after a stop is unknown until it passes through the mechanical zero again.

**Joystick heartbeat.** 3.0 s on a monotonic clock, checked at 10 Hz, armed only after a controller has connected so the system cannot stop itself at boot.

**Debouncing and idempotency.** Identical requests within 250 ms are dropped; every console command carries a UUID whose result is cached (128 entries), so a retransmitted command returns the cached result instead of running twice.

**Four layers of joint limits:**

| Layer | Mechanism |
| --- | --- |
| 1 | MoveIt, from the URDF limits |
| 2 | whole-goal pre-check in the trajectory bridge |
| 3 | point-wise clipping in the joint mapper (clipping, not dropping, to avoid jumps) |
| 4 | position-limit registers in the drive firmware, set to 95 % of the software band so the software trips first |
{: .notation}

The firmware layer hides a defect: a lower limit of exactly 0 is stored as "limits disabled", and a non-negative lower limit on J2 produced a calibration error that could not be cleared. The script therefore writes −0.01 instead, defaults to a dry run and reads the registers back.

<figure class="tfig narrow">
<img src="{{ '/assets/ss26/ctl-joystick.jpg' | relative_url }}" alt="PS4 controller operating guide with labels for the shoulder buttons, square, triangle, circle, cross and both sticks, each with AUTO and MANUAL functions.">
<figcaption><b>Figure 6.</b> Joystick mapping: presets in AUTO, continuous control in MANUAL, Options is the emergency stop in both (report Fig. 39).</figcaption>
</figure>

## 6. Commissioning on real hardware
{: #commissioning}

The actuators arrived about a month before the end of the course, and connector failures took the arm out of service for at least a week of that. Bring-up was staged so that each step added one new risk:

1. planning only, in simulation;
2. joystick only, no coordinated motion;
3. one joint at a time: range, direction, PID gains;
4. the state machine in software, against mock backends;
5. arm and lift connected in control but physically apart;
6. full physical integration;
7. closing the loop back from task states to prep, zero and the stowed pose.

<figure class="tfig">
<img src="{{ '/assets/ss26/ctl-bringup.jpg' | relative_url }}" alt="Three photos: a single actuator on the desk next to a gamepad and a laptop, the arm and lift on the bench connected to a laptop, and the assembled arm above a pot on the bench.">
<figcaption><b>Figure 7.</b> Stages 3, 5 and 6 of the bring-up (report Fig. 41).</figcaption>
</figure>

**Direction before motion.** At the zero pose several joints rest on end stops, so a wrong sign would drive a joint into its own stop. A passive script read the joint angles while the arm was moved by hand and the signs were taken from that.

**Firmware limit margin.** Returning to zero from a raised pose, the compliant printed structure carried the measured position slightly past the nominal limit and the firmware tripped. A margin of about −0.1 rad fixed it; the report counts it among the most important single parameters of the bring-up.

**Tuning.** The MD20's default gains are for the vendor's demo setup; every joint's velocity and position PID was re-tuned. Several joints showed stiction (no motion below a threshold, overshoot just above it), handled with the drive's stiction feedforward register and a higher velocity-loop integral gain. The result was still a pure cascaded PID with no gravity model: on loaded joints the steady error converged slowly and depended on the angle.

**J4 noise, diagnosed.** J4 hummed and lunged at some positions. Hypothesis 1, uneven resistance in the belt drive: rejected, the shaft turned smoothly with the pulley removed. Hypothesis 2, too little torque: rejected, because the noise appeared where the wrist hangs, not where its gravity moment is largest. Swapping in the spare actuator with the same parameters removed the loud noise, so the original unit was at fault.

**Lessons from the execution chain.** Tolerances grew as reality arrived: limit checks needed 1e-6 rad for floating-point roundoff, then 1e-3 rad for zeroing residuals, then 1e-2 rad for real position noise. Stirring needed four corrections: seed the circle from a fresh joint state after arriving over the pot, preposition at the circle start, allow real timing and cancellation, and re-acquire the start between rotations.

**Connector failures.** On two occasions three joints lost contact: on J2 and J1 the daisy-chain connector broke off the drive PCB and the wires were soldered to the pads; on J3 the cable terminal failed under bending and a new wire was spliced in. Causes: a small, unreinforced connector, stiff cable heads, and cable lengths that left loops which loaded the connectors. Lesson: retain cables with compliant clips along the route, and keep the angle at each connector as constant as possible over the working range.

<figure class="tfig">
<img src="{{ '/assets/ss26/ctl-connectors.jpg' | relative_url }}" alt="Close-up of a drive PCB with a red circle around a broken connector pin, and a hand holding an actuator with a spliced cable.">
<figcaption><b>Figure 8.</b> (a) J2: fractured pin, connector detached from the board; (b) J3: spliced replacement wire (report Fig. 42).</figcaption>
</figure>

## 7. Known limitations at the end of the course
{: #limitations}

1. No detection of tracking failure: the bridge always reports success.
2. No velocity or acceleration limits: `joint_limits.yaml` and the URDF leave them at zero, so the request's scaling factor constrains nothing (see [Motion planning, section 6](../motion-planning/#timing)).
3. No arbitration between action clients; only launch profiles keep the joystick node and the state manager apart.
4. No hardware emergency stop: the stop is a software latch plus goal cancellation.
5. Joint-limit constants duplicated in four to five places, with small inconsistencies.
6. A legacy mapper that subscribes to measured states would feed them back as commands if launched.

## 8. Then and now
{: #then-and-now}

| End of SS 2026 | WS 2026/27 |
| --- | --- |
| Gravity carried by the drives' integral term; "replace with Pinocchio feedforward" listed as next step | URDF-based gravity feedforward plus friction compensation in IMPEDANCE mode, validated on the arm; Pinocchio confirmed equivalent but not needed ([Gravity and friction compensation](../gravity-friction/)) |
| "Evaluate impedance control" listed as next step | joint-space impedance with soft walls and speed catch; [drag teaching](../drag-teaching/) integrated into the console |
| Intermittent CANdle registration failures, root cause unknown | registration now retries only the missing drives, up to 10 times (commit c457d1a) |
| Lift column and its state-machine layer | full removal from the stack decided (Nov 2026) |
| No velocity or acceleration limits | still open; confirmed in the MoveIt source during the tutorials |
| Operator console not connected to the real stack | the console now drives the real state manager |
| Mode switching not yet used | rules for switching to IMPEDANCE safely, learned the hard way ([Actuator control modes, 3.1](../mab-control-modes/#switching)) |
{: .notation}
