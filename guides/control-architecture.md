---
layout: handbook
lang: en
translation_key: control-architecture
title: Control architecture
section: Robot reference
subgroup: system
nav_order: 4
permalink: /guides/control-architecture/
legacy: control-architecture
summary: Trace a joint target from MoveIt to CAN and follow the measured angle back.
---

## Command and feedback paths

<figure class="tfig ss26-single ss26-flow">
  <a href="{{ '/assets/ss26/position-path-en.svg' | relative_url }}"><img src="{{ '/assets/ss26/position-path-en.svg' | relative_url }}" width="520" height="435" alt="Joint targets pass through the trajectory bridge and mapper to the drives. Encoder feedback returns through a separate bridge to MoveIt and the state manager." decoding="async"></a>
  <figcaption>Position-mode path. The trajectory bridge also reads raw drive feedback for action status. The feedback bridge supplies measured angles to MoveIt.</figcaption>
</figure>

| Question | Interface and implementation |
| --- | --- |
| Who chooses the task? | The Qt console and joystick send operator intent. The course state manager coordinates startup, lift, poses and stirring (the lift has been removed from `main` since 30 Nov 2026; see [launch profiles](../launch-profiles/)). [State machine](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_console/remibot_console/system_state_manager.py) |
| Who plans a collision-aware path? | MoveIt uses the URDF, SRDF, planning scene and `pick_ik`. The hardware path exposes `/arm_controller/follow_joint_trajectory` through a custom bridge. A client that calls this action directly supplies its own trajectory. [MoveIt configuration](https://github.com/peiyuwang1018/remibot/tree/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/kitchen_arm_moveit_config/config) |
| What leaves the bridge? | Each waypoint is published on `/arm/joint_targets` as its time arrives. The 50 Hz polling loop checks timing and cancellation. Waypoint density sets the command rate. [Trajectory bridge](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/trajectory_bridge.py) |
| What reaches CAN? | The hardware launch selects `arm_joint_mapper_filtered.py`. It checks readiness and forwards the five configured joints to `/md/motion_command`. Target position is joint angle × direction ÷ external ratio. [Mapper](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/arm_joint_mapper_filtered.py) · [Motor mapping](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/motor_config.yaml) |
| What comes back? | CANdle reports names such as `Joint 14`. The feedback bridge maps motor position × direction × external ratio to `joint4`. It publishes a complete five-joint `/joint_states` frame at 20 Hz while all cached arrivals are within 0.5 s. [Feedback bridge](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/arm_feedback_bridge.py) |

## What a successful action means

 At the reviewed revision, the action bridge looks up the planned joint name in raw motor feedback. Missing keys fall back to the desired position. It calls `succeed()` after dispatching the last waypoint. For a tracking experiment, compare timestamped targets with measured `/joint_states`. For a grasp, score the physical task separately.

## What the software stop does

 The course state manager latches a software stop, but explicitly allows a stirring circle already in progress to finish. The hardware mapper latches its first ready signal. Before commissioning an experiment mode, verify loss-of-readiness, cancellation and a physical stop at the drive with the team. A loaded arm needs mechanical support during power removal.
