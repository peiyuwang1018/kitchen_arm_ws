# Iteration 1 ROS2 backend interface audit

Audit date: 2026-07-28

Scope:

- GUI backend:
  `src/remibot_console/kitchen_qt/backend/ros2.py`
- Workspace-side publishers and action server:
  `scripts/trajectory_bridge.py`, `scripts/motor_init.py`, and the installed
  ROS 2 Humble `joy_node`
- Bringup references:
  `src/remibot_bringup/launch/kitchen_arm_system.launch.py` and
  `start_kitchen_arm.sh`

This iteration documents mismatches only. No backend or control-node code was
changed.

## Iteration 2 status update

The `/arm/motors_ready` gap described below was resolved in
[Iteration 2 PR #2](https://github.com/peiyuwang1018/kitchen_arm_ws/pull/2).
The GUI now stores readiness separately from homing state and subscribes with
depth 1, reliable reliability, and transient-local durability. Synthetic
publisher-first and GUI-first tests both passed within two seconds; physical
`motor_init.py` verification remains pending until the arm repair is complete.
The remainder of this document is retained as the original Iteration 1 audit
record.

## Iteration 3a diagnostics usage

The read-only `DiagnosticsPanel` now consumes the same ROS2 backend state in
real profiles. Its five joint rows are populated from `/joint_states`, and its
Motor Ready column reflects the late-join-safe `/arm/motors_ready` value added
in Iteration 2. In `ui-dev`, all diagnostics cells deliberately remain `N/A`.
No additional topic, action, or QoS gap was introduced by the panel.

## Result

Three of the four required interfaces match. One gap was found:
`/arm/motors_ready` is not subscribed by the GUI backend.

| Interface | Expected | GUI backend | Workspace endpoint | Result |
|---|---|---|---|---|
| Joint state | `sensor_msgs/msg/JointState` on `/joint_states` | Subscription on the expected name with depth-10 default QoS | `trajectory_bridge.py` publishes the expected type/name with depth-10 default QoS | Match |
| Trajectory action | `control_msgs/action/FollowJointTrajectory` on `/arm_controller/follow_joint_trajectory` | Action client uses the expected type/name | `trajectory_bridge.py` serves the expected type/name | Match |
| Joystick | `sensor_msgs/msg/Joy` on `/joy` | Subscription on the expected name with depth-10 default QoS | Humble `joy_node` publishes the expected type/name with reliable, volatile QoS | Match |
| Motor readiness | `std_msgs/msg/Bool` on `/arm/motors_ready`, reliable + transient-local, depth 1 | No subscription at audit time | `motor_init.py` publishes with reliable + transient-local QoS, depth 1 | **Resolved in Iteration 2** |

## Evidence by interface

### `/joint_states`

Expected and actual GUI behavior:

- `src/remibot_console/kitchen_qt/backend/ros2.py:48` imports
  `sensor_msgs.msg.JointState`.
- `src/remibot_console/kitchen_qt/backend/ros2.py:72` subscribes to
  `/joint_states` using the integer QoS shorthand `10`.
- `src/remibot_console/kitchen_qt/backend/ros2.py:230-255` maps the incoming
  ROS joint names into GUI state.

Workspace endpoint:

- `scripts/trajectory_bridge.py:26` imports the same message type.
- `scripts/trajectory_bridge.py:44` creates the `/joint_states` publisher
  using the integer QoS shorthand `10`.
- `scripts/trajectory_bridge.py:111-117` publishes trajectory points on that
  publisher.

In rclpy, the integer shorthand creates a keep-last profile with the supplied
depth and otherwise uses the default reliable/volatile policies. Publisher
and subscriber therefore use compatible QoS and the topic name and type
match.

Result: no gap.

### `/arm_controller/follow_joint_trajectory`

Expected and actual GUI behavior:

- `src/remibot_console/kitchen_qt/backend/ros2.py:41-42` imports
  `FollowJointTrajectory` and `ActionClient`.
- `src/remibot_console/kitchen_qt/backend/ros2.py:81` creates a
  `FollowJointTrajectory` client for
  `/arm_controller/follow_joint_trajectory`.
- `src/remibot_console/kitchen_qt/backend/ros2.py:194-208` waits for that
  server and sends the trajectory goal.

Workspace endpoint:

- `scripts/trajectory_bridge.py:24` imports `ActionServer`.
- `scripts/trajectory_bridge.py:27` imports the same action type.
- `scripts/trajectory_bridge.py:49-57` creates the action server on
  `/arm_controller/follow_joint_trajectory`.
- `src/kitchen_arm_moveit_config/config/moveit_controllers.yaml:11` uses
  `follow_joint_trajectory` as the `arm_controller` action namespace, which
  resolves to the same full action name.

The rclpy action client and server both use their standard action endpoint
QoS defaults; no incompatible override is present.

Result: no gap.

Operational note: neither `trajectory_bridge.py` nor `motor_init.py` is
started directly by the current
`src/remibot_bringup/launch/kitchen_arm_system.launch.py` or the tmux
`start_kitchen_arm.sh`. The interfaces match when those hardware-side scripts
are running, but the integrated launch path does not itself guarantee their
presence. Changing that process topology is outside this backend-only audit
and should be handled deliberately in Iteration 2.

### `/joy`

Expected and actual GUI behavior:

- `src/remibot_console/kitchen_qt/backend/ros2.py:45` imports
  `sensor_msgs.msg.Joy`.
- `src/remibot_console/kitchen_qt/backend/ros2.py:71` subscribes to `/joy`
  with the integer QoS shorthand `10` (reliable, volatile, keep-last depth
  10).
- `src/remibot_console/kitchen_qt/backend/ros2.py:221-228` updates joystick
  connection/activity state from incoming messages.

Workspace endpoint:

- `src/remibot_bringup/launch/kitchen_arm_system.launch.py:48-54` starts the
  installed `joy/joy_node`.
- `start_kitchen_arm.sh:17-20` starts the same node in the tmux path.
- A local ROS graph probe of the installed ROS 2 Humble `joy_node` on
  2026-07-28 reported `/joy` as `sensor_msgs/msg/Joy` with `RELIABLE` and
  `VOLATILE` QoS. Those policies are compatible with the GUI subscription.

Result: no gap.

### `/arm/motors_ready`

Expected endpoint:

- `scripts/motor_init.py:21-22` imports the QoS policy classes and
  `std_msgs.msg.Bool`.
- `scripts/motor_init.py:33-37` defines `READY_QOS` as depth 1, reliable, and
  transient-local.
- `scripts/motor_init.py:52` publishes `Bool` on `/arm/motors_ready` using
  that profile.

Actual GUI backend:

- `src/remibot_console/kitchen_qt/backend/ros2.py:38-96` creates all ROS
  imports and subscriptions, but does not import `Bool`, construct a
  transient-local QoS profile, or subscribe to `/arm/motors_ready`.
- There are no other `/arm/motors_ready` references anywhere under
  `src/remibot_console/kitchen_qt/`.

Expected value:

- A `std_msgs/msg/Bool` subscription on `/arm/motors_ready`.
- QoS depth 1, reliability `RELIABLE`, durability `TRANSIENT_LOCAL`, so a GUI
  started after `motor_init.py` still receives the retained readiness sample.

Actual value:

- No subscription and therefore no QoS profile or callback.

Impact:

- The ROS2 GUI cannot observe motor readiness.
- A late-starting GUI cannot receive the retained `true` sample even though
  the publisher is configured correctly.
- `RobotState.homed` remains at its default unless another future interface
  changes it, so the homing/readiness UI can continue to show “not homed”
  while the motor initialization node has already declared the arm ready.

Suggested Iteration 2 fix:

1. Import `std_msgs.msg.Bool` and rclpy QoS policy types in
   `Ros2Backend.start()`.
2. Add a `/arm/motors_ready` subscription using depth 1, reliable,
   transient-local QoS exactly matching `motor_init.py`.
3. Add a callback that maps readiness into an explicitly named robot-state
   field. Decide whether motor readiness should set `homed` directly or be
   represented separately; readiness and a complete homing state machine are
   not necessarily the same concept.
4. Add a late-join test: publish readiness before starting the backend and
   verify the GUI receives the retained sample.
