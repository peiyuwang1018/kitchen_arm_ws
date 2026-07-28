# Iteration 2 data recording, replay, and backend fixes

Summary date: 2026-07-28

Branch: `iter2/data-recording`

Pull request:
[Iteration 2 PR #2](https://github.com/peiyuwang1018/kitchen_arm_ws/pull/2)

## Result

Iteration 2 delivers an event-driven ROS2 recording and offline analysis
pipeline, a GUI History workflow for browsing and replaying completed runs,
and the two backend/bringup fixes selected for this iteration.

## What shipped

### Safer mapper selection during hardware repair

- `start_kitchen_arm.sh` and
  `src/remibot_bringup/launch/kitchen_arm_system.launch.py` consistently start
  `scripts/arm_joint_mapper_filtered.py`.
- The filtered mapper currently enables all five axes, so its behavior matches
  the unfiltered mapper today. Its whitelist can be narrowed for staged
  single-axis or dual-axis validation after the repair without changing the
  launch topology.
- The existing `start_joint4_mapper` launch argument remains for compatibility.
  The mapper selection and retained argument name are intentionally separate.

### Motor-readiness backend gap

- `RobotState.motors_ready` is separate from `RobotState.homed`.
- The ROS2 backend subscribes to `std_msgs/msg/Bool` on
  `/arm/motors_ready` with depth 1, reliable reliability, and transient-local
  durability.
- The existing top bar now reports “Motors Ready” or “Motors Not Ready”
  without changing the surrounding layout.
- The repeatable late-join procedures and results are recorded in
  `docs/iteration2_readiness_test.md`.

### Event-driven dual-format recorder

- The `remibot_console data_recorder` executable records fixed control topics
  plus runtime-discovered `/md/*` topics.
- A segment begins on trajectory acceptance, joystick activity after more
  than two seconds of idle, or the manual start service. It ends on a terminal
  trajectory status, more than two seconds of joystick idle, or the manual end
  service.
- Idle time is not written. Each segment contains:
  `segment.mcap`, `segment.parquet`, and `metadata.yaml`.
- MCAP remains the primary ROS2 truth source. Parquet contains one flattened
  row per `/joint_states` sample for pandas analysis.
- The recorder is enabled by default in integrated launch through
  `start_recorder:=true`, and occupies the eighth tmux pane in
  `start_kitchen_arm.sh`.

### Offline analysis and GUI History

- `scripts/analyze_run.py <segment_dir>` prints metadata and per-joint
  tracking-error statistics when a reference exists; joystick-only runs
  report motion range, mean velocity, and mean effort.
- The analyzer writes `q_ref_vs_actual.png` and `effort.png` with five joint
  subplots.
- The GUI History tab lists completed segments newest-first, displays raw
  metadata, runs the analyzer in a subprocess, and opens its plots.
- Replay is delegated to `ros2 bag play <segment.mcap>` in a subprocess with
  streamed output and an explicit stop control. No application-owned replay
  implementation or inline MuJoCo playback was added.

## Dependencies

The ROS2 MCAP storage plugin is provided by
`ros-humble-rosbag2-storage-mcap`. Python minimums are documented in
`src/remibot_console/requirements.txt`:

- `matplotlib>=3.8`
- `mcap>=1.4.0`
- `pandas>=2.3.3`
- `pyarrow>=25.0.0`

The dependency installation added
`ros-humble-rosbag2-storage-mcap` and `ros-humble-mcap-vendor` to the ROS
package baseline. No previously installed ROS package was upgraded or removed.

## Verification

### Motor readiness

Synthetic ROS2 graph tests used the same QoS as `motor_init.py`:

- publisher first, backend second: PASS within two seconds
- backend first, publisher second: PASS within two seconds

No motor hardware was used. The matching physical tests remain pending while
the arm is under repair.

### Recording and analysis

The approved synthetic trajectory artifact is:

```text
data/recordings/2026-07-28T15-11-12_traj_5a6dc078-73e0-4e93-9643-3b8dcfbee235/
```

Verification results:

- trajectory acceptance and terminal status produced one 1.410-second segment
- `segment.mcap` exists and contains 32 messages
- `segment.parquet` is readable and contains 30 joint-state rows
- `metadata.yaml` contains the expected boundary, readiness, topic, and git
  fields
- `analyze_run.py` generated both requested plots with plausible tracking
  statistics
- `ros2 bag play segment.mcap` replayed successfully and exited with code 0
- dynamic discovery recorded a post-start synthetic `/md/test_telemetry`
  topic in a separate recorder test
- the History panel found the segments, launched the analyzer, replayed the
  approved MCAP, streamed output, and stopped a running replay cleanly

Final package build and executable-discovery output are preserved in the PR
description.

## Deferred

The following remain explicitly outside Iteration 2:

- `motor_params.py` abstraction layer
- mode-manager and state-machine visualization
- real-time Diagnostics panel
- inline 3D replay in the MuJoCo viewport
- recording annotation and tagging, including filter/search workflows
- automatic retention, disk quota, cloud upload, or sync
- physical `motor_init.py` late-join validation and a hardware trajectory
  recording after repair

