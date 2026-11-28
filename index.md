---
layout: handbook
title: Remibot Lab Handbook
---

# Remibot Lab Handbook

Remibot began as a five-axis kitchen arm for a CAD engineering course. This handbook follows one command from the operator to the motor and back, then shows how to capture a run. The lab bench currently has five axes and an Ubuntu 22.04 PC. The six-axis wrist is the next mechanical revision. Gripper selection and tactile sensing are open design decisions.

[Quick start](#quick-start) · [Mac to lab PC](#mac-to-lab-pc) · [Launch profiles](#launch-profiles) · [Control architecture](#control-architecture) · [Record a run](#record-a-run) · [Experiment roadmap](#experiment-roadmap)

## Quick start

Use Bash on an Ubuntu 22.04 / ROS 2 Humble machine with colcon and the console dependencies installed. The mock console is the shortest route to learning the interface. A camera, joystick and motor workspace are optional for this exercise.

```bash
# Once, if you do not already have a checkout
git clone https://github.com/peiyuwang1018/kitchen_arm_ws.git ~/kitchen_arm_ws

# In your checkout
cd ~/kitchen_arm_ws
git status -sb
git rev-parse --short HEAD
source /opt/ros/humble/setup.bash
/usr/bin/python3 -m pip install --user -r src/remibot_console/requirements.txt
colcon build --packages-select remibot_console remibot_bringup
source install/setup.bash
ros2 run remibot_console kitchen_arm_gui --backend mock
```

The console should open with a simulated system state. A separate MoveIt exercise requires the arm description, MoveIt configuration, `pick_ik`, fake controllers and a built workspace. For a simulation on a lab network, use an unused ROS domain in **every** terminal so its fake states and action server stay isolated from the robot.

```bash
# Example unused domain for an isolated exercise
export ROS_DOMAIN_ID=71
cd ~/kitchen_arm_ws
source /opt/ros/humble/setup.bash
colcon build --packages-up-to remibot_bringup
source install/setup.bash
ros2 launch remibot_bringup kitchen_arm_system.launch.py profile:=sim kitchen_ws:="$PWD"
```

In another terminal on the same domain, source the ROS environment and workspace again. Inspect who owns the state and which controller accepts a goal.

```bash
ros2 topic info /joint_states --verbose
ros2 topic echo /joint_states --once
ros2 action list -t
ros2 action info /arm_controller/follow_joint_trajectory
```

In RViz, set a reachable joint goal and select **Plan**. The preview is the planned path. In this isolated simulation, select **Execute** and observe the simulated joint feedback. The two operations correspond to separate layers of the stack.

## Mac to lab PC

Use the Mac to edit, commit and push. Use the Ubuntu 22.04 PC to build ROS 2 Humble and validate the same commit. Do not move an energized robot between software revisions. Set aside local calibration and inspect any uncommitted work on the lab PC before switching branches.

**Mac, for a new change.** Set `branch` to a new descriptive branch name. Stage the specific file you edited.

```bash
cd ~/kitchen_arm_ws  # or the actual Mac checkout
git status -sb
git fetch origin
branch=lab/my-change
git switch -c "$branch" origin/main
# Edit and review the file.
git diff
printf "Edited file path: "
IFS= read -r changed_file
git add -- "$changed_file"
git commit -m "Describe the change"
git push -u origin "$branch"
git rev-parse --short HEAD
```

The first recording change lives on `lab/tracking-recordings`, commit `9231eb9`. On the **Ubuntu PC**, start from a clean checkout. The first switch automatically tracks the fetched branch. On subsequent visits, the same command selects the existing local branch.

```bash
cd ~/kitchen_arm_ws
git status -sb
git fetch origin
git switch lab/tracking-recordings
git pull --ff-only
git rev-parse --short HEAD
source /opt/ros/humble/setup.bash
colcon build --packages-select remibot_console remibot_bringup
source install/setup.bash
```

Compare the short SHA with the Mac. Record it with the test outcome. If `git status -sb` lists edited calibration or source files, inspect them with `git diff` before switching. Use `git switch main` to return to the course baseline on a clean tree, rebuild and start a new sourced shell before the next test.

**Publish a handbook edit.** The site builds from the `gh-pages` branch. A separate checkout lets you edit the page while keeping the code checkout on its experiment branch. From the code checkout, create the handbook worktree once:

```bash
git fetch origin
git worktree add ../remibot-handbook gh-pages
cd ../remibot-handbook
# Edit index.md, then review just that file.
git diff -- index.md
git add index.md
git commit -m "Update the lab handbook"
git push origin gh-pages
```

[View repository Actions](https://github.com/peiyuwang1018/kitchen_arm_ws/actions).

## Launch profiles

| Profile | What actually starts | When to use it |
| --- | --- | --- |
| `ui-dev` | Mock console, no CANdle | Learn the UI without hardware |
| `sim` | MoveIt fake hardware, joystick path, recorder and ROS console | Inspect planning and logging |
| `preview` | Falls back to fake hardware for control | UI preview, including the optional MuJoCo viewport |
| `hardware` | Physical CANdle, motor initialization, feedback, bridge, state manager, lift and console | Commissioned five-axis course apparatus |
| `arm-inspect` | CANdle and **motor initialization**, with no motion mapper | Hardware service session. Initialization zeros and enables the motors |
| `hardware-legacy` | CANdle, mapper, trajectory bridge and joystick, without the feedback bridge, recorder or state manager | Historical command path |
| `lift-only` | ROS console, recorder and joystick. Lift driver defaults to off | Historical isolated UI |

An unqualified integrated launch defaults to `hardware`. The old initialization assumes the arm is already in its mechanical reference pose. For an existing live graph, the topic and action inspection commands above are read-only. On the robot, use its actual ROS domain and source the installed CANdle workspace for custom motor message types. The current launch defaults to `~/motor_test_ws` for that separate workspace.

[Profile definitions](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_bringup/remibot_bringup/profile.py) · [Integrated launch](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_bringup/launch/kitchen_arm_system.launch.py) · [Motor initialization](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/motor_init.py)

## Control architecture

| Question | Interface and implementation |
| --- | --- |
| Who chooses the task? | The Qt console and joystick send operator intent. The course state manager coordinates startup, lift, poses and stirring. [State machine](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_console/remibot_console/system_state_manager.py) |
| Who plans a collision-aware path? | MoveIt uses the URDF, SRDF, planning scene and `pick_ik`. The hardware path exposes `/arm_controller/follow_joint_trajectory` through a custom bridge. A client that calls this action directly supplies its own trajectory. [MoveIt configuration](https://github.com/peiyuwang1018/kitchen_arm_ws/tree/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/kitchen_arm_moveit_config/config) |
| What leaves the bridge? | Each waypoint is published on `/arm/joint_targets` as its time arrives. The 50 Hz polling loop checks timing and cancellation. Waypoint density sets the command rate. [Trajectory bridge](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/trajectory_bridge.py) |
| What reaches CAN? | The hardware launch selects `arm_joint_mapper_filtered.py`. It checks readiness and forwards the five configured joints to `/md/motion_command`. Target position is joint angle × direction ÷ external ratio. [Mapper](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/arm_joint_mapper_filtered.py) · [Motor mapping](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/motor_config.yaml) |
| What comes back? | CANdle reports names such as `Joint 14`. The feedback bridge maps motor position × direction × external ratio to `joint4`. It publishes a complete five-joint `/joint_states` frame at 20 Hz while all cached arrivals are within 0.5 s. [Feedback bridge](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/arm_feedback_bridge.py) |

**How to interpret success.** At the reviewed revision, the action bridge looks up the planned joint name in raw motor feedback. Missing keys fall back to the desired position. It calls `succeed()` after dispatching the last waypoint. For a tracking experiment, compare timestamped targets with measured `/joint_states`. For a grasp, score the physical task separately.

**How to interpret stop.** The course state manager latches a software stop, but explicitly allows a stirring circle already in progress to finish. The hardware mapper latches its first ready signal. Before commissioning an experiment mode, verify loss-of-readiness, cancellation and a physical stop at the drive with the team. A loaded arm needs mechanical support during power removal.

## Record a run

The recorder starts automatically in the `sim` and `hardware` profiles. In a sourced terminal on the same domain, open a manual segment **before** beginning an activity, and end it after the observed outcome. If start reports an active segment, check which activity already owns the recording. The current recorder may also segment on trajectory status or joystick activity.

```bash
ros2 service list -t
ros2 service call /remibot/recording/start_segment std_srvs/srv/Trigger '{}'
# Perform the isolated simulation exercise or observe an approved lab run.
ros2 service call /remibot/recording/end_segment std_srvs/srv/Trigger '{}'
ls -dt ~/kitchen_arm_ws/data/recordings/*/
```

Use the directory for the segment you just ended. From the workspace root:

```bash
read -r -p "Completed segment directory: " segment
/usr/bin/python3 scripts/analyze_run.py "$segment"
```

| File | Meaning and checks |
| --- | --- |
| `segment.mcap` | Serialized joint states, joystick, action status, ready flag and discovered `/md/*` messages received during the segment. Check actual topics in metadata. |
| `segment.parquet` | Five joint position, velocity and effort columns per frame, arrival-relative time and readiness. The feedback bridge supplies position and velocity. Unavailable effort becomes NaN. |
| `metadata.yaml` | Segment identifier, trigger, time span, observed topics and Git SHA when available. |
| `q_ref_vs_actual.png` | Offline analyzer output. With default recorder subscriptions the desired series may be absent. Inspect the legend and sample counts before interpreting tracking error. |

For a **diagnostic target–measurement trace today**, observe an already running hardware graph with both topics present. This will record to a new directory, independently of the segment analyzer. The custom trajectory bridge runs on the CANdle path. Fake controllers can expose different topics in simulation.

```bash
ros2 topic info /arm/joint_targets --verbose
ros2 topic info /joint_states --verbose
ros2 bag record -o "tracking_$(date +%Y%m%d_%H%M%S)" /arm/joint_targets /joint_states
# Stop the recorder with Ctrl-C after the settling interval.
```

[Recorder](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_console/remibot_console/data_recorder.py) · [Analysis script](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/analyze_run.py) · [ROS 2 MCAP dependency and installation notes](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/README.md)

### Tracking recordings on the development branch

The [tracking recording change](https://github.com/peiyuwang1018/kitchen_arm_ws/tree/lab/tracking-recordings) adds the arm's dispatched joint targets to MCAP and writes the latest target observed within the segment to each measured row (`joint1_ref` and so on). A blank reference means the recorder has not seen a target for that joint in this segment. The command topic is upstream of the CAN mapper. Encoder feedback and physical task success still need separate checks.

Use the same start/end services and analysis command above. Open a manual segment before the first goal and leave it open for settling. The analyzer reads five- and six-joint tables, including older five-axis segments. To test a six-axis recording on the Ubuntu PC without starting a driver, use two Bash terminals. In **both**, work from the updated branch, source Humble and the built workspace, then set the same unused local ROS domain:

```bash
cd ~/kitchen_arm_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71
```

**Terminal A** runs only the recorder. Remap its inputs to dedicated test topic names.

```bash
ros2 run remibot_console data_recorder --ros-args -p arm_dof:=6 \
  -p output_dir:="$PWD/data/recordings" \
  -r /arm/joint_targets:=/handbook_test/targets \
  -r /joint_states:=/handbook_test/measured
```

**Terminal B** sends two labeled synthetic messages on those test topics. Check that the start and end services each return success.

```bash
ros2 service call /remibot/recording/start_segment std_srvs/srv/Trigger '{}'
ros2 topic pub --once /handbook_test/targets sensor_msgs/msg/JointState \
  "{name: ['joint6'], position: [0.20]}"
ros2 topic pub --once /handbook_test/measured sensor_msgs/msg/JointState \
  "{name: ['joint6'], position: [0.15]}"
ros2 service call /remibot/recording/end_segment std_srvs/srv/Trigger '{}'
```

Analyze the new segment. For this injected sample, joint 6 should have a target of 0.20 rad, a measured value of 0.15 rad and an RMS error of 0.05 rad. The other joint readings are missing. The five-axis bench uses the default `arm_dof:=5`. Hardware commissioning still requires the wrist model and verified drive mapping.

## Experiment roadmap

| Milestone | Evidence to collect |
| --- | --- |
| Before the five-axis teardown | Locate the physical emergency stop. With the lab supervisor verify which drive supply it interrupts, the supported-arm stop behavior and the manual restart procedure. Record connector state, reference pose, configuration revision and a short five-axis tracking trace. |
| Fixed-base bringup | A separate arm-only profile reaches ready with fresh feedback and a verified zero. Remove the lift dependency from transitions and GUI. Exercise missing feedback, cancel and stop in simulation before energizing hardware. |
| Measured trajectory completion | Reject invalid joint sets and stale feedback. On a low-speed repeatable trajectory, plot desired vs. measured position, settling time and final error. Test a delayed or missing-feedback case offline and check the action result. |
| Six axes and gripper | Verify axis direction, transmission, limits and zero on each joint. Update model, SRDF, controllers, mapper, recorder and GUI. Define a fixed tool-center point and measure gripper opening independently. Measure physical tip repeatability using an external reference. |
| One learning episode | Record RGB, measured joints, gripper state and the command accepted for execution, along with source and receipt timestamps, task, outcome and calibration version. Keep raw streams and export aligned episodes. Compare frame overlays with commanded events. |
| First learned policy | Use a scripted pick-and-place baseline and joystick demonstrations on the same objects. Evaluate an ACT policy on held-out starting poses. Report interventions and failed runs alongside successes. |
| Tactile investigation | Once the gripper repeats reliably, log left and right tactile arrays during grasp and lift. Compare simple contact thresholds with learned feedback under a controlled change of object or approach. |

Reviewed against [control revision `a11ee42`](https://github.com/peiyuwang1018/kitchen_arm_ws/commit/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5). When a launch flag or topic changes, update the commands and revision together. [Edit this handbook](https://github.com/peiyuwang1018/kitchen_arm_ws/edit/gh-pages/index.md).
