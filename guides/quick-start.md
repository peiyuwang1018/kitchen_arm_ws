---
layout: handbook
lang: en
translation_key: quick-start
title: Quick start
section: Start here
nav_order: 1
permalink: /guides/quick-start/
legacy: quick-start
summary: Install, build and run the whole console on MoveIt's fake hardware, with no arm and no drives. Then a first session and a look at the ROS graph underneath.
---

<ul class="chapter-map">
<li class="cm-pre"><strong>Before</strong>Ubuntu 22.04 with ROS 2 Humble installed; a terminal you are comfortable in (<a href="../learning-path/#operator">learning path, level 1</a>)</li>
<li class="cm-learn"><strong>You will</strong>Build the workspace, start the <code>mock</code> profile, run a session from Initialize to Shut Down, and see which nodes and topics are behind it</li>
<li class="cm-next"><strong>Next</strong><a href="../safety/">Safety and lab rules</a>, then <a href="../operator-console/">the operator console</a></li>
</ul>

The `mock` profile runs the real state manager and the operator console on MoveIt's fake hardware. Every button behaves as on the arm; the arm that moves is the one in RViz. You need neither the arm, nor the CANdle adapter, nor the motor workspace.

> **Status (5 Dec 2026).** The mock profile ran on the lab PC on 4 Dec. The install steps below follow the package manifests; a walk-through on a freshly installed machine is still to be done. If a step fails, note what you saw in [troubleshooting](../troubleshooting/).
{: .caution}

## 1. Install the dependencies (once per computer)
{: #install}

ROS 2 Humble itself: follow the [official installation for Ubuntu](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) (the `ros-humble-desktop` variant). Then the packages Remibot uses on top:

<p class="run mac"><span>Any Ubuntu 22.04 computer</span> once</p>

```bash
sudo apt update
sudo apt install tmux python3-pip python3-colcon-common-extensions ros-humble-moveit ros-humble-pick-ik ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-joy
```

| Package | Why Remibot needs it |
| --- | --- |
| `tmux` | The start script opens every node in its own pane of one tmux session |
| `colcon` | Builds the workspace |
| `ros-humble-moveit` | `move_group`, the RViz MotionPlanning panel, the planners |
| `ros-humble-pick-ik` | The IK solver named in `kinematics.yaml` ([inverse kinematics](../inverse-kinematics/#remibot)) |
| `ros2-control`, `ros2-controllers` | The fake hardware (`mock_components/GenericSystem`) and the `arm_controller` that executes trajectories |
| `ros-humble-joy` | Joystick driver; harmless without a joystick |

## 2. Get the code and build
{: #build}

The start script expects the workspace at `~/kitchen_arm_ws`, so clone it there.

<p class="run mac"><span>Any Ubuntu 22.04 computer</span></p>

```bash
git clone https://github.com/peiyuwang1018/remibot.git ~/kitchen_arm_ws
cd ~/kitchen_arm_ws
source /opt/ros/humble/setup.bash
python3 -m pip install --user -r src/remibot_console/requirements.txt
colcon build
source install/setup.bash
```

`requirements.txt` holds the console's Python libraries (PySide6 for the window, pyqtgraph and matplotlib for plots, mcap and pandas for recordings). `colcon build` builds the four packages in `src/`; it takes a minute or two.

> Every new terminal needs both `source` lines again before `ros2` can see Remibot. Adding them to `~/.bashrc` saves typing; the start script sources them in each of its panes by itself.
{: .tip}

## 3. Start the mock system
{: #start}

> On the **lab PC**, any start of `start_kitchen_arm.sh` first stops the running Remibot session, including one that is controlling the arm. Never start a profile there while someone is working with the arm.
{: .danger}

<p class="run mock"><span>mock</span> nothing physical moves</p>

```bash
cd ~/kitchen_arm_ws
./start_kitchen_arm.sh mock
```

The terminal turns into a tmux session with one pane per node: MoveIt with RViz, mock drives, kitchen scene, data recorder, joystick driver, state manager and the console. RViz opens within a few seconds, the console after about 18 s, once the state manager is up. The console shows a purple **SIMULATION · no drives** label in the top right the whole time: that is how you know no real arm is behind it.

| tmux keys | Does |
| --- | --- |
| `Ctrl+B`, then an arrow key | Move to another pane |
| `Ctrl+B`, then `z` | Enlarge the current pane, again to restore |
| `Ctrl+B`, then `d` | Leave tmux; everything keeps running (`tmux attach -t kitchen_arm` to return) |

> On a shared lab network, a second computer running `mock` sees the arm's topics and the arm's stack sees the mock's, unless they use different ROS domains. On a laptop used for mock, put `export ROS_DOMAIN_ID=71` (any unused number from 1 to 101) in `~/.bashrc` before starting; take it out again to talk to the arm.
{: .caution}

## 4. A first session
{: #session}

<figure class="report-figure">
<a href="{{ '/assets/console-stowed-2026-12-04.png' | relative_url }}"><img src="{{ '/assets/console-stowed-2026-12-04.png' | relative_url }}" width="1600" height="900" style="height:auto" alt="The console at STOWED with the purple SIMULATION no drives label, the state strip, Next actions, State Controls, joint feedback, the live 3D arm and the state graph."></a>
<figcaption>The console at STOWED after Initialize. <b>Next:</b> always lists what can be done now.</figcaption>
</figure>

1. **Initialize System**, then **Zero** in the dialog. The state goes CALIBRATING → STOWED.
2. **Enter Working State**, then **Enter Prep Pose**. Watch the arm in RViz and the highlighted box in the state strip.
3. **Stow**: back home. Then **Enter Teaching**, **Start Recording**, move the arm in RViz (drag the marker at the tool, **Plan & Execute**), **Stop Recording**, give it a title, **Exit Teaching**.
4. Back in READY at PREP_POSE, open the **Trajectories** tab, select your recording and press **Replay**.
5. **Shut Down**: the arm stows and every pane closes.

Every button, tab and recovery path is described in [the operator console](../operator-console/), including a longer session in its [mock section](../operator-console/#mock).

## 5. Look at the ROS graph underneath
{: #graph}

While the mock session runs, open a second terminal. Each line asks the running system one question.

<p class="run mock"><span>mock</span> second terminal</p>

```bash
source /opt/ros/humble/setup.bash
source ~/kitchen_arm_ws/install/setup.bash
ros2 node list
ros2 topic echo /remibot/system_state --once
ros2 topic hz /joint_states
ros2 action list -t
ros2 service list | grep teach
```

| Command | What it tells you |
| --- | --- |
| `ros2 node list` | Every running node: `move_group`, `system_state_manager`, `mock_drives`, the controllers… |
| `ros2 topic echo /remibot/system_state --once` | The state manager's current state as JSON: the same data the console shows |
| `ros2 topic hz /joint_states` | How often the fake hardware reports joint angles |
| `ros2 action list -t` | Long-running goals: `/move_action` (MoveIt) and `/arm_controller/follow_joint_trajectory` (execution) |
| `ros2 service list \| grep teach` | The teaching services that `mock_drives` provides in place of the teach controller |

How these pieces fit together is the subject of [control architecture](../control-architecture/).

## 6. Stop
{: #stop}

**Shut Down** in the console stops everything. If the console is already closed, or something hangs:

<p class="run mac"><span>Any Remibot computer</span></p>

```bash
bash ~/kitchen_arm_ws/scripts/stop_kitchen_arm.sh
```

It ends the tmux session and the background processes that would otherwise keep publishing.

> To look at the layout without ROS nodes behind it, the console also has a built-in mock: `ros2 run remibot_console kitchen_arm_gui --backend mock` (the `ui-dev` profile). Buttons change states, but nothing is planned and nothing moves, not even in RViz.
{: .tip}
