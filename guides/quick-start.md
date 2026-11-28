---
layout: handbook
lang: en
translation_key: quick-start
title: Quick start
section: Start here
nav_order: 1
permalink: /guides/quick-start/
legacy: quick-start
summary: Open the mock console, plan a motion in RViz and inspect its simulated feedback.
---

## Open the mock console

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

## Plan in simulation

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

## Inspect the ROS graph

In another terminal on the same domain, source the ROS environment and workspace again. Inspect who owns the state and which controller accepts a goal.

```bash
ros2 topic info /joint_states --verbose
ros2 topic echo /joint_states --once
ros2 action list -t
ros2 action info /arm_controller/follow_joint_trajectory
```

In RViz, set a reachable joint goal and select **Plan**. The preview is the planned path. In this isolated simulation, select **Execute** and observe the simulated joint feedback. The two operations correspond to separate layers of the stack.
