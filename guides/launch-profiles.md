---
layout: handbook
lang: en
translation_key: launch-profiles
title: Launch profiles
section: Robot reference
nav_order: 3
permalink: /guides/launch-profiles/
legacy: launch-profiles
summary: Choose the process set for simulation, hardware inspection or the original kitchen demo.
---

## Profile reference

| Profile | What actually starts | When to use it |
| --- | --- | --- |
| `ui-dev` | Mock console, no CANdle | Learn the UI without hardware |
| `sim` | MoveIt fake hardware, joystick path, recorder and ROS console | Inspect planning and logging |
| `preview` | Falls back to fake hardware for control | UI preview, including the optional MuJoCo viewport |
| `hardware` | Physical CANdle, motor initialization, feedback, bridge, state manager, lift and console | Commissioned five-axis course apparatus |
| `arm-inspect` | CANdle and **motor initialization**, with no motion mapper | Hardware service session. Initialization zeros and enables the motors |
| `hardware-legacy` | CANdle, mapper, trajectory bridge and joystick, without the feedback bridge, recorder or state manager | Historical command path |
| `lift-only` | ROS console, recorder and joystick. Lift driver defaults to off | Historical isolated UI |

## Before hardware bringup

An unqualified integrated launch defaults to `hardware`. The old initialization assumes the arm is already in its mechanical reference pose. For an existing live graph, the topic and action inspection commands in the [quick start](../quick-start/) are read-only. On the robot, use its actual ROS domain and source the installed CANdle workspace for custom motor message types. The current launch defaults to `~/motor_test_ws` for that separate workspace.

[Profile definitions](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_bringup/remibot_bringup/profile.py) · [Integrated launch](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_bringup/launch/kitchen_arm_system.launch.py) · [Motor initialization](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/motor_init.py)
