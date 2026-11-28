---
layout: handbook
lang: zh-CN
translation_key: launch-profiles
title: 启动模式
section: Robot reference
nav_order: 3
permalink: /guides/launch-profiles_CN/
legacy: launch-profiles
summary: 按仿真、实机检查或上学期的厨房演示选择要启动的进程。
---

## 各模式会启动什么？

| 模式 | 启动内容 | 典型用途 |
| --- | --- | --- |
| `ui-dev` | mock 控制台，无 CANdle | 离线熟悉界面 |
| `sim` | MoveIt 模拟硬件、手柄通路、记录器、ROS 控制台 | 检查规划和记录 |
| `preview` | 控制端回退到模拟硬件 | 预览界面，可选 MuJoCo 视窗 |
| `hardware` | 物理 CANdle、电机初始化、反馈与轨迹桥接、状态机、升降台、控制台 | 已调试的五轴课程装置 |
| `arm-inspect` | CANdle 和**电机初始化**，没有运动映射节点 | 实机维护。初始化会置零并使能电机 |
| `hardware-legacy` | CANdle、运动映射、轨迹桥接、手柄 | 复查早期指令路径，缺少反馈桥、记录器和状态机 |
| `lift-only` | ROS 控制台、记录器和手柄，升降台驱动默认关闭 | 复查旧版升降台界面 |

## 启动实机前

集成启动文件默认使用 `hardware`。旧版初始化假定机械臂已经位于机械参考姿态。查看已有系统时，可以使用[快速开始](../quick-start_CN/)中的话题和动作查询命令。在实机上使用其实际 ROS 域，并加载安装 CANdle 自定义消息类型的工作空间。当前启动配置默认在 `~/motor_test_ws` 寻找这个独立工作空间。

[模式定义](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_bringup/remibot_bringup/profile.py) · [集成启动文件](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_bringup/launch/kitchen_arm_system.launch.py) · [电机初始化](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/motor_init.py)
