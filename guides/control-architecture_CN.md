---
layout: handbook
lang: zh-CN
translation_key: control-architecture
title: 控制架构
section: Robot reference
subgroup: system
nav_order: 4
permalink: /guides/control-architecture_CN/
legacy: control-architecture
summary: 跟随一个关节目标从 MoveIt 走到 CAN 总线，再沿编码器反馈找回关节角。
---

## 指令如何下发，实测值如何返回？

<figure class="tfig ss26-single ss26-flow">
  <a href="{{ '/assets/ss26/position-path-zh.svg' | relative_url }}"><img src="{{ '/assets/ss26/position-path-zh.svg' | relative_url }}" width="520" height="435" alt="左侧从轨迹桥和关节映射节点向驱动器发送目标，右侧经反馈桥向 MoveIt 和状态管理器返回实测关节角。" decoding="async"></a>
  <figcaption>位置模式下的指令和反馈。轨迹桥也读取驱动器原始反馈，用于报告动作状态。MoveIt 使用反馈桥发布的实测关节角。</figcaption>
</figure>

| 问题 | 接口与实现 |
| --- | --- |
| 谁选择任务？ | Qt 控制台和手柄传达操作意图；课程版状态机协调启动、升降台、预设姿态和搅拌流程（2026 年 11 月 30 日起 `main` 已去掉升降台，见[启动模式](../launch-profiles_CN/)）。[状态机](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_console/remibot_console/system_state_manager.py) |
| 谁负责避碰规划？ | MoveIt 读取 URDF、SRDF 和规划场景，使用 `pick_ik` 求解逆运动学。实机通过自定义桥接节点提供 `/arm_controller/follow_joint_trajectory` 动作接口。直接调用它的客户端须自行提供轨迹。[MoveIt 配置](https://github.com/peiyuwang1018/remibot/tree/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/kitchen_arm_moveit_config/config) |
| 轨迹桥发出什么？ | 到达每个路点的计划时刻后，在 `/arm/joint_targets` 发布关节目标。50 Hz 循环检查时间和取消请求，实际指令频率由路点间隔决定。[轨迹桥](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/trajectory_bridge.py) |
| 什么传到 CAN？ | 实机配置选择 `arm_joint_mapper_filtered.py`。节点检查就绪状态，把五个关节映射到 `/md/motion_command`。目标电机位置 = 关节角 × 方向 ÷ 外部传动比。[映射代码](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/arm_joint_mapper_filtered.py) · [电机配置](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/motor_config.yaml) |
| 编码器反馈如何还原？ | CANdle 使用 `Joint 14` 等名称。反馈桥将电机位置 × 方向 × 外部传动比还原为 `joint4` 的角度。当五个关节的缓存数据均在 0.5 秒内到达时，以 20 Hz 发布完整的 `/joint_states`。[反馈桥](https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/arm_feedback_bridge.py) |

## 动作成功意味着什么？

在所查版本中，轨迹桥用规划关节名查询原始电机反馈。查不到时会用目标位置填充，发送最后一个路点后即调用 `succeed()`。要评估跟踪效果，请按时间对齐目标值和实测 `/joint_states`；抓取任务还应单独记录物体是否拿稳。

## 软件停止的范围

课程版状态机会锁存软件停止请求，但允许正在进行的一圈搅拌完成。实机映射节点也会锁存首次就绪信号。调试新实验模式前，应与团队核对就绪信号失效、轨迹取消和实体急停时驱动器的行为。切断驱动电源前需要支撑受载臂。
