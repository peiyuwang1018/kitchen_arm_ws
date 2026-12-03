---
layout: handbook
lang: zh-CN
translation_key: drag-teaching
title: 控制台中的拖动示教
nav_title: "拖动示教"
section: Robot reference
subgroup: features
nav_order: 7
permalink: /guides/drag-teaching_CN/
summary: 从 STOWED 进入示教，在重力和摩擦补偿下用手拖动机械臂、录制，并从 PREP_POSE 回放。包括原理、安全设计和测试方法。
---

## 0. 当前状态（2026-12-03）
{: #status}

已在 `feat/impedance-control` 上实现（提交 `ebaf2d1`），离线测试和模拟均通过，**还没有通过控制台在实机上运行过**。拖动手感本身已在 12 月 2 日用 `scripts/impedance_test.sh` 调好（见[重力与摩擦实验报告](../gravity-report_CN/)）；控制台使用同一个设置文件 `scripts/impedance_test.yaml`。

## 1. 操作方法
{: #operate}

| 步骤 | GUI（State Controls） | 手柄 |
| --- | --- | --- |
| 从 STOWED、AUTO 开始 | **Enter Teaching** | **Share** |
| 等待：在 home 切到 IMPEDANCE，然后 home → prep → J1 转到 1.867 → 示教姿态 | 状态 `TEACH_ENTERING` | |
| 用手拖动 J1–J4（J5 固定） | 状态 `TEACHING` | |
| 录制 | **Start Recording** / **Stop Recording** | **L1** 切换 |
| 退出：回 prep、回 home、切回 POSITION_PID | **Exit Teaching** | **Share** |
| 回放最新的录制（READY、PREP_POSE、AUTO） | **Replay Latest** | **Share** |

停止录制时（或在录制中退出示教时），录制保存到 `~/remibot_teach/teach_<日期>_<时间>.json`。

拖动时，关节推过范围端点会遇到软墙（10 N·m/rad）；再往外 0.06 rad，或速度超过上限（0.8 rad/s，J4/J5 为 1.5），机械臂会被**接住**：硬弹簧在 1 秒内把它拉回范围内，0.5 秒后恢复拖动。

## 2. 实现方式
{: #design}

```
GUI / 手柄 ──/remibot/transition_cmd──▶ system_state_manager ──Trigger──▶ teach_controller
                                              ▲                                   │
                     /remibot/teach/status ───┘         /md/motion_command、/md/impedance_command、/md/set_mode
                                                                                  │
arm_joint_mapper ◀── /arm/teach_active（为 true 时停止转发 /arm/joint_targets）     ┘
```

* **teach_controller**（`scripts/teach_controller.py`，由 launch 文件随映射器一起启动）平时空闲，收到请求才工作。服务为 `/remibot/teach/{enter,exit,hold,record_start,record_stop}`；状态话题包含阶段、是否在录制、最近的文件以及事件计数（`entered`、`exited`、`recorded`、`fault`、`fault_hold`）。
* **状态管理器**：`STOWED → TEACH_ENTERING → TEACHING → TEACH_EXITING → STOWED`。只能从 STOWED 进入示教，也就是机械臂在 home 时。
* **回放**（第 3 层 `REPLAYING`，从 `PREP_POSE` 开始）：先在 prep 把 J1 转到录制的起始 J1，用 MoveIt 走到第一个点，通过轨迹桥在 POSITION_PID 下播放录制（重采样为 20 Hz，必要时减速到 ≤ 0.5 rad/s，J4/J5 为 0.8），在最终的 J1 角度收回 prep，再回到 prep。开头和结尾静止的部分会被去掉；超出关节限位的录制在任何动作之前就会被拒绝。

## 3. 内置的安全规则
{: #safety}

1. **驱动模式只在 home 切换。** `set_mode` 会把驱动的目标复位为 0，也就是 home（12 月 2 日在 prep 切换时 J1 从 1.85 rad 甩回）。进入和退出示教都在 home 进行，切换时力矩上限为前馈 + 0.6 N·m，之后观察 0.5 秒；任何关节动了超过 0.03 rad 就失能驱动，需要重新初始化。
2. **J1 只在 prep 转动。** 进入路线、退出路线（先在当前 J1 角度把 J2–J5 收回 prep）以及回放都遵守这一点。
3. **`/md/motion_command` 只有一个发送者。** `/arm/teach_active` 为 true 时映射器停止转发。
4. **示教中 ESTOP** 用硬弹簧保持机械臂（仍在 IMPEDANCE）；**复位**后走正常的退出流程回到 STOWED。驱动反馈丢失或切换失败会锁定 ESTOP，并要求重新初始化。
5. 示教结束时写回**驱动 maxTorque**（24/24/24/7/4.1 N·m）。

## 4. 第一次实机测试（建议）
{: #test}

1. 拉取 `feat/impedance-control`，`colcon build --packages-select remibot_console remibot_bringup`，照常启动控制台，进入 STOWED。
2. **Enter Teaching**，观察机械臂走到示教姿态。手放在电源旁。
3. 稍微拖一下，**Exit Teaching**：机械臂应收回、回 home、最后处于 STOWED。再试一次拖动中按 ESTOP，然后复位。
4. 再次进入，慢慢录 10–20 秒，退出。检查 `~/remibot_teach` 里的文件。
5. READY → PREP_POSE → **Replay Latest**：第一次手放在电源旁；回放会被限速到 ≤ 0.5 rad/s。
