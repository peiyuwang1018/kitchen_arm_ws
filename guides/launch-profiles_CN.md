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
| `hardware` | 物理 CANdle、电机初始化、反馈与轨迹桥接、状态机、升降台（`lab/console-no-lift` 已移除）、控制台 | 已调试的五轴课程装置 |
| `arm-inspect` | CANdle 和**电机初始化**，没有运动映射节点 | 实机维护。初始化会置零并使能电机 |
| `hardware-legacy` | CANdle、运动映射、轨迹桥接、手柄 | 复查早期指令路径，缺少反馈桥、记录器和状态机 |
| `lift-only` | ROS 控制台、记录器和手柄，升降台驱动默认关闭 | 复查旧版升降台界面；`lab/console-no-lift` 已删除 |

## 启动实机前

集成启动文件默认使用 `hardware`。旧版初始化假定机械臂已经位于机械参考姿态。查看已有系统时，可以使用[快速开始](../quick-start_CN/)中的话题和动作查询命令。在实机上使用其实际 ROS 域，并加载安装 CANdle 自定义消息类型的工作空间。当前启动配置默认在 `~/motor_test_ws` 寻找这个独立工作空间。


## 无升降台分支的首次检查（`lab/console-no-lift`）

**状态（2026-11-28）**：代码已提交（[`a8c2c03`](https://github.com/peiyuwang1018/kitchen_arm_ws/tree/a8c2c03911006921fe8b5d53e94d7445f1a99f61)），离线测试通过（107 项，云端工作区，以 ROS 消息桩运行），**实机未验证**。本分支建在 `lab/gravity-compensation` 之上，移除了升降台驱动、`lift-only` 模式、`safe_lifting` 姿态和 `allow_uncalibrated` 参数。状态机第二层改为：

`BOOT → WAITING_MANUAL_INIT → CALIBRATING → STOWED ⇄ READY`

**Enter Working** 从 `STOWED` 直接进入 `READY`，不产生运动；**Stow** 先经 `MOVING_TO_HOME` 回到 home。第一次在实机上使用前，按下面的顺序检查。

1. **离线**：在工作区根目录运行 `python3 -m unittest discover -s src/remibot_console/test -p "test_*.py"`（先 source ROS 和 `install/setup.bash`）。预期全部 OK。
2. **Mock**：`./start_kitchen_arm.sh ui-dev`。依次点 Initialize → Zero → Enter Working → Enter Prep Pose → Stow。状态条应为 `MANUAL INIT → CALIB → STOWED → READY(IDLE) → PREP_POSE → MOV→HOME → STOWED`，不出现任何 LIFT 状态。
3. **实机，由操作员批准**：`./start_kitchen_arm.sh hardware`。tmux 中不应再有 "Lift driver" 窗格。`ros2 topic echo /arm/feedback_status` 应持续输出 `"state":"ok"`，控制台顶栏显示 `Feedback OK`。按第 2 步的顺序操作；Stow 时机械臂应回到 home 后才显示 `STOWED`。
4. **反馈异常检查（可选，操作员决定）**：反馈桥报告缺轴、陈旧或全零帧时，顶栏和 System State → Feedback and Torque 横幅变红，τ meas 列显示 `--`。这只是显示，不会拦截指令；运动保护仍由状态机和底层驱动负责。

| 现象 | 下一步 |
| --- | --- |
| state manager 启动即退出，提示 `poses.yaml` | 本分支只需要 `home`、`prep`、`over_pot`。检查是否用了旧的安装目录，重新 `colcon build` |
| 状态停在 `CALIBRATING` | `/arm/motors_ready` 未为 true，查看 motor_init 窗格 |
| Stow 后停在 `MOV→HOME` 或进入 ESTOP | MoveIt 或轨迹桥未完成 home 目标，查看 state manager 日志 |
| 顶栏 `Feedback partial` | `/joint_states` 新鲜但没有 `/arm/feedback_status`：运行的是旧反馈桥，或处于仿真 |

**回退**：`git switch lab/gravity-compensation`（或 `main`），重新编译。实验数据不受影响。

[模式定义](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_bringup/remibot_bringup/profile.py) · [集成启动文件](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/src/remibot_bringup/launch/kitchen_arm_system.launch.py) · [电机初始化](https://github.com/peiyuwang1018/kitchen_arm_ws/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/motor_init.py)
