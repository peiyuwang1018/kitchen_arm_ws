---
layout: handbook
lang: zh-CN
translation_key: quick-start
title: 快速开始
section: Start here
nav_order: 1
permalink: /guides/quick-start_CN/
legacy: quick-start
summary: 安装、编译，并在 MoveIt 虚拟硬件上运行完整的上位机，不需要机械臂和驱动。然后走一遍第一次操作，再看看底下的 ROS 图。
---

<ul class="chapter-map">
<li class="cm-pre"><strong>之前</strong>装好 ROS 2 Humble 的 Ubuntu 22.04；会用终端（<a href="../learning-path_CN/#operator">学习路线第 1 级</a>）</li>
<li class="cm-learn"><strong>本章</strong>编译工作空间，启动 <code>mock</code> 配置，完成一次从 Initialize 到 Shut Down 的操作，并看清背后有哪些节点和话题</li>
<li class="cm-next"><strong>下一步</strong><a href="../safety_CN/">安全与实验室规则</a>，然后读<a href="../operator-console_CN/">上位机控制台</a></li>
</ul>

`mock` 配置让真实的状态管理器和上位机运行在 MoveIt 的虚拟硬件上。每个按钮的行为都和实机一样，只是动的是 RViz 里的机械臂。不需要机械臂、CANdle 适配器，也不需要电机工作空间。

> **状态（2026 年 12 月 5 日）。**mock 配置 12 月 4 日已在实验室电脑上运行过。下面的安装步骤按各个包的依赖清单整理，还没有在一台全新安装的电脑上完整走过一遍。如果哪一步失败，请把看到的现象记到[排障](../troubleshooting_CN/)里。
{: .caution}

## 1. 安装依赖（每台电脑一次）
{: #install}

ROS 2 Humble 本身按[官方 Ubuntu 安装说明](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)安装（选 `ros-humble-desktop`）。然后安装 Remibot 额外用到的包：

<p class="run mac"><span>任意 Ubuntu 22.04 电脑</span> 只需一次</p>

```bash
sudo apt update
sudo apt install tmux python3-pip python3-colcon-common-extensions ros-humble-moveit ros-humble-pick-ik ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-joy
```

| 包 | Remibot 为什么需要它 |
| --- | --- |
| `tmux` | 启动脚本把每个节点放在同一个 tmux 会话的一个窗格里 |
| `colcon` | 编译工作空间 |
| `ros-humble-moveit` | `move_group`、RViz 的 MotionPlanning 面板、各个规划器 |
| `ros-humble-pick-ik` | `kinematics.yaml` 里指定的 IK 求解器（[逆运动学](../inverse-kinematics_CN/#remibot)） |
| `ros2-control`、`ros2-controllers` | 虚拟硬件（`mock_components/GenericSystem`）和执行轨迹的 `arm_controller` |
| `ros-humble-joy` | 手柄驱动；没有手柄也不影响 |

## 2. 获取代码并编译
{: #build}

启动脚本默认工作空间在 `~/kitchen_arm_ws`，所以克隆到这里。

<p class="run mac"><span>任意 Ubuntu 22.04 电脑</span></p>

```bash
git clone https://github.com/peiyuwang1018/remibot.git ~/kitchen_arm_ws
cd ~/kitchen_arm_ws
source /opt/ros/humble/setup.bash
python3 -m pip install --user -r src/remibot_console/requirements.txt
colcon build
source install/setup.bash
```

`requirements.txt` 是上位机用到的 Python 库（PySide6 负责窗口，pyqtgraph 和 matplotlib 画图，mcap 和 pandas 读写记录）。`colcon build` 编译 `src/` 下的四个包，大约一两分钟。

> 每开一个新终端，都要重新执行这两行 `source`，`ros2` 才能找到 Remibot。写进 `~/.bashrc` 可以省事；启动脚本会在它的每个窗格里自己 source。
{: .tip}

## 3. 启动 mock 系统
{: #start}

> 在**实验室电脑**上，每次运行 `start_kitchen_arm.sh` 都会先停掉正在运行的 Remibot 会话，包括正在控制机械臂的那一个。有人在操作机械臂时，绝不要在那台电脑上启动任何配置。
{: .danger}

<p class="run mock"><span>mock</span> 没有任何实物在动</p>

```bash
cd ~/kitchen_arm_ws
./start_kitchen_arm.sh mock
```

终端会变成一个 tmux 会话，每个节点一个窗格：MoveIt 和 RViz、mock 驱动、厨房场景、数据记录器、手柄驱动、状态管理器和上位机。几秒后 RViz 打开；约 18 秒后状态管理器就绪，上位机打开。上位机右上角始终显示紫色的 **SIMULATION · no drives**：看到它，就说明背后没有真实的机械臂。

| tmux 按键 | 作用 |
| --- | --- |
| `Ctrl+B`，再按方向键 | 切换到另一个窗格 |
| `Ctrl+B`，再按 `z` | 放大当前窗格，再按一次恢复 |
| `Ctrl+B`，再按 `d` | 离开 tmux，所有程序继续运行（`tmux attach -t kitchen_arm` 回来） |

> 在共享的实验室网络里，另一台电脑运行 `mock` 时，会看到机械臂系统的话题，机械臂系统也会看到 mock 的话题，除非两边用不同的 ROS domain。在用来跑 mock 的笔记本上，启动前把 `export ROS_DOMAIN_ID=71`（1 到 101 之间任意一个没人用的数字）写进 `~/.bashrc`；要连机械臂时再删掉。
{: .caution}

## 4. 第一次操作
{: #session}

<figure class="report-figure">
<a href="{{ '/assets/console-stowed-2026-12-04.png' | relative_url }}"><img src="{{ '/assets/console-stowed-2026-12-04.png' | relative_url }}" width="1600" height="900" style="height:auto" alt="STOWED 状态的上位机：紫色的 SIMULATION no drives 标签、状态条、Next 动作、State Controls、关节反馈、实时三维机械臂和状态图。"></a>
<figcaption>Initialize 之后的 STOWED 状态。<b>Next:</b> 一行始终列出现在能做的动作。</figcaption>
</figure>

1. 点 **Initialize System**，然后在对话框里点 **Zero**。状态经 CALIBRATING 到 STOWED。
2. 点 **Enter Working State**，再点 **Enter Prep Pose**。观察 RViz 里的机械臂和状态条里高亮的格子。
3. 点 **Stow** 回到零位。然后 **Enter Teaching**、**Start Recording**，在 RViz 里移动机械臂（拖动末端的交互标记，点 **Plan & Execute**），**Stop Recording** 并起标题，**Exit Teaching**。
4. 回到 READY 的 PREP_POSE，打开 **Trajectories** 标签页，选中你的录制，点 **Replay**。
5. 点 **Shut Down**：机械臂收回，所有窗格关闭。

每个按钮、标签页和恢复流程都在[上位机控制台](../operator-console_CN/)里，[mock 一节](../operator-console_CN/#mock)还有一次更完整的操作。

## 5. 看看底下的 ROS 图
{: #graph}

mock 会话运行时，再开一个终端。每一行都向正在运行的系统问一个问题。

<p class="run mock"><span>mock</span> 第二个终端</p>

```bash
source /opt/ros/humble/setup.bash
source ~/kitchen_arm_ws/install/setup.bash
ros2 node list
ros2 topic echo /remibot/system_state --once
ros2 topic hz /joint_states
ros2 action list -t
ros2 service list | grep teach
```

| 命令 | 告诉你什么 |
| --- | --- |
| `ros2 node list` | 所有在运行的节点：`move_group`、`system_state_manager`、`mock_drives`、各个控制器…… |
| `ros2 topic echo /remibot/system_state --once` | 状态管理器当前的状态（JSON），也就是上位机显示的那些数据 |
| `ros2 topic hz /joint_states` | 虚拟硬件多久报告一次关节角 |
| `ros2 action list -t` | 长时间运行的目标：`/move_action`（MoveIt）和 `/arm_controller/follow_joint_trajectory`（执行） |
| `ros2 service list \| grep teach` | `mock_drives` 代替示教控制器提供的示教服务 |

这些部分怎样连在一起，是[控制架构](../control-architecture_CN/)的内容。

## 6. 停止
{: #stop}

在上位机里点 **Shut Down** 会停止所有程序。如果上位机已经关了，或者有东西卡住：

<p class="run mac"><span>任意装了 Remibot 的电脑</span></p>

```bash
bash ~/kitchen_arm_ws/scripts/stop_kitchen_arm.sh
```

它会结束 tmux 会话，以及那些否则会继续发布消息的后台进程。

> 如果只想看看界面布局，背后不要任何 ROS 节点，上位机还有一个自带的 mock：`ros2 run remibot_console kitchen_arm_gui --backend mock`（即 `ui-dev` 配置）。按钮会改变状态，但不会规划，什么都不会动，RViz 里也不会。
{: .tip}
