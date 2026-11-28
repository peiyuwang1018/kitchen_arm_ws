---
layout: handbook
lang: zh-CN
translation_key: quick-start
title: 快速开始
section: Start here
nav_order: 1
permalink: /guides/quick-start_CN/
legacy: quick-start
summary: 打开模拟控制台，在 RViz 规划一次运动，然后查看模拟关节反馈。
---

## 打开模拟控制台

在装有 ROS 2 Humble、colcon 和控制台依赖的 Ubuntu 22.04 电脑上打开 Bash。第一次熟悉操作界面可以使用 mock 后端，摄像头、手柄和电机工作空间均可省略。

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

## 在仿真中规划运动

控制台打开后应显示模拟系统状态。下面的 MoveIt 练习还需要机械臂描述、MoveIt 配置、`pick_ik` 和模拟控制器。在实验室网络上，给本练习的**每一个终端**设置同一个空闲 ROS 域，隔离模拟反馈、动作服务器和实机节点。

```bash
# Example unused domain for an isolated exercise
export ROS_DOMAIN_ID=71
cd ~/kitchen_arm_ws
source /opt/ros/humble/setup.bash
colcon build --packages-up-to remibot_bringup
source install/setup.bash
ros2 launch remibot_bringup kitchen_arm_system.launch.py profile:=sim kitchen_ws:="$PWD"
```

## 查看 ROS 节点之间的连接

另开终端，加载同一套 ROS 环境和工作空间，使用相同的 ROS 域。运行以下命令，查看谁发布关节状态、哪个动作服务器接收轨迹。

```bash
ros2 topic info /joint_states --verbose
ros2 topic echo /joint_states --once
ros2 action list -t
ros2 action info /arm_controller/follow_joint_trajectory
```

在 RViz 中设一个可达的关节目标，点 **Plan** 看规划预览。接着在这个隔离的仿真中点 **Execute**，观察关节反馈。这样就可以分别看到规划结果和执行时产生的状态。
