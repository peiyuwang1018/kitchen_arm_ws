---
layout: handbook
lang: zh-CN
translation_key: safety
title: 安全与实验室规则
nav_title: "安全与实验室规则"
section: Start here
nav_order: 1.5
permalink: /guides/safety_CN/
summary: 机械臂上电前要检查什么、机械臂本身带来的运动规则、怎样让它停下，以及出故障之后怎么做。第一次操作实机之前必读。
---

<ul class="chapter-map">
<li class="cm-pre"><strong>之前</strong>先在 <a href="../quick-start_CN/">mock</a> 里操作一遍，在按钮真正让东西动起来之前熟悉它们</li>
<li class="cm-learn"><strong>本页</strong>操作真实机械臂 <span class="env hw">实机</span> 的规则，以及每条规则的原因</li>
<li class="cm-next"><strong>下一步</strong><a href="../operator-console_CN/">上位机控制台</a>、<a href="../drag-teaching_CN/">拖动示教</a></li>
</ul>

五个驱动加起来，肩关节和肘关节最大能输出 24 N·m（见[硬件索引](../hardware-resources_CN/)），足以夹伤手。下面大多数规则都来自台架上真实发生过的事，链接的页面写明了是什么事。

## 1. 给机械臂上电之前
{: #before}

1. **知道怎么断电。**机械臂由一台台式电源供电，它的 **OUTPUT** 开关能立刻切断驱动电源。整个操作过程中都要让它在手边。台架上的物理急停按钮还没有验证过（见[执行器控制模式](../mab-control-modes_CN/)），不要依赖它。
2. **让机械臂靠在零位标记处。**Initialize 会在机械臂当前所在的位置把每个编码器置零；起始姿态不对，之后每个角度都会偏。
3. **清空活动范围。**机械臂够得到的桌面上，不放与任务无关的东西，也不要有人俯身在上面。
4. **新东西两人在场。**每个新功能、新配置或新录制第一次运行时，一人在上位机前，一人守在电源开关旁。
5. **一台机械臂只跑一个 Remibot 会话。**在实验室电脑上，`start_kitchen_arm.sh` 会先停掉正在运行的会话，包括正在控制机械臂的那一个。任何人启动配置之前，先确认现在谁在用。

## 2. 机械臂本身带来的运动规则
{: #motion}

这些规则由软件保证；但仍然要知道它们，因为它们解释了机械臂为什么走这些路线，以及哪些事不能用手去做。

| 规则 | 原因 |
| --- | --- |
| <span class="jt j1">J1</span> 只在 prep 姿态转动 | 机械臂折叠时，底座偏航在机械上被挡住。所有路线（示教进入和退出、回放）都先把 J2–J5 移到 prep（见[拖动示教](../drag-teaching_CN/#safety)） |
| 靠近零位时，<span class="jt j2">J2</span> 要比零位高出一段 | 收纳槽：J1 靠近零位时，J2 不能完全向后靠；J1 转开之后就可以 |
| 只在零位切换驱动模式 | 切换模式会把驱动的目标位置重置为 0，也就是零位。12 月 2 日在 prep 做这件事时，J1 从 1.85 rad 甩回了零位 |
| 读清楚限位之前，<span class="jt j5">J5</span> 保持在 ±π 以内 | 11 月 29–30 日，J5 停在 5.97 rad 附近，之后不再响应命令，很可能是驱动的位置限位 |
| 只有一个程序给驱动发命令 | `/md/motion_command` 同一时间只有一个发布者：映射器，或示教时的示教控制器。不要有第二个发布者，系统运行时也不要用 `candletool` |

## 3. 让机械臂停下
{: #stop}

| 方式 | 何时 | 发生什么 |
| --- | --- | --- |
| 上位机的 **Emergency Stop**，或手柄上的 **Options** | 看起来不对劲时 | 在任何状态下锁存急停：取消正在执行的运动；示教中则由刚性弹簧把机械臂保持在原处 |
| 手柄超出范围或关机 | 自动 | 心跳超时，同样触发急停 |
| 某个驱动 0.3 s 没有响应 | 自动 | 急停，原因里写出该驱动的 ID；编码器零点视为丢失 |
| 关掉电源 **OUTPUT** | 机械臂停不下来，或急停不够时 | 驱动立刻断电，机械臂在自重下落下 |

> 断电，或者在急停状态下 **Shut Down**，都会释放关节：机械臂会掉下来。只要可能，先用手托住。12 月 3 日示教时 J2 的驱动复位，J2 向前倒了下来（见[拖动示教的第一次测试](../drag-teaching_CN/)）。
{: .danger}

急停之后，上位机的琥珀色复位按钮会写明接下来做什么：驱动保留了标定时是 **Reset (arm moves home)**，没有保留时是 **Reset (re-init at home markers)**。后一种情况下，把机械臂放回零位标记处，再点一次 **Initialize**（见[上位机控制台](../operator-console_CN/#estop)）。

## 4. 出故障之后
{: #fault}

1. **断电重启之前先读驱动。**断电会清掉驱动的错误寄存器。先停掉 Remibot 系统，再执行 `candletool md -i <ID> info`（见[读取驱动](../hardware-resources_CN/#candletool)）。
2. **保留数据。**数据记录器会记下所有 `/md/*` 话题；记下故障发生的时间和对应的数据段。
3. **写下来。**在[项目看板](../project-board_CN/)的工作日志里加一条：发生了什么、看到了什么、改了什么。
4. **不要原样重复失败的步骤。**如果原因还没弄清楚，下一次尝试就是一次测试，需要按上面的两人规则来。

## 5. 看起来无害、其实不然的事
{: #traps}

> 上位机 Data Recorder 标签页里的 **Replay to ROS** 会把记录的 bag 重新发布到 ROS 图上，其中包括 `/md/motion_command` 和 `/remibot/transition_cmd`。如果机械臂系统正在运行，这等于在给机械臂下命令。只能在系统停止时使用。
{: .danger}

> 在实验室网络里运行 `mock` 配置的笔记本，如果不用另一个 `ROS_DOMAIN_ID`，就会加入机械臂的 ROS 图（见[快速开始](../quick-start_CN/#start)）。
{: .caution}

> 系统运行时使用 `candletool` 会报 "Resource busy … Segmentation fault"，因为 `candle_ros2` 占用着适配器。这本身无害，但读取驱动之前应先停掉系统。
{: .caution}

## 6. 离开实验室
{: #leaving}

在 STOWED 状态下 **Shut Down**，确认所有窗格都已关闭，关掉电源 **OUTPUT**，机械臂停在零位。如果把机械臂留在别的姿态，在台架上写明原因。
