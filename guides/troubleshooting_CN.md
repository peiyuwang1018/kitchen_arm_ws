---
layout: handbook
lang: zh-CN
translation_key: troubleshooting
title: 排障
nav_title: "排障"
section: Start here
nav_order: 3
permalink: /guides/troubleshooting_CN/
summary: Remibot 上真实发生过的问题，按出现的位置分类，每条写明原因和解决办法。
---

<ul class="chapter-map">
<li class="cm-learn"><strong>本页</strong>先找你看到的现象，再看原因和解决办法。每一条都在这台机械臂上发生过</li>
<li class="cm-next"><strong>没有列出？</strong>保留日志，记下你看到的现象，解决之后在这里补一条</li>
</ul>

在本页搜索（`Ctrl+F`）报错信息里的关键词。每一条都标明适用的环境：<span class="env hw">实机</span>、<span class="env mock">mock</span> 或 <span class="env mac">不需要机器人</span>。

## 启动系统
{: #start}

### `./start_kitchen_arm.sh: Permission denied`
<span class="env mac">任意</span> **原因。**脚本丢失了可执行权限，比如被某个不保留文件权限的工具复制过（git 会显示 `mode change 100755 => 100644`）。**解决。**执行 `chmod +x start_kitchen_arm.sh scripts/stop_kitchen_arm.sh`，并提交这个改动，下次检出时就不会再丢。

### 没有找到全部五个驱动
<span class="env hw">实机</span> **原因。**只有驱动 11–15 全部在 CAN 总线上响应时系统才会启动，而 CANdle 有时只注册到其中一部分。五个都找到之后就不会再掉。**解决。**停掉系统，检查电源和 CAN 接头，再启动。如果每次都缺同一个 ID，见[某个驱动没有响应](#drive-silent)。

### 上位机没有打开
<span class="env mock">mock</span> <span class="env hw">实机</span> **原因。**上位机比其他窗格晚约 18 秒启动，要等状态管理器就绪。**解决。**先等一等；然后在 tmux 里（`Ctrl+B` 加方向键）查看 *System state manager* 和 *GUI* 两个窗格里的第一条报错。

### 出现另一台电脑的节点，或者机械臂对笔记本上的操作有反应
<span class="env mock">mock</span> **原因。**两台电脑在同一个网络、同一个 ROS domain 里。**解决。**给跑 mock 的笔记本设置单独的 `ROS_DOMAIN_ID`（见[快速开始](../quick-start_CN/#start)）。

## Initialize 和急停原因
{: #estop}

上位机的急停栏会显示原因。用原因里的词在这里搜索。

### `candle_ros2 is not importable`
<span class="env hw">实机</span> **原因。**状态管理器的窗格没有 source `motor_test_ws`。**解决。**用当前版本的 `start_kitchen_arm.sh` 重新启动，它在硬件配置下会 source 这个工作空间。

### `moved ... during the settle check`
<span class="env hw">实机</span> **原因。**重新初始化时，会先用 2 秒检查没有任何驱动移动超过 0.01 rad。**解决。**扶稳机械臂，或者让它靠在限位上，再点一次 Initialize。

### `/md/zero success=[...]`
<span class="env hw">实机</span> **原因。**md_node 在当前状态下拒绝置零。**解决。**保留日志，然后停掉整个系统重新启动。

### `drive feedback lost` 或 `drives [12] are not answering`
{: #drive-silent}
<span class="env hw">实机</span> **原因。**某个驱动在 `/md/joint_states` 上超过 0.3 秒没有响应：断电、CAN 掉线、驱动重启，或者驱动已经坏了。**解决。**

1. 停掉系统，**在断电之前**先读取这个驱动：`candletool md -i 12 info`（断电会清掉错误记录；见[读取驱动](../hardware-resources_CN/#candletool)）。
2. 检查它的电源接头和 CAN 线。
3. 断电重启，启动系统，把机械臂放回零位标记处，Initialize。
4. 如果总线扫描里已经完全找不到这个驱动，就是硬件故障：停止测试这个关节，联系厂商。2026 年 12 月 4 日驱动 12（J2）就是这种情况。

### `joint2 moved 0.030 rad after set_mode POSITION_PID`
<span class="env hw">实机</span> **原因。**切换模式后驱动的目标位置是 0；如果机械臂不在零位，PID 会把它往零位拉。**解决。**12 月 4 日已修复：检查现在允许关节在静止点和目标之间运动。如果再次出现，记下是哪个关节、什么姿态。

## 让机械臂运动
{: #moving}

### 按钮是灰的
<span class="env mock">mock</span> <span class="env hw">实机</span> **原因。**这不是故障：在当前状态下，状态机会拒绝这个请求。**解决。***Next:* 一行列出了现在能做的事；[上位机控制台](../operator-console_CN/#system-state)里的表格写明了每个按钮在哪些状态下可用。

### 手柄摇杆没有反应
<span class="env hw">实机</span> **原因。**只有在 MANUAL 模式、READY 下的 IDLE、PREP_POSE 或 OVER_POT、并且没有运动在执行时，才能点动。**解决。**确认顶部显示 MANUAL，状态条处在这三个状态之一。

### MoveIt 的运动比缩放系数应有的速度更快
<span class="env mock">mock</span> <span class="env hw">实机</span> **原因。**关节速度和加速度限制没有设置，所以 MoveIt 按 1 rad/s 和 1 rad/s² 为每条轨迹计时，并忽略缩放系数。**解决。**在 `joint_limits.yaml` 里设置真实的限制（见[运动规划](../motion-planning_CN/)）。

### J5 停在 5.97 rad 附近，之后不再响应命令
<span class="env hw">实机</span> **原因。**很可能是驱动的位置限位（2026 年 11 月 29–30 日）。**解决。**prep 现在使用 J5 = 0。要让 J5 超出 ±π 之前，先读出 J5 的限位（`candletool md -i 15 info`）。

### 长时间运行后 CANdle 掉驱动
<span class="env hw">实机</span> **原因。**尚未查明。长时间运行中会随机掉不同的 ID，与驱动本身和接线无关；有一次导致一个 ROS 2 进程崩溃。**解决。**重启实验室电脑后恢复。如果再次发生，记下运行了多久、在什么时间。

## 工具
{: #tools}

### `candletool` 报 `Resource busy … Segmentation fault`
<span class="env hw">实机</span> **原因。**系统运行时 `candle_ros2` 占用着 CANdle 适配器。**解决。**先停掉系统（`pgrep -af candle` 应当没有任何输出），再运行 `candletool`（[详细说明](../hardware-resources_CN/#candletool)）。

### mock 里录的轨迹不在实机的录制库里
<span class="env mock">mock</span> **原因。**这是有意设计的：mock 保存到 `~/remibot_teach_mock/`，实机保存到 `~/remibot_teach/`，这样一条没在实机上跑过的录制不会被误拿到实机上回放。**解决。**如果确实要在实机上回放，手动把文件复制过去。

### 上位机显示 *Feedback N/A*
<span class="env mock">mock</span> **原因。**在 mock 中是正常的：反馈桥读取的是驱动，而 mock 里没有驱动。在硬件配置下，这表示反馈桥没有运行。
