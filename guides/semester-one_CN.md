---
layout: handbook
lang: zh-CN
translation_key: semester-one
title: 第一学期项目回顾
summary: 2026 夏季学期 · CAD Engineering Project for Intelligent Systems。一个收进灶台吸风槽的五轴机械臂，从第一张装配图到空锅搅拌实机演示。
section: Project
subgroup: archive
widget: report
nav_order: 18
permalink: /guides/semester-one_CN/
---

{% include report-intro.html %}


设计的起点是厨房里两个互相牵制的尺寸。做饭时，腕部要够到炉面上的锅；收纳时，整个机构要折回约 80 mm 宽的吸风槽。团队把问题拆成三个子系统：折叠式机械臂、可拆换的厨具，以及把整机升出或降回台面的升降机构。

<figure class="report-figure">
  <a href="../../assets/report/bench.jpg"><img src="../../assets/report/bench.jpg" alt="整机装入灶台、实验台全景，以及机械臂在空锅上方执行搅拌。" loading="lazy" decoding="async"></a>
  <figcaption>原报告图 43 · 印刷第 55 页。左至右为灶台集成、整机测试和自主搅拌。最后一张是验收时使用的空锅。</figcaption>
</figure>

## 从收纳包络到五轴机械臂
{: #mechanics}

底座偏航负责把手臂转向锅区，肩、肘负责伸展，腕部俯仰和滚转调整工具。基座电机通过同步带偏置布置，给线束留出中空通道；腕部俯仰也用同步带，把驱动器留在前臂近端。设计既要考虑工作姿态，也要保证打印件、轴承、驱动器和线束在折叠时彼此让位。

<figure class="report-figure">
  <a href="../../assets/report/folding.jpg"><img src="../../assets/report/folding.jpg" alt="五轴臂折叠后的投影图，标出了机械本体的外廓尺寸。" loading="lazy" decoding="async"></a>
  <figcaption>原报告图 4 · 印刷第 11 页。折叠尺寸决定关节如何叠放。后期换上的较宽相机会超出原本的收纳包络。</figcaption>
</figure>
<figure class="report-figure">
  <a href="../../assets/report/assembly.jpg"><img src="../../assets/report/assembly.jpg" alt="拆开的打印零件、装配中的工作台，以及完成装配的机械臂。" loading="lazy" decoding="async"></a>
  <figcaption>原报告图 15 · 印刷第 22 页。从打印件到整臂装配。外壳既要方便制造，也要在装配后保持关节轴线一致。</figcaption>
</figure>

在打印最终零件前，团队用 MATLAB 检查可达工作空间，再用代表性轨迹估算关节力矩。模拟中的搅拌圆只约束位置；实际工具的朝向和腕部限位还要在 MoveIt 和台架上检查。各关节的执行器选型见[硬件与文档索引](../hardware-resources_CN/)。

<figure class="report-figure">
  <a href="../../assets/report/workspace.jpg"><img src="../../assets/report/workspace.jpg" alt="MATLAB 中的机械臂与灶台场景，以及采样得到的末端工作空间点云。" loading="lazy" decoding="async"></a>
  <figcaption>原报告图 16 · 印刷第 23 页。锅的位置和机械臂工作空间放在同一个坐标系中，用于判断设计能否覆盖目标区域。</figcaption>
</figure>

## 腕端工具和升降台

工具架提供可拆卸厨具的定位和停放位置。团队验证了手动换具和工具架可达性。升降台由两根丝杠驱动；分体试验中运动正常，整机安装后出现卡滞，调试由此转向两侧对中和装配公差。这两个子系统保留在五轴课设记录中。

<figure class="report-figure">
  <a href="../../assets/report/tool-rack.jpg"><img src="../../assets/report/tool-rack.jpg" alt="实物工具架上的三组末端工具和接口。" loading="lazy" decoding="async"></a>
  <figcaption>原报告图 27 · 印刷第 29 页。工具架实物。此处验证了接口与可达性，自动换具仍是后续工作。</figcaption>
</figure>
<figure class="report-figure">
  <a href="../../assets/report/lift.jpg"><img src="../../assets/report/lift.jpg" alt="升降台实物及步进电机与丝杠之间的联轴器。" loading="lazy" decoding="async"></a>
  <figcaption>原报告图 28 · 印刷第 30 页。左图是升降机构，右图是联轴器。双侧导向的对中误差在整机负载下变得明显。</figcaption>
</figure>

## 一条轨迹怎样到达电机？
{: #controls}

Ubuntu 22.04 上的控制台或手柄发起任务，MoveIt 2 生成轨迹。轨迹桥按各路点的时间戳发出目标，映射节点转换为电机坐标，再由 CANdle 发到 MAB **MD20**。每个驱动器本地执行位置控制。独立的反馈桥把编码器读数还原成 ROS 关节角。基线软件会在最后一个路点发出后报告动作完成，实测跟踪误差要另行比较。

<figure class="report-figure">
  <a href="../../assets/report/drives.jpg"><img src="../../assets/report/drives.jpg" alt="成组的 MAB 执行器与拆开外壳后的控制板。" loading="lazy" decoding="async"></a>
  <figcaption>原报告图 31 · 印刷第 32 页。同一个执行器里包含电机、行星减速器、编码器和控制板。</figcaption>
</figure>
<figure class="report-figure">
  <a href="../../assets/report/console.jpg"><img src="../../assets/report/console.jpg" alt="操作控制台截图，左侧为操纵与关节界面，中间为状态图及模型，右侧为状态控制。" loading="lazy" decoding="async"></a>
  <figcaption>原报告图 40 · 印刷第 48 页。控制台把状态机、关节状态和操作者指令放在一个界面上。当前接口见控制架构一章。</figcaption>
</figure>

感知组用 RealSense D435i 和 YOLO-World 在相机画面中检测锅具。该学期单独演示了检测；执行搅拌仍使用预设位置。要让下一代机械臂根据视觉移动，还需要相机到机械臂的外参和两者的时间对齐。

<figure class="report-figure">
  <a href="../../assets/report/vision.jpg"><img src="../../assets/report/vision.jpg" alt="深度相机画面中的两只锅被检测框标出。" loading="lazy" decoding="async"></a>
  <figcaption>原报告图 34 · 印刷第 37 页。这是感知子系统的独立输出，图中识别框没有参与当时的运动规划。</figcaption>
</figure>

## 实机验证留下了什么？
{: #results}

| 问题 | 学期末的证据 |
| --- | --- |
| 能否完成连续动作？ | 整机完成了启动与收纳流程，并在空锅中自主执行搅拌。带水或食材时的负载表现尚待测试。 |
| J1 的传动误差有多大？ | 按末端观察粗估，调整同步带张紧前约为 2°，调整后低于 1°。该数值适合说明趋势，报告未用独立量具测量关节精度。 |
| J4 的噪声从哪里来？ | 保持原控制参数，换上一台同型号 MA-p-45-10 后，明显噪声消失，部分姿态仍有轻微振动。报告 §7.1 记录了排查过程。 |
| 哪些结果还需要补测？ | 末端重复定位精度、长时故障率和视觉引导运动。原型还遇到执行器接头接触不良、CANdle 间歇性断连。 |

验收表有 65 项子要求。剔除 4 项附加要求后，61 项中有 **39 项达成、18 项部分达成、4 项未达成**。其中 FR‑7.4 记录了当时未采购实体安全开关；现台架上的实体急停须在新一轮实验前重新确认。下一学期可以从同一条关节轨迹开始，保存目标、实测值、软件版本和装配状态，为六轴改造建立可比较的基线。[实验路线图](../experiment-roadmap_CN/)

**原始报告**　《Remibot: A Compact Kitchen Assistant Robotic Arm Integrated into an Induction Stove》，Group 5。作者为 Yanjun Lai、Rahadyan Muhammad、Katia Schmidlin、Peiyu Wang，指导教师为 Björn-Felix Dettmar。配图均来自该报告；点图可查看大图。

{% include report-reader.html %}
