---
layout: handbook
lang: zh-CN
translation_key: ss26-arm-design
title: 机械臂设计（SS 2026）
nav_title: "机械臂设计"
summary: 夏季学期课程项目中，五轴机械臂是怎样布局、定尺寸并制造出来的：边界条件、构型选择、杆长、执行器、同步带传动、打印结构、归零姿态和 MATLAB 验证。
section: Project
subgroup: archive
math: true
nav_order: 23
permalink: /guides/ss26-arm-design_CN/
---

<ul class="chapter-map">
<li class="cm-source"><strong>来源</strong>课程报告 4.1 节（第 7–25 页）与中期汇报 Part A。<a href="../semester-one_CN/">阅读图文版报告</a></li>
<li class="cm-learn"><strong>范围</strong>只涉及机械臂本体。换刀机构、刀具架和升降柱见完整报告。</li>
<li class="cm-owner"><strong>设计负责人</strong>Peiyu Wang（机械臂结构、驱动、仿真）</li>
<li class="cm-today"><strong>现在</strong>WS 2026/27 的工作仍在这条臂上进行，见<a href="#then-and-now">第 10 节</a>。</li>
</ul>

这条机械臂收纳在 E.G.O. 电磁炉的进风槽里。工作时，工具要够到锅沿，完成搅拌或翻面。收起时，电机、连杆和线束要一起放进 80 mm 宽的槽。杆长和两处同步带的位置都受这两个姿态约束。

## 1. 边界条件
{: #boundary}

| 方面 | 要求 | 采用的几何 |
| --- | --- | --- |
| 任务（FR-1.1, 2.3） | 在灶面上搅拌、翻面；在灶面上方持握工具和炊具 | ∅280 mm 平底锅、∅220 mm 汤锅、∅240 mm 盘子 |
| 可达（FR-3.4） | 从一个中心安装点覆盖整个灶面 | 640 × 340 mm 面板，四个灶区中心位于 (±240, ±88) mm |
| 收纳（FR-5.1, 5.5） | 收起时折进进风口槽内 | 80 × 300 mm 槽 |
{: .notation}

收纳给杆长定了上限，可达性定了下限，两者之间只剩一条很窄的带。三者中收纳最苛刻。

<figure class="tfig narrow ss26-single">
  <a href="{{ '/assets/ss26/arm-stove-slot.jpg' | relative_url }}"><img src="{{ '/assets/ss26/arm-stove-slot.jpg' | relative_url }}" alt="电磁炉俯视图，标出 80 × 300 mm 进风口槽、780 mm 炉宽以及到安装点的距离。" width="663" height="464" loading="lazy" decoding="async"></a>
  <figcaption><b>图 1.</b> 灶具几何与安装点（报告图 2）。进风口槽决定收纳包络，四个灶区决定工作区域。</figcaption>
</figure>

## 2. 运动学构型
{: #configuration}

**串联臂的选择。** SCARA 的竖直轴可以用自锁丝杠承担，前三个关节都不必对抗重力。代价是整个倾覆力矩落在一个回转支承上，对打印结构来说，至少要一对大深沟球轴承加推力轴承，或者超出预算的交叉滚子轴承。串联臂主要把载荷以弯矩形式沿连杆传递，更适合打印件。

**五轴构型。** 从 6R 臂出发，去掉了腕部偏摆（yaw）：

1. *功能。* 搅拌需要平面位置、高度、工具俯仰和滚转；翻面靠滚转甩动加俯仰铲起。两者都用不到偏摆，而工具竖直搅拌时偏摆本身就是退化的。
2. *收纳。* 第六个执行器会在末端增加一整段模块长度，恰好挤占快换接口需要的轴向余量，为了一个用不到的自由度破坏收纳要求。
3. *预算。* 少一个执行器，就能把钱留给其他子系统。

选择"6R 减一"保留了升级路径：把最后两轴换成三轴手腕，就成了通用六轴机械臂，这也是 WS 2026/27 的计划。少一个轴在 IK 上意味着什么，见[逆运动学第 2 节](../inverse-kinematics_CN/#counting)。

关节依次为 J1 基座偏航、J2 肩部俯仰、J3 肘部俯仰、J4 腕部俯仰、J5 腕部滚转；J2–J4 互相平行。设计模型采用标准 DH 参数：

| i | 关节 | $$d_i$$ (mm) | $$a_i$$ (mm) | $$\alpha_i$$ | 设计限位 |
| --- | --- | --- | --- | --- | --- |
| 1 | J1 基座偏航 | 0 | 0 | +90° | 0° … 330° |
| 2 | J2 肩部俯仰 | 0 | 235 ($$L_2$$) | 0° | 30° … 165° |
| 3 | J3 肘部俯仰 | 0 | 170 ($$L_3$$) | 0° | −165° … 0° |
| 4 | J4 腕部俯仰 | 0 | 75 ($$L_t$$) | +90° | −170° … 170° |
| 5 | J5 腕部滚转 | 0 | 0 | 0° | −60° … 270° |
{: .notation}

肩部中心距台面 36 mm，腕部前伸 $$L_t$$ 包含了工具接口。之后从 CAD 导出的 URDF 采用了不同的坐标系和零位（大臂 0.240 m、前臂 0.180 m、link5 原点在 J4 之后 0.035 m、零位为折叠姿态）；手册中的教程使用 URDF 的数值。

<figure class="tfig narrow ss26-single">
  <a href="{{ '/assets/ss26/arm-joint-frames.jpg' | relative_url }}"><img src="{{ '/assets/ss26/arm-joint-frames.jpg' | relative_url }}" alt="机械臂渲染图，用不同颜色标出 J1 到 J5 五个关节轴。" width="1151" height="1008" loading="lazy" decoding="async"></a>
  <figcaption><b>图 2.</b> 五个关节轴。J1 改变机械臂在灶台上的方位，J2–J4 决定伸展距离、高度和工具俯仰，J5 使工具滚转（报告图 3）。</figcaption>
</figure>

## 3. 由一串约束确定杆长
{: #links}

杆长不是优化算法的输出，而是依次施加五条约束的结果：

1. **收纳姿态必须比槽短。** "大臂后仰平放、前臂折叠贴在大臂上、手腕放平"的水平投影必须小于 300 mm，而 J1 自身的回转体积至少再占 45 mm。这是上限。
2. **腕部和工具段占用了前臂的余量**，所以前臂要比大臂略短。
3. **伸直的手臂必须够到灶面最远的角。** 这是下限。
4. **在这个范围内，大臂刚好够长，前臂在约束 2 允许的范围内尽量长。** 其他分配方式都会在某一侧浪费空间。
5. **收纳时大臂的后仰角决定了它的长度**；角度越陡，需要的槽越深。

由此得到 $$L_2 = 235$$ mm、$$L_3 = 170$$ mm、$$L_t = 75$$ mm，并做了如下核验：

- **收纳**（$$\mathbf q = (0°, 165°, -150°, -25°, 0°)$$）：水平跨度 238 mm，加上 J1 体积为 283 mm，距 300 mm 槽长还有 17 mm 余量；最高点距台面 141 mm。
- **可达：** $$L_2 + L_3 + L_t = 480$$ mm。灶面半对角线 362 mm（余量 118 mm）；平底锅位于 (240, 88) mm，其远端锅沿距基座 396 mm（余量 84 mm）。

<figure class="tfig ss26-single">
  <a href="{{ '/assets/ss26/arm-stowed-extended.jpg' | relative_url }}"><img src="{{ '/assets/ss26/arm-stowed-extended.jpg' | relative_url }}" alt="收纳状态机械臂的工程图，总长 291.22 mm、高 219.5 mm、宽 79.5 mm，旁边是端视图。" width="1284" height="744" loading="lazy" decoding="async"></a>
  <figcaption><b>图 3.</b> 折叠后的机械臂宽 79.5 mm，设计槽宽 80 mm。两者相差 0.5 mm，未计入相机（报告图 4）。</figcaption>
</figure>

模型把基座放在灶面中心，而实际安装点偏向后方。对偏移量 $$\delta$$ 做了敏感性分析，在工作高度处可用的水平伸展为 $$\sqrt{480^2 - (z-36)^2}$$。结果表明，起约束作用的是平底锅远端锅沿；在搅拌高度 $$z = 160$$ mm 下，偏移不超过约 130 mm 时结论仍然成立：

| 偏移 δ (mm) | 到灶角 | 到锅沿 | z = 160 时余量 | z = 0 时余量 |
| --- | --- | --- | --- | --- |
| 0 | 362 | 396 | +68 | +83 |
| 50 | 388 | 417 | +47 | +62 |
| 100 | 419 | 445 | +19 | +34 |
| 150 | 453 | 478 | −14 | +1 |
{: .notation}

机械臂本身能放进槽里。但收纳要求 FR-5.5 最终没有达成：原定的 RealSense D405（宽 42 mm）因预算原因换成了 D435，而 D435 本身就比 80 mm 宽。

## 4. 执行器
{: #actuators}

由于研究所与 MAB Robotics 的合作关系，选型限定在 MAB 的产品目录内，进一步限定在 MA-p 行星系列：

| | MA-p-40-10 | MA-p-45-10 | MA-p-45-36 |
| --- | --- | --- | --- |
| 减速比 | 10:1 | 10:1 | 36:1 |
| 质量 | 0.17 kg | 0.25 kg | 0.34 kg |
| 尺寸 | ∅53 × 35.9 mm | ∅53 × 41.9 mm | ∅55 × 54.4 mm |
| 额定 / 峰值力矩 | 1.3 / 4.1 N·m | 2.5 / 7 N·m | 8 / 24 N·m |
| 48 V 下最高输出转速 | 700 rpm | 300 rpm | 80 rpm |
| 共同参数 | 12–48 V，回差 0.3°，电机侧 14 位绝对编码器，MD 驱动器，CAN-FD | | |
{: .notation}

<figure class="tfig ss26-plate">
  <div class="ss26-panels cols-3">
    <a class="ss26-panel" href="{{ '/assets/ss26/arm-actuators-45-36.webp' | relative_url }}">
      <img src="{{ '/assets/ss26/arm-actuators-45-36.webp' | relative_url }}" alt="MA-p-45-36" width="453" height="337" loading="lazy" decoding="async">
      <span>(a) MA-p-45-36</span>
    </a>
    <a class="ss26-panel" href="{{ '/assets/ss26/arm-actuators-45-10.webp' | relative_url }}">
      <img src="{{ '/assets/ss26/arm-actuators-45-10.webp' | relative_url }}" alt="MA-p-45-10" width="441" height="378" loading="lazy" decoding="async">
      <span>(b) MA-p-45-10</span>
    </a>
    <a class="ss26-panel" href="{{ '/assets/ss26/arm-actuators-40-10.webp' | relative_url }}">
      <img src="{{ '/assets/ss26/arm-actuators-40-10.webp' | relative_url }}" alt="MA-p-40-10" width="453" height="401" loading="lazy" decoding="async">
      <span>(c) MA-p-40-10</span>
    </a>
  </div>
  <figcaption><b>图 4.</b> 机械臂上的三款执行器。J1–J3 用 36:1 的型号，J4 和 J5 分别用两款较小的 10:1 型号（报告图 6）。</figcaption>
</figure>

J2 和 J3 持续对抗重力，选 45-36；J4 工况较轻（45-10）；J5 滚转不承受重力（40-10）。之后有两个保守的决定：逆动力学允许 J3 用 45-10，但实验室电源可能只有 24 V、厂商数据也可能偏乐观，所以保留 45-36；J1 升级为 45-36，因为没有腕部偏摆，所有平面定位都靠 J1，它加减速频繁。执行器总质量 $$3\times0.34 + 0.25 + 0.17 = 1.44$$ kg。另外买了一个备用 45-10，作为 J5 的升级路径；后来它被用来替换了一个有故障的 J4。

**只有一个编码器，在电机侧。** "绝对"只针对电机转一圈而言。经过 36:1 减速后，关节位置只在 10° 范围内无歧义（10:1 为 36°），所以每次断电都会丢失关节位置。这个电气事实变成了机械要求：一个可重复的、由重力定义的归零姿态（第 8 节）。这也意味着重复精度受限于 0.3° 回差，在 36:1 的单元上约为关节侧编码器分辨率的 490 倍，而不是受限于编码器。

**反向约束。** 电机本体占据了 80 mm 槽宽的大部分，每侧只剩约 20 mm。"电机在一侧、连杆在另一侧"的非对称布局不可行，机械臂采用镜像对称结构，这样每个电机输出的另一侧都可以再加一个轴承。

## 5. J1 和 J4 的同步带传动
{: #belts}

**J1：用同步带换来中空走线通道。** 直驱电机没有中空轴，跨越 J1 的线缆只能绕着关节盘绕。把电机偏置、用同步带驱动偏航轴，就能在带轮中心开出 ∅16 mm 的通道，同时降低叠层高度。1:1 的传动比使关节角与电机角之间无需换算。

**J4：用同步带降低末端惯量。** J4 电机放在前臂近端，经同步带驱动手腕，于是悬在远端的质量更少，J2/J3 感受到的折算惯量更小。

| | J1 | J4 |
| --- | --- | --- |
| 带型 | HTD-5M，9 mm | HTD-3M，9 mm |
| 原因 | 功率较大 | 功率较小 |
| 张紧 | 打印的齿形惰轮从内侧张紧（外侧没有空间） | 平惰轮压在带背 |
| 中心距 | 95 mm，由两个惰轮决定 | — |
{: .notation}

GT2 被排除，因为它齿形细，过载时容易跳齿。只有电机侧编码器时，跳一个齿就会悄无声息地破坏关节与编码器的对应关系；所以传动按"避免打滑"来选型，而不是按"节省体积"。

<figure class="tfig ss26-plate">
  <div class="ss26-panels cols-3">
    <a class="ss26-panel" href="{{ '/assets/ss26/arm-j4-belt-arrangement.webp' | relative_url }}">
      <img src="{{ '/assets/ss26/arm-j4-belt-arrangement.webp' | relative_url }}" alt="前臂内的布置" width="953" height="702" loading="lazy" decoding="async">
      <span>(a) 前臂内的布置</span>
    </a>
    <a class="ss26-panel" href="{{ '/assets/ss26/arm-j4-belt-section.webp' | relative_url }}">
      <img src="{{ '/assets/ss26/arm-j4-belt-section.webp' | relative_url }}" alt="传动剖面" width="860" height="451" loading="lazy" decoding="async">
      <span>(b) 传动剖面</span>
    </a>
    <a class="ss26-panel" href="{{ '/assets/ss26/arm-j4-belt-side.webp' | relative_url }}">
      <img src="{{ '/assets/ss26/arm-j4-belt-side.webp' | relative_url }}" alt="同步带与张紧轮" width="879" height="546" loading="lazy" decoding="async">
      <span>(c) 同步带与张紧轮</span>
    </a>
  </div>
  <figcaption><b>图 5.</b> J4 腕部俯仰。同步带把驱动位置移到靠近肘部的一端，减轻腕端负担（报告图 7）。</figcaption>
</figure>

<figure class="tfig ss26-plate">
  <div class="ss26-panels cols-2">
    <a class="ss26-panel" href="{{ '/assets/ss26/arm-j1-belt-section.webp' | relative_url }}">
      <img src="{{ '/assets/ss26/arm-j1-belt-section.webp' | relative_url }}" alt="偏置电机与轴承座" width="1233" height="684" loading="lazy" decoding="async">
      <span>(a) 偏置电机与轴承座</span>
    </a>
    <a class="ss26-panel" href="{{ '/assets/ss26/arm-j1-belt-underside.webp' | relative_url }}">
      <img src="{{ '/assets/ss26/arm-j1-belt-underside.webp' | relative_url }}" alt="从底部看带轮和张紧轮" width="1105" height="541" loading="lazy" decoding="async">
      <span>(b) 从底部看带轮和张紧轮</span>
    </a>
  </div>
  <figcaption><b>图 6.</b> J1 基座偏航。电机偏离关节轴线后，输出带轮中心留出直径 16 mm 的通孔，线束从这里穿过（报告图 8）。</figcaption>
</figure>

课程结束时尚未验证：同步带的弹性是否会把控制带宽降到需要考虑的程度。J1 实测的定位误差说明，同步带主导了它的精度：张紧不当时约 2°，重新张紧后小于 1°（由工具位置估计，并非仪器测量）。

## 6. 打印结构
{: #structure}

**轴承。** 完全伸展时，整条臂的重量以倾覆力矩形式作用在 J1 上。没有用回转支承，而是把两个标准轴承在轴向上分开布置：

| 位置 | 轴承 | 承担 |
| --- | --- | --- |
| J1 | 6808ZZ 深沟球轴承，∅40 × 52 × 7 | 径向载荷、回转同心度 |
| J1 | AXK5070 推力滚针保持架，∅50 × 70 × 4，直接以打印面为滚道 | 轴向载荷；与 6808 一起承担倾覆力矩 |
| J2 / J3 输出轴另一侧 | 6704 深沟球轴承，∅20 × 27 × 4 | 输出轴的第二个支点 |
{: .notation}

**只在打印做不到的地方用金属。** 另一侧的轴承座需要打印件无法提供的孔精度和局部刚度，所以由两根 CNC 加工的 6061 法兰轴来承载，轻压配合装入，并用六颗 M2 × 6 沉头螺钉固定。打印件上的螺钉载荷由热熔螺母承担。

<figure class="tfig ss26-single">
  <a href="{{ '/assets/ss26/arm-metal-inserts.jpg' | relative_url }}"><img src="{{ '/assets/ss26/arm-metal-inserts.jpg' | relative_url }}" alt="手持的机加工铝法兰轴放在打印连杆旁，以及打印件中的黄铜热熔螺母。" width="1296" height="480" loading="lazy" decoding="async"></a>
  <figcaption><b>图 7.</b> (a) CNC 加工的 6061 法兰轴，(b) 打印件中的热熔螺母（报告图 5）。</figcaption>
</figure>

**为打印而拆分零件。** 当精度关键的孔分布在互相垂直的面上时，一个打印方向无法同时兼顾。Link 1 被拆成底板和两块侧板，每块都让孔平躺在打印平台上。三块零件由电机法兰的孔位定位，最精确的外购件就是装配基准，不需要定位销。

<figure class="tfig ss26-plate">
  <div class="ss26-panels cols-2">
    <a class="ss26-panel" href="{{ '/assets/ss26/arm-part-split-cad.webp' | relative_url }}">
      <img src="{{ '/assets/ss26/arm-part-split-cad.webp' | relative_url }}" alt="Link 1 的 CAD 模型" width="1092" height="906" loading="lazy" decoding="async">
      <span>(a) Link 1 的 CAD 模型</span>
    </a>
    <a class="ss26-panel" href="{{ '/assets/ss26/arm-part-split-orientation.webp' | relative_url }}">
      <img src="{{ '/assets/ss26/arm-part-split-orientation.webp' | relative_url }}" alt="打印摆放方向" width="1258" height="706" loading="lazy" decoding="async">
      <span>(b) 打印摆放方向</span>
    </a>
    <a class="ss26-panel" href="{{ '/assets/ss26/arm-part-split-assembled.webp' | relative_url }}">
      <img src="{{ '/assets/ss26/arm-part-split-assembled.webp' | relative_url }}" alt="装配后的 Link 1" width="1706" height="1279" loading="lazy" decoding="async">
      <span>(c) 装配后的 Link 1</span>
    </a>
    <a class="ss26-panel" href="{{ '/assets/ss26/arm-part-split-printed-links.webp' | relative_url }}">
      <img src="{{ '/assets/ss26/arm-part-split-printed-links.webp' | relative_url }}" alt="其余打印连杆" width="1706" height="1279" loading="lazy" decoding="async">
      <span>(d) 其余打印连杆</span>
    </a>
  </div>
  <figcaption><b>图 8.</b> Link 1 分成一块底板和两块侧板，各侧板的轴承孔都能平放打印。下排分别是装配后的关节座和其他打印连杆（报告图 9）。</figcaption>
</figure>

**弯折连杆，为折叠留出空间。** 运动学杆长是轴心到轴心的直线，但两根连杆都在肘部附近弯折。如果是直杆，在折到收纳姿态需要的 −165° 之前，它们早就在 J3 处相撞了。腾出的空间还用来安放 J3 电机以及 J4 电机和带轮，让它们靠近各自的轴线。

<figure class="tfig narrow ss26-single">
  <a href="{{ '/assets/ss26/arm-link-geometry.jpg' | relative_url }}"><img src="{{ '/assets/ss26/arm-link-geometry.jpg' | relative_url }}" alt="机械臂侧视图，标出轴心之间的直线以及大臂和前臂的弯折外形。" width="886" height="600" loading="lazy" decoding="async"></a>
  <figcaption><b>图 9.</b> 连杆实际外形与运动学轴线的对比（报告图 10）。</figcaption>
</figure>

**一个 TPU 件，三种功能。** 大臂上 5 mm 厚的 TPU 层：(1) 每次断电时前臂落到大臂上，它起缓冲作用，保护零位基准不被磨损；(2) 是这条臂唯一的被动碰撞防护；(3) 盖住走线槽并压住线缆，不需要扎带。线束从 J1 的 ∅16 mm 通道进入这条槽，再通往远端关节，全程没有任何盘绕段。

<figure class="tfig ss26-single">
  <a href="{{ '/assets/ss26/arm-cable-tpu.jpg' | relative_url }}"><img src="{{ '/assets/ss26/arm-cable-tpu.jpg' | relative_url }}" alt="用箭头画出的线缆在臂内的走向，以及正在打印的白色 TPU 件。" width="1556" height="574" loading="lazy" decoding="async"></a>
  <figcaption><b>图 10.</b> (a) 臂内走线路径，(b) 打印 TPU 层（报告图 11）。</figcaption>
</figure>

## 7. 材料与打印参数
{: #materials}

在这个尺度上，连杆很少接近破坏载荷，关键是在靠近发热电机的位置长期承受静载时的刚度。主体结构和靠近电机的零件用 PETG（耐热更好），没有热问题的地方用 PLA（更硬），缓冲层用 TPU。PC 和 ABS 需要封闭的加热腔体，而开放式的 Bambu Lab A1 不具备这个条件。

结构件统一用 5 层壁、25 % 填充：外壳承担弯曲，填充支撑外壳。另外加了桁架式镂空，但要说明一点：在低填充的打印件内部，CAD 里挖的空腔本来就没多少材料，还会多出周边壁，所以实际节省比体积差小。壁厚/填充的选择和镂空都没有做试样对比，零件也没有称重。

<figure class="tfig ss26-single">
  <a href="{{ '/assets/ss26/arm-materials.webp' | relative_url }}"><img src="{{ '/assets/ss26/arm-materials.webp' | relative_url }}" alt="PC、PLA、PETG、ABS、PA11、TPU 的弯曲模量与热变形温度散点图。" width="1438" height="1047" loading="lazy" decoding="async"></a>
  <figcaption><b>图 11.</b> 候选耗材的刚度与热变形温度（报告图 12）。</figcaption>
</figure>

<figure class="tfig ss26-single">
  <a href="{{ '/assets/ss26/arm-lightweight.jpg' | relative_url }}"><img src="{{ '/assets/ss26/arm-lightweight.jpg' | relative_url }}" alt="带桁架式镂空的连杆，以及切片软件中五层壁、稀疏填充的视图。" width="1430" height="574" loading="lazy" decoding="async"></a>
  <figcaption><b>图 12.</b> (a) 桁架式镂空，(b) 切片软件中的五层壁与 25 % 填充（报告图 13）。</figcaption>
</figure>

## 8. 由重力定义的归零姿态
{: #homing}

断电会丢失关节位置（第 4 节），所以机械臂必须能自己找到零位。断电后它会落入唯一的姿态：前臂搭在大臂上，大臂搭在 J1 电机盖上，而电机盖上的配合结构同时锁住 J1 的转动。把 J2 稍微抬起就能脱开。

| 关节 | 零位来源 | 状态 |
| --- | --- | --- |
| J1 | 大臂落入电机盖上的配合结构 | 稳定 |
| J2 | 重力，大臂搭在电机盖上 | 稳定 |
| J3 | 重力，前臂搭在大臂上 | 稳定 |
| J4 | 限位挡块，设计得太短 | 装上工具和相机后会被抬起；需人工检查并扶正 |
| J5 | 无（轴线与重力无关） | 关机前按流程转回零位 |
{: .notation}

软件侧只有一步：开机时把当前姿态写为零位。所以零位的精度完全取决于机械落位的一致性，软件无法发现错误的零位。课程测试期间没有发生丢位，也没有观察到同步带打滑。

<figure class="tfig ss26-single">
  <a href="{{ '/assets/ss26/arm-homing.jpg' | relative_url }}"><img src="{{ '/assets/ss26/arm-homing.jpg' | relative_url }}" alt="J1 电机盖上配合结构的特写，以及处于折叠归零姿态的机械臂。" width="1556" height="574" loading="lazy" decoding="async"></a>
  <figcaption><b>图 13.</b> (a) 电机盖上的配合结构，(b) 完整的归零姿态（报告图 14）。</figcaption>
</figure>

## 9. MATLAB 验证
{: #verification}

在制造之前，用 Peter Corke 的 Robotics Toolbox 建了两个模型来检查设计。

**运动学与工作空间。** 按 DH 表建立 5 自由度 `SerialLink`，与灶面、平底锅、汤锅、盘子、后墙和刀具架画在同一场景中。在汤锅上方 160 mm 处、半径 50 mm 的搅拌圆用只约束位置的 IK（掩码 `[1 1 1 0 0 0]`）求解，没有碰到限位或奇异。工作空间点云由 15 000 个随机关节样本经 18 mm 体素抽稀得到，因为直接在关节空间采样会让中心过密、边缘显得稀疏。

<figure class="tfig ss26-plate">
  <div class="ss26-panels cols-2">
    <a class="ss26-panel" href="{{ '/assets/ss26/arm-matlab-workspace-model.webp' | relative_url }}">
      <img src="{{ '/assets/ss26/arm-matlab-workspace-model.webp' | relative_url }}" alt="机械臂与灶具模型" width="1654" height="1139" loading="lazy" decoding="async">
      <span>(a) 机械臂与灶具模型</span>
    </a>
    <a class="ss26-panel" href="{{ '/assets/ss26/arm-matlab-workspace-reach.webp' | relative_url }}">
      <img src="{{ '/assets/ss26/arm-matlab-workspace-reach.webp' | relative_url }}" alt="采样得到的工作空间" width="1172" height="730" loading="lazy" decoding="async">
      <span>(b) 采样得到的工作空间</span>
    </a>
  </div>
  <figcaption><b>图 14.</b> 两图使用同一灶台模型。点云表示采样得到的工具位置，可与各灶区的位置对照（报告图 16）。</figcaption>
</figure>

**逆动力学。** 连杆用长方体、圆柱、细杆和圆盘（0.3 kg 的牛排负载）近似，每个电机计入它所安装的连杆。模型总质量 2.79 kg，这是有意偏重的估计（等效密度接近实心 ABS，而零件只有 25 % 填充）。用五次多项式插值的循环 home → 取盘 → home → 放到锅上 → J5 翻转 180° → 翻回 → home，把 J2/J3 的重力峰值和 J5 的滚转冲击放在同一条轨迹上。所有关节都在执行器力矩范围内。

<figure class="tfig ss26-plate">
  <div class="ss26-panels cols-2">
    <a class="ss26-panel" href="{{ '/assets/ss26/arm-inverse-dynamics-path.webp' | relative_url }}">
      <img src="{{ '/assets/ss26/arm-inverse-dynamics-path.webp' | relative_url }}" alt="验证轨迹" width="1075" height="961" loading="lazy" decoding="async">
      <span>(a) 验证轨迹</span>
    </a>
    <a class="ss26-panel" href="{{ '/assets/ss26/arm-inverse-dynamics-traces.webp' | relative_url }}">
      <img src="{{ '/assets/ss26/arm-inverse-dynamics-traces.webp' | relative_url }}" alt="关节位置、速度和力矩" width="1114" height="929" loading="lazy" decoding="async">
      <span>(b) 关节位置、速度和力矩</span>
    </a>
  </div>
  <figcaption><b>图 15.</b> 取放与翻转轨迹，以及各关节的响应。J5 的最高转速需求出现在短时间翻转阶段（报告图 17）。</figcaption>
</figure>

读这个结果时要注意模型的简化。摩擦、转子惯量设为零，减速比设为 1，因为当时没有可靠数据，而且慢速循环以重力为主。真正的问题是速度：0.1 s 的翻转需要 J5 达到 562 rpm，是 48 V 空载极限的 80 %，而实际使用的 24 V 下只有约 350 rpm，需求达到 161 %。翻转必须重新规划为约 0.3 s。

| 关节 | 峰值转速 | 48 V 上限 | 占用 | 24 V 上限 | 占用 |
| --- | --- | --- | --- | --- | --- |
| J1 | 11.3 rpm | 80 rpm | 14 % | 40 rpm | 28 % |
| J2 | 6.4 rpm | 80 rpm | 8 % | 40 rpm | 16 % |
| J3 | 3.2 rpm | 80 rpm | 4 % | 40 rpm | 8 % |
| J4 | 0.5 rpm | 300 rpm | 0 % | 150 rpm | 0 % |
| J5（翻转） | 562 rpm | 700 rpm | 80 % | 350 rpm | 161 % |
{: .notation}

<figure class="tfig ss26-single">
  <a href="{{ '/assets/ss26/arm-assembly.jpg' | relative_url }}"><img src="{{ '/assets/ss26/arm-assembly.jpg' | relative_url }}" alt="桌上摆开的黑色打印件、在工作台上装配的机械臂和工具螺钉，以及立在底座上的完整机械臂。" width="2328" height="574" loading="lazy" decoding="async"></a>
  <figcaption><b>图 16.</b> 从打印件到装配完成的机械臂（报告图 15）。</figcaption>
</figure>

## 10. 当时与现在
{: #then-and-now}

这个设计是一个有依据的构型，而不是最优解：没有以可操作度或刚度为目标做过优化，84–118 mm 的可达余量就是将来改版时可以换取更小收纳包络的空间。课程结束时留下的问题，以及之后的进展：

| SS 2026 结束时 | WS 2026/27 的状态 |
| --- | --- |
| 逆动力学中省略了摩擦；实机关节出现静摩擦 | 用恒速扫描辨识出库仑摩擦：J1 0.51、J2 0.91、J3 0.41、J4 0.08 N·m（[重力与摩擦补偿](../gravity-friction_CN/#identification)） |
| 重力由驱动器积分项承担 | 阻抗模式下基于模型的重力前馈；URDF 需要在前臂上额外加 0.4 kg（[报告](../gravity-report_CN/)） |
| 同步带的带宽代价未测量 | 仍未解决 |
| J4 限位挡块太短；J5 零位靠流程 | 仍未解决；将在六轴改版中修正 |
| D435 相机宽度导致无法收纳 | 已决定从软件栈中移除升降柱与收纳（2026 年 11 月） |
| 设计为五轴 | 计划改为六轴；五轴在 IK 上的后果见[逆运动学](../inverse-kinematics_CN/#counting) |
