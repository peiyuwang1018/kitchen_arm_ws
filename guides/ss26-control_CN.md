---
layout: handbook
lang: zh-CN
translation_key: ss26-control
title: 控制系统（SS 2026）
nav_title: "控制系统"
summary: 夏季学期课程结束时驱动机械臂的软件：五层架构、从 MoveIt 到 CAN 的执行链、三层状态机、安全机制，以及在真实硬件上调试得到的经验。
section: Project
subgroup: archive
nav_order: 24
permalink: /guides/ss26-control_CN/
---

<ul class="chapter-map">
<li class="cm-source"><strong>来源</strong>课程报告 6.2 与 7.1 节（第 37–54 页）；终期汇报 3.2.1 节与技术挑战部分。<a href="../semester-one_CN/">阅读图文版报告</a></li>
<li class="cm-code"><strong>仓库状态</strong>Ubuntu 22.04 上的 ROS 2 Humble，SS 2026 结束时的 <code>kitchen_arm_ws</code>（现名 <code>remibot</code>）</li>
<li class="cm-owner"><strong>负责人</strong>Peiyu Wang（控制软件、操作控制台、上机调试）</li>
<li class="cm-today"><strong>现在</strong>之后的变化见<a href="#then-and-now">第 8 节</a>；当前架构见<a href="../control-architecture_CN/">控制架构</a>。</li>
</ul>

课程演示中，操作员在手柄的自动模式下启动搅拌。机械臂先移到空锅上方，再沿圆形轨迹运动。下面两段录像分别是规划画面和台架实录。

<figure class="tfig ss26-plate">
  <div class="ss26-panels cols-2">
    <div class="ss26-clip">
      <video controls="controls" playsinline="playsinline" preload="none" width="478" height="470" aria-label="RViz 中的规划轨迹" poster="{{ '/assets/ss26/ctl-stirring-rviz.jpg' | relative_url }}">
        <source src="{{ '/assets/ss26/ctl-stirring-rviz.mp4' | relative_url }}" type="video/mp4">
        <a href="{{ '/assets/ss26/ctl-stirring-rviz.mp4' | relative_url }}">RViz 中的规划轨迹</a>
      </video>
      <span>RViz 中的规划轨迹</span>
    </div>
    <div class="ss26-clip">
      <video controls="controls" playsinline="playsinline" preload="none" width="800" height="450" aria-label="台架上的机械臂" poster="{{ '/assets/ss26/ctl-stirring-bench.jpg' | relative_url }}">
        <source src="{{ '/assets/ss26/ctl-stirring-bench.mp4' | relative_url }}" type="video/mp4">
        <a href="{{ '/assets/ss26/ctl-stirring-bench.mp4' | relative_url }}">台架上的机械臂</a>
      </video>
      <span>台架上的机械臂</span>
    </div>
  </div>
  <figcaption><b>图 1.</b> 搅拌演示。终期汇报第 15 页分别记录了规划画面和台架动作。<a href="{{ '/assets/ss26/ctl-slide15-nodes.png' | relative_url }}">查看同页的节点图</a>。</figcaption>
</figure>

## 1. 五层架构
{: #layers}

| 层 | 职责 | 组成 |
| --- | --- | --- |
| L1 | 操作界面 | 带电机调参面板的 Qt 操作控制台；PS4 风格手柄，上升沿检测，3 s 心跳超时 |
| L2 | 状态与安全编排 | 系统状态管理器（三层状态机）；安全监督（急停、请求去抖） |
| L3 | 运动规划 | MoveIt 2 + pick_ik、避碰规划、笛卡尔路径；姿态库 `poses.yaml` |
| L4 | 控制与硬件抽象 | 关节映射器；轨迹桥（`FollowJointTrajectory` 服务端）；升降驱动（Arduino 串口） |
| L5 | 硬件 | 经 candle_ros2 连接的五个 CAN 执行器；带步进电机和限位开关归零的升降柱 |
{: .notation}

状态管理器发起任务，MoveIt 规划轨迹。轨迹桥按时间发送路点，映射节点把关节角换成驱动器指令。

<figure class="tfig ss26-single ss26-flow">
  <a href="{{ '/assets/ss26/position-path-zh.svg' | relative_url }}"><img src="{{ '/assets/ss26/position-path-zh.svg' | relative_url }}" width="520" height="435" alt="左侧从轨迹桥和关节映射节点向驱动器发送目标，右侧经反馈桥向 MoveIt 和状态管理器返回实测关节角。" decoding="async"></a>
  <figcaption><b>图 2.</b> <a href="https://github.com/peiyuwang1018/remibot/blob/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5/scripts/trajectory_bridge.py">课程归档版本</a>的位置控制链。终期汇报第 14 页把指令话题标为 <code>/joint_states</code>。归档代码按路点时间向 <code>/arm/joint_targets</code> 发布目标。<a href="{{ '/assets/ss26/ctl-slide14-original.png' | relative_url }}">查看汇报原图</a>。</figcaption>
</figure>

## 2. 从 CAD 到规划模型
{: #model}

规划模型是从 CAD 导出的，而不是手写的。先把每根连杆简化为保留关节轴和外包络、去掉紧固件、内部特征和同步带的简单实体，这样每次碰撞查询都很便宜。Fusion 的 URDF 导出插件有兼容性问题，所以改用 SolidWorks 的 SW2URDF 生成 URDF 和网格。轴向、限位和坐标系都对照 DH 表检查过，再交给 MoveIt Setup Assistant。

<figure class="tfig ss26-plate">
  <div class="ss26-panels cols-3">
    <a class="ss26-panel" href="{{ '/assets/ss26/ctl-urdf-pipeline-cad.webp' | relative_url }}">
      <img src="{{ '/assets/ss26/ctl-urdf-pipeline-cad.webp' | relative_url }}" alt="简化的 CAD 模型" width="687" height="564" loading="lazy" decoding="async">
      <span>(a) 简化的 CAD 模型</span>
    </a>
    <a class="ss26-panel" href="{{ '/assets/ss26/ctl-urdf-pipeline-urdf.webp' | relative_url }}">
      <img src="{{ '/assets/ss26/ctl-urdf-pipeline-urdf.webp' | relative_url }}" alt="在 URDF 查看器中检查关节坐标系" width="1510" height="1051" loading="lazy" decoding="async">
      <span>(b) 在 URDF 查看器中检查关节坐标系</span>
    </a>
    <a class="ss26-panel" href="{{ '/assets/ss26/ctl-urdf-pipeline-moveit.webp' | relative_url }}">
      <img src="{{ '/assets/ss26/ctl-urdf-pipeline-moveit.webp' | relative_url }}" alt="MoveIt 规划场景" width="1620" height="1030" loading="lazy" decoding="async">
      <span>(c) MoveIt 规划场景</span>
    </a>
  </div>
  <figcaption><b>图 3.</b> 从 CAD 到碰撞检查。简化模型保留关节轴线和外轮廓，最后放入灶台场景做规划（报告图 36）。</figcaption>
</figure>

<figure class="tfig narrow ss26-single">
  <a href="{{ '/assets/ss26/ctl-rviz-plan.jpg' | relative_url }}"><img src="{{ '/assets/ss26/ctl-rviz-plan.jpg' | relative_url }}" alt="RViz 中规划好的机械臂运动，以一串彩色姿态显示，旁边是汤锅、平底锅和后墙。" width="852" height="679" loading="lazy" decoding="async"></a>
  <figcaption><b>图 4.</b> RViz 中的避碰规划，轨迹扫掠体积与简化碰撞体同时显示（报告图 37）。</figcaption>
</figure>

## 3. 执行链
{: #execution}

图 2 给出了指令和反馈两条路径。轨迹桥的 ROS action 名为 `/arm_controller/follow_joint_trajectory`。

**轨迹桥的接口。** 实机使用自定义的 `trajectory_bridge.py` 提供标准 `FollowJointTrajectory` action。MoveIt、手柄节点和状态管理器都可以通过这个接口发送轨迹。

**整体预检查。** 目标到达时，逐个检查每个关节每个路点的限位；只要有一处越界，整个目标就被拒绝。如果执行到越界点再中止，机械臂会停在一个没有规划过的中间姿态，无法保证能安全退回；拒绝则让它留在原处。

**按时间驱动的开环执行。** 轨迹桥以 50 Hz 检查时间和取消请求。到达路点的 `time_from_start` 时，直接发送该点。位置、速度和电流环在 MD20 驱动器内闭合。轨迹桥发完最后一个路点就报告成功，是否到位需要另查编码器反馈。

**全有或全无的反馈。** 反馈桥以 20 Hz 发布 `/joint_states`，但只要有一个关节缺失或超过 0.5 s 未更新，就丢弃整帧。没有数据比部分过时的数据好，后者会让 MoveIt 从错误的起始状态规划。

**关节映射与零位。** 映射集中在一个配置文件里；指令与反馈方向互为精确逆运算，并由单元测试锁定：

| 关节 | CAN ID | 传动比 | 方向 |
| --- | --- | --- | --- |
| joint1 | 11 | 1.0 | +1 |
| joint2 | 12 | 1.0 | +1 |
| joint3 | 13 | 1.0 | +1 |
| joint4 | 14 | 1.5 | −1 |
| joint5 | 15 | 1.0 | +1 |
{: .notation}

J4 同步带的大带轮在电机侧，所以是 1.5 倍增速，可用峰值力矩约为 7/1.5 ≈ 4.7 N·m。软件中没有零位偏置：操作员把机械臂放到 URDF 零位，初始化节点观察 5 s（每 0.5 s 采样一次），任一关节移动超过 0.01 rad 就拒绝归零；确认静止后调用驱动器的归零服务，并在锁存话题上广播就绪。这是[由重力定义的归零姿态](../ss26-arm-design_CN/#homing)在软件侧的对应部分。

## 4. 三层状态机
{: #state-machine}

| 层 | 内容 |
| --- | --- |
| 第 2 层 | 系统状态：是否已标定、升降柱位置、能否开始工作；锁存急停 |
| 第 3 层 | 任务子状态，只存在于 READY 中：IDLE → PREP POSE → OVER POT → STIRRING |
| 第 4 层 | 当前工具（0–3），只在对接或解除对接完成时改变 |
| 属性 | AUTO / MANUAL：手柄输入是触发预设还是直接控制关节 |
{: .notation}

模型区分*稳定*状态和*过渡*状态：稳定状态接受输入；过渡状态表示正在进行的物理动作，是原子的，除急停外忽略一切输入。于是动作过程中误按的键由模型本身忽略，而不必在每个回调里写防御代码。

值得保留的实现选择：

- **核心不含 ROS。** 它是一个表驱动的类，接收请求，返回状态转移和以不可变对象表示的副作用；ROS 节点只负责执行这些副作用。25 个单元测试在没有 ROS 图、没有硬件的情况下覆盖了它。报告称这是软件部分最重要的结构决定。
- **失败即锁定的标定闩锁。** 在"安全升降"姿态被实测并标记为已标定之前，升降柱不允许移动，系统也进不了 READY。
- **延迟重试。** 依赖尚未就绪的副作用（比如 MoveIt 还没启动）进入队列，以 4 Hz 重试 30 s，超时则升级为急停。
- **搅拌以圈为原子单位。** 一个 36 点的圆是最小单位；停止或收纳请求在两圈之间的边界处才执行。
- **换刀已定义但未实现。** 相关状态存在于设计文档中，代码中明确拒绝。

<figure class="tfig ss26-single">
  <a href="{{ '/assets/ss26/ctl-state-graph.webp' | relative_url }}"><img src="{{ '/assets/ss26/ctl-state-graph.webp' | relative_url }}" alt="深色主题的状态图，上排是第 2 层系统状态，下排是第 3 层 READY 子状态，以箭头相连。" width="1850" height="850" loading="lazy" decoding="async"></a>
  <figcaption><b>图 5.</b> 三层状态模型；第 3 层只在第 2 层处于 READY 时激活（报告图 38）。</figcaption>
</figure>

## 5. 安全机制
{: #safety}

**急停。** 七类触发条件：手柄 Options 键、手柄心跳超时、电机就绪信号由真变假、第 3 层动作中规划失败、升降超时、依赖等待超时、标定失败。急停是锁存的：进入时清空副作用队列，取消搅拌定时器和正在执行的运动目标，并让升降柱停止。复位会回到启动状态并要求重新标定，因为没有关节侧编码器，急停后机械臂的位置在重新经过机械零位之前是未知的。

**手柄心跳。** 3.0 s，用单调时钟，10 Hz 检查；只有在手柄连接过之后才开始计时，所以系统不会在启动时自己触发急停。

**去抖与幂等。** 250 ms 内相同的请求被丢弃；控制台的每条指令都带一个 UUID，其结果缓存在 128 条的 LRU 中，重发的指令直接返回缓存结果，而不会执行两次。

**四层关节限位：**

| 层 | 机制 |
| --- | --- |
| 1 | MoveIt，依据 URDF 限位 |
| 2 | 轨迹桥中的整体预检查 |
| 3 | 关节映射器逐点截断（截断而非丢弃，避免跳变） |
| 4 | 驱动器固件的位置限位寄存器，设为软件范围的 95 %，保证软件层先触发 |
{: .notation}

固件这一层有一个缺陷：下限恰好写 0 会被当作"关闭限位"，而 J2 写入非负下限会产生无法清除的标定错误。所以脚本改写 −0.01，默认只做演练（dry run），写入后再读回校验。

<figure class="tfig ss26-single">
  <a href="{{ '/assets/ss26/ctl-joystick.webp' | relative_url }}"><img src="{{ '/assets/ss26/ctl-joystick.webp' | relative_url }}" alt="PS4 手柄操作指南，标出肩键、方块、三角、圆圈、叉键和两个摇杆在 AUTO 和 MANUAL 下的功能。" width="1672" height="941" loading="lazy" decoding="async"></a>
  <figcaption><b>图 6.</b> 手柄映射：AUTO 下触发预设，MANUAL 下连续控制，Options 在两种模式下都是急停（报告图 39）。</figcaption>
</figure>

## 6. 在真实硬件上调试
{: #commissioning}

执行器在课程结束前约一个月才到货，接插件故障又让机械臂停用了至少一周。上机过程按阶段进行，每一步只引入一个新风险：

1. 只在仿真中规划；
2. 只接手柄，不做协调运动；
3. 逐个关节：范围、方向、PID 增益；
4. 在软件中用 mock 后端测试状态机；
5. 机械臂和升降柱控制上连通、物理上分开；
6. 完整的物理集成；
7. 闭合回路：从任务状态回到 prep、零位，再到收纳姿态。

<figure class="tfig ss26-single">
  <a href="{{ '/assets/ss26/ctl-bringup.jpg' | relative_url }}"><img src="{{ '/assets/ss26/ctl-bringup.jpg' | relative_url }}" alt="三张照片：桌上单个执行器旁边放着手柄和笔记本电脑；台架上连着笔记本的机械臂与升降柱；装配完成、位于锅上方的机械臂。" width="1801" height="377" loading="lazy" decoding="async"></a>
  <figcaption><b>图 7.</b> 上机过程的第 3、5、6 阶段（报告图 41）。</figcaption>
</figure>

**先确认方向，再让它动。** 在零位时有几个关节靠在限位挡块上，方向写反就会把关节推向自己的挡块。所以先用一个被动脚本，在手动扳动机械臂的同时读取关节角，从中确定方向。

**固件限位余量。** 从抬起的姿态回到零位时，柔性的打印结构会让测得位置略微越过名义限位，固件随即报错。把余量设为约 −0.1 rad 才解决；报告认为这是整个调试中最重要的单个参数之一。

**调参。** MD20 的默认增益是为厂商演示平台调的；每个关节的速度和位置 PID 都重新调过。几个关节有静摩擦（低于阈值完全不动，略高于阈值就超调），用驱动器的静摩擦前馈寄存器加上更大的速度环积分增益来缓解。结果仍是没有重力模型的纯串级 PID：负载大的关节稳态误差收敛慢，且随角度变化。

**J4 噪声的诊断。** J4 持续嗡嗡响，在某些位置突然猛动。假设 1：同步带传动阻力不均——排除，拆下主动带轮后轴转动很顺。假设 2：力矩不足——排除，因为噪声出现在手腕下垂的位置，而不是重力矩最大的位置。换上参数相同的备用执行器后大噪声消失，所以问题出在原来的那台执行器上。

**执行链的教训。** 容差随着现实一步步放宽：限位检查先要 1e-6 rad 应对浮点舍入，再要 1e-3 rad 应对归零残差，最后要 1e-2 rad 应对真实位置噪声。搅拌经历了四次修正：到达锅上方后用新的关节状态作为圆的初值、规划前先移动到圆的起点、适应真实时序并响应取消、以及在两圈之间重新获取起点。

**接插件故障。** 两次共有三个关节失去接触：J2 和 J1 的菊花链接插件从驱动板上断裂脱落，只能把导线直接焊到焊盘上；J3 的线端端子在弯曲应力下失效，剪掉后接了一段新线。原因：接插件小且没有加固、线头太硬、线长估计不准留下的线圈给接插件施加了载荷。经验：沿走线路径用柔性线夹固定线缆，并让每个接插件处的线缆角度在工作范围内尽量不变。

<figure class="tfig ss26-single">
  <a href="{{ '/assets/ss26/ctl-connectors.jpg' | relative_url }}"><img src="{{ '/assets/ss26/ctl-connectors.jpg' | relative_url }}" alt="驱动板特写，红圈标出断裂的接插件针脚；手持执行器，可见接续过的线缆。" width="1083" height="440" loading="lazy" decoding="async"></a>
  <figcaption><b>图 8.</b> (a) J2：针脚断裂，接插件从板上脱落；(b) J3：接续的替换导线（报告图 42）。</figcaption>
</figure>

## 7. 课程结束时已知的局限
{: #limitations}

1. 无法检测跟踪失败：轨迹桥总是报告成功。
2. 没有速度和加速度限制：`joint_limits.yaml` 和 URDF 中都是零，请求中的缩放系数实际上不约束任何东西（见[运动规划第 6 节](../motion-planning_CN/#timing)）。
3. 多个 action 客户端之间没有仲裁；只靠启动配置保证手柄节点和状态管理器不同时运行。
4. 没有硬件急停：急停是软件锁存加目标取消。
5. 关节限位常量在四五个地方重复定义，存在细小的不一致。
6. 有一个旧版映射器订阅的是测量状态，如果被启动，会把测量值当作指令回送。

## 8. 当时与现在
{: #then-and-now}

| SS 2026 结束时 | WS 2026/27 |
| --- | --- |
| 重力由驱动器积分项承担；"改用 Pinocchio 前馈"列为下一步 | 在 IMPEDANCE 模式下基于 URDF 的重力前馈加摩擦补偿，已在实机验证；确认 Pinocchio 结果等价但并非必需（[重力与摩擦补偿](../gravity-friction_CN/)） |
| "评估阻抗控制"列为下一步 | 关节空间阻抗，带软墙和速度拦截；[拖动示教](../drag-teaching_CN/)已接入控制台 |
| CANdle 注册间歇失败，原因不明 | 现在只对缺失的驱动器重试注册，最多 10 次（提交 c457d1a） |
| 升降柱及其状态机层 | 已决定从软件栈中完全移除（2026 年 11 月） |
| 没有速度和加速度限制 | 仍未解决；写教程时在 MoveIt 源码中再次确认 |
| 操作控制台未接入真实控制栈 | 控制台现在驱动真实的状态管理器 |
| 尚未使用模式切换 | 安全切换到 IMPEDANCE 的规则，是踩过坑才总结出来的（[执行器控制模式 3.1](../mab-control-modes_CN/#switching)） |
