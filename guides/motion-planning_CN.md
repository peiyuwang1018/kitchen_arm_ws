---
layout: handbook
lang: zh-CN
translation_key: motion-planning
title: MoveIt 中的运动规划
nav_title: "运动规划"
summary: 从目标到无碰撞、带时间的轨迹。构型空间、基于采样和基于优化的规划器、规划为什么失败、笛卡尔路径与约束、时间参数化，以及 Remibot 的 MoveIt 配置是怎样组织的。
section: Learning
subgroup: principles
math: true
nav_order: 9
permalink: /guides/motion-planning_CN/
---

<ul class="chapter-map">
<li class="cm-pre"><strong>预备知识</strong><a href="../inverse-kinematics_CN/">逆运动学</a>；基本的图搜索。</li>
<li class="cm-learn"><strong>本章内容</strong>构型空间、RRT-Connect 及其同类、CHOMP 与 Pilz、约束和笛卡尔路径的原理、时间参数化，以及怎样读懂 MoveIt 的失败信息。</li>
<li class="cm-code"><strong>相关代码</strong><code>kitchen_arm_moveit_config/</code>、<code>system_state_manager.py</code>、<code>joy_arm_control.py</code>、<code>trajectory_bridge.py</code></li>
<li class="cm-next"><strong>下一章</strong><a href="../gravity-friction_CN/">重力与摩擦补偿</a>：从机械臂去哪里，到靠什么把它稳住</li>
</ul>

IK 回答的是"哪组关节角能把工具放到那里"，却没说怎样过去。把关节角从起点到终点直线插值是最简单的答案，但往往不好：这条直线可能穿过桌子、穿过锅，甚至穿过机器人自己。运动规划要找一条不会这样的路径，时间参数化再把路径变成控制器能跟踪的轨迹。

这三个问题值得分开看，因为它们失败的原因不同：

| 阶段 | 输入 → 输出 | 典型失败 |
| --- | --- | --- |
| 路径规划 | 起点和终点构型 → 无碰撞路径 $$\mathbf q(s),\ s\in[0,1]$$ | 时限内找不到路径；目标无效 |
| 时间参数化 | 路径 → 满足速度、加速度限制的轨迹 $$\mathbf q(t)$$ | 限制缺失或错误 |
| 执行 | 轨迹 → 电机指令与跟踪 | 控制器拒绝起点；跟踪误差 |
{: .notation}

## 1. 构型空间
{: #cspace}

构型空间 $$\mathcal C$$ 是所有关节向量的集合；对 Remibot 是由关节限位给出的五维盒子。如果机器人放在某个构型上会与自身或环境物体相交，这个构型就处于*碰撞*状态。这些构型组成障碍区域 $$\mathcal C_{\text{obs}}$$，其余为自由空间 $$\mathcal C_{\text{free}}$$。一条路径完全位于 $$\mathcal C_{\text{free}}$$ 内才有效。

难点在于 $$\mathcal C_{\text{obs}}$$ 从来不会被显式构造出来。桌上一个简单的盒子，在关节空间中会变成一个形状取决于每根连杆的弯曲区域。规划器只问一个是非题："这个构型是自由的吗？"碰撞检测器（MoveIt 中是 FCL）把连杆网格放到该构型上，相互之间以及与环境物体逐一检测来回答。SRDF 中 `disable_collisions` 列出的连杆对会被跳过；对 Remibot，这些是相邻连杆以及 Setup Assistant 判定为永不接触的连杆对。

<figure class="tfig">
<img src="{{ '/assets/tutorials/cspace-rrt.svg' | relative_url }}" alt="左：Remibot 构型空间在 q2、q3 上的二维切片。灰色区域为手臂碰到桌面，米色带为前臂离大臂太近，红色区域为碰到锅。浅色树是 RRT-Connect 的搜索树，蓝色路径从下方中部的起点通向红色区域之间的目标凹槽，虚线为捷径化后的路径。右：同一运动在手臂平面内画成一系列姿态，手臂抬起越过锅壁伸入锅内。">
<figcaption><b>图 1.</b> \(\mathcal C\) 的二维切片（J1 为 0，J4 固定为 0.035），由 URDF 连杆坐标系计算，连杆简化为线段，带 6 cm 工具、\(z = 0\) 处的桌面和一个空心锅。米色带是 J3 小于 0.20 rad 的区域，网格检查显示此时前臂离大臂不足 34 mm。RRT-Connect 找到蓝色路径，捷径化后缩短为虚线。右：捷径路径在手臂平面中的样子。在 \(\mathcal C\) 中，锅变成了几块互不相连的弯曲区域。</figcaption>
</figure>

不仅端点，连续运动也要检查。MoveIt 检查一段路径时，沿路径以 `longest_valid_segment_fraction`（相对 $$\mathcal C$$ 最大跨度的比例）决定的分辨率采样状态。夹在两个采样点之间的薄障碍会被漏掉，这也是给碰撞物体加 padding 的原因之一。

## 2. 基于采样的规划器
{: #sampling}

基于采样的规划器不去构造 $$\mathcal C_{\text{free}}$$，而是建立一张由自由构型组成、以自由直线段相连的图，再在图上搜索。

**RRT-Connect** 是 MoveIt 的默认规划器，它同时生长两棵树，一棵从起点、一棵从终点：

1. 随机采样一个构型 $$\mathbf q_{\text{rand}}$$。
2. *扩展*：若该步无碰撞，树 A 从离它最近的节点朝 $$\mathbf q_{\text{rand}}$$ 前进一步，步长 $$\eta$$。
3. *连接*：让树 B 不断朝树 A 的新节点扩展，直到到达或碰到障碍。
4. 两树相遇即找到路径；否则交换 A、B 的角色，重复。

贪心的连接步骤让它在开阔空间中很快，随机采样让它能绕过障碍。图 1 展示了它在二维切片上的结果。

| 规划器（OMPL 名称） | 思路 | 适用场合 |
| --- | --- | --- |
| RRTConnect | 双树，贪心连接 | 默认；单次查询快 |
| RRT | 单树 | 很少比 RRTConnect 好 |
| PRM、LazyPRM | 可在多次查询间复用的随机路网 | 静态场景中的大量查询 |
| RRT\*、PRM\* | 重新连接以缩短路径；用满全部时间 | 路径长度比规划时间更重要时 |
| BiTRRT、TRRT | 由代价（如离障距离）引导生长 | 希望路径远离障碍 |
| KPIECE、BKPIECE、EST | 由 $$\mathcal C$$ 的投影引导探索 | 困难、拥挤的空间 |
{: .notation}

它们的共同性质：

- **概率完备。** 只要路径存在，规划时间越长，找到它的概率越趋近于 1。但它们无法证明路径不存在，所以失败只表示"在 `allowed_planning_time` 内没找到"。
- **结果随机。** 同一个请求两次规划结果不同。`num_planning_attempts` 并行运行多个规划器并取最好的一个。
- **原始路径曲折。** 原始路径沿着树走。MoveIt 在返回前会做简化（捷径化、删冗余点、B 样条平滑），看到的路径质量大多来自这一步。
- **窄通道很难。** 只占 $$\mathcal C$$ 很小比例的通道很少被采到。伸进锅里就是这样的通道：图 1 中的目标凹槽只能经 $$q_2$$–$$q_3$$ 平面上一个很窄的缺口到达。

## 3. 优化型与确定性规划器
{: #other-planners}

另一类方法从一条初始轨迹出发（通常是关节空间直线），通过最小化兼顾平滑和离障距离的代价来改进它：

$$
\min_{\mathbf q_{1..N}}\ \sum_k \big\lVert\mathbf q_{k+1} - 2\mathbf q_k + \mathbf q_{k-1}\big\rVert^2 + w\sum_k c_{\text{obs}}(\mathbf q_k). \tag{2.1}
$$

- **CHOMP** 用协变梯度下降最小化 (2.1)，需要场景的预计算距离场。
- **STOMP** 对轨迹采样带噪声的变体，保留加权最优者，不需要梯度，可以用任意代价。
- **TrajOpt** 求解一系列凸规划，碰撞约束在当前轨迹附近线性化。

它们得到的路径平滑、离障远，但都是局部方法：如果初始猜测从障碍物错误的一侧经过，就可能卡在碰撞里。常见做法是先用 OMPL 找到可行路径，再用优化器平滑。

**Pilz 工业运动规划器**是确定性的，不做避障。它生成工业控制器会做的那几种运动：`PTP`（各关节按梯形速度曲线同时起停）、`LIN`（工具走直线）、`CIRC`（工具走圆弧），若结果发生碰撞就拒绝请求。当运动本身已被指定时，比如直线接近或搅拌圆，它是合适的工具。

## 4. 规划为什么失败
{: #failures}

MoveIt 返回一个 `MoveItErrorCodes` 值。常见的几个及其在 Remibot 上的通常含义：

| 代码 | 名称 | 常见原因 | 检查什么 |
| --- | --- | --- | --- |
| −10 | START_STATE_IN_COLLISION | 测得的起始状态碰到了东西，常常只差几毫米 | 环境物体、padding；`FixStartStateCollision` 适配器只会按很小的 `jiggle_fraction` 挪动 |
| −12 | GOAL_IN_COLLISION | 目标构型发生碰撞 | 目标值、场景 |
| −31 | NO_IK_SOLUTION | 位姿目标没有 IK 解 | IK 一章的条件 (1.3)；容差；初值与超时 |
| −1 | PLANNING_FAILED | 时限内没找到路径 | 窄通道、路径约束太严、时间太短 |
| −6 | TIMED_OUT | 规划或执行超时 | `allowed_planning_time`；执行时长监控 |
| −4 | CONTROL_FAILED | 控制器中止了执行 | `trajectory_bridge.py` 的限位检查；起点偏差 |
{: .notation}

有三类原因值得多说几句。

**五轴臂上的容差。** 三个轴向都要求严格姿态容差的位姿目标，可能正是 (1.3) 所禁止的。要么用关节空间表达目标（控制台就是这样做的），要么放宽侧向倾斜的容差，要么先把目标投影到可达集合上。

**路径约束。** 路径约束（比如"勺子保持竖直，偏差不超过 5°"）约束的是路径上的每一个状态，而不只是终点。如果允许集合在 $$\mathcal C$$ 中体积很小，随机样本几乎永远满足不了，拒绝采样就会失败。解决办法有：放宽容差、使用约束近似数据库，或者直接在约束流形上规划。MoveIt 2 Humble 的 OMPL 接口在设置组参数 `enforce_constrained_state_space` 后，可以对一个盒形或等式位置约束加一个姿态约束这样做；这时状态会被投影到约束上，而不是被拒绝。

**场景不对。** 规划器只知道规划场景里有什么。上一次运行残留的物体、漏加的锅、过于宽松的允许碰撞项，都会产生纸面上有效、台架上出错的规划。调规划器之前，先在 RViz 里看一眼场景。

## 5. 笛卡尔路径
{: #cartesian}

有些任务直接规定了工具路径：直线接近、绕锅一圈。`/compute_cartesian_path` 在路点之间按固定步长（`max_step`）插值工具位姿，每一步以前一步的解为初值求 IK，并检查每段是否碰撞。它不做搜索，只用 `fraction` 返回沿路径走到了多远。

两项设置决定结果是否可信：

- **`jump_threshold`。** 用上一步作初值通常能让求解器留在同一个 IK 分支上。一旦切换分支（肘部翻转、J1 转半圈），工具几乎不动而相邻关节向量却会跳变。`jump_threshold` 把关节空间步长与其均值比较，在跳变处截断路径；设为 `0.0` 表示关闭检查。
- **`fraction` 的接受规则。** 小于 1.0 就意味着没有走到路径终点。

`joy_arm_control.py` 用 37 个路点在锅上方构造一个 5 cm 的圆，`max_step = 0.005` m、`jump_threshold = 0.0`，`fraction ≥ 0.9` 就执行：

<p class="src"><span>scripts/joy_arm_control.py · 搅拌圆</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/joy_arm_control.py#L496-L520">L496–520 ↗</a></p>

```python
req = GetCartesianPath.Request()
req.header.frame_id  = 'base_link'
req.group_name       = 'arm'
req.link_name        = 'link5'
req.waypoints        = waypoints          # 圆上 37 个位姿，工具朝下
req.max_step         = STIR_EEF_STEP      # 0.005 m
req.jump_threshold   = 0.0                # 关闭分支跳变检查
req.avoid_collisions = True
resp = self._sync_call(self._cartesian_client, req, timeout=5.0)
...
if resp.fraction < 0.9:                   # 最多可能缺 10 % 的圆
    ...重试
```

对这个圆，封闭解 IK 表明每一点上只有一个解分支在关节限位内（图 2），所以不可能发生分支跳变，关闭检查无害。对新的路径就没有这个保证；设置 `jump_threshold`（或检查结果中最大的关节步长），并要求 `fraction` 接近 1.0，是更稳妥的默认做法。Pilz 的 `CIRC` 可以确定性地生成同一个圆，并带有明确的速度曲线。

<figure class="tfig narrow">
<img src="{{ '/assets/tutorials/stir-ik.svg' | relative_url }}" alt="关节角（度）随搅拌圆上角度的变化。J1 与 J5 重合，在约 99° 到 121° 之间变化；J2、J3 在约 72° 到 104° 之间；J4 保持在 -90° 附近。所有曲线平滑且周期。">
<figcaption><b>图 2.</b> 用上一章的封闭解 IK 求解搅拌圆，取限位内唯一的分支。各关节运动平滑。J5 复制 J1，是因为工具竖直朝下：转动手臂平面会让工具绕竖直轴转，J5 把它转回来，使工具朝向保持不变。</figcaption>
</figure>

## 6. 时间参数化
{: #timing}

规划器返回的是几何路径，即一串构型。时间参数化为每个点分配时间，使每个关节都满足速度和加速度限制，并按请求中的 `max_velocity_scaling_factor` 和 `max_acceleration_scaling_factor` 缩放。MoveIt 的默认适配器 `AddTimeOptimalParameterization`（TOTG，Kunz 与 Stilman 2012）在这些限制下沿给定路径求最快的时间分配：以 $$s$$ 为路径参数，

$$
\big\lvert q_i'(s)\,\dot s\big\rvert \le v_{i,\max},\qquad \big\lvert q_i'(s)\,\ddot s + q_i''(s)\,\dot s^2\big\rvert \le a_{i,\max}\quad\text{对每个关节 } i, \tag{2.2}
$$

并在满足 (2.2) 的前提下处处最大化 $$\dot s$$。

> **Remibot 的限制没有设置。** `kitchen_arm.urdf` 中每个关节都是 `velocity="0"`，`joint_limits.yaml` 中设置了 `has_velocity_limits: false` 和 `has_acceleration_limits: false`。MoveIt 把 URDF 中为零的速度当作"无界"。Humble 的 TOTG 对无界关节使用默认的 1.0 rad/s 和 1.0 rad/s²，而缩放系数只作用于有界关节。所以控制台中 0.3 和 0.5 的 `max_velocity_scaling_factor` 目前不起作用：无论缩放系数是多少，MoveIt 规划出的每条轨迹都按每个关节 1 rad/s、1 rad/s² 来计时。出现这种情况时，move_group 会打印一次 "Joint velocity limits are not defined. Using the default 1 rad/s"。在 `joint_limits.yaml` 中设置真实限制（`has_velocity_limits: true`、`max_velocity`，加速度同理）后，缩放系数才会生效。依赖这一点之前，应先在实验室电脑上核实。
{: .pitfall}

<p class="src"><span>moveit2 (humble) · time_optimal_trajectory_generation.cpp，节选</span><a href="https://github.com/moveit/moveit2/blob/humble/moveit_core/trajectory_processing/src/time_optimal_trajectory_generation.cpp">源码 ↗</a></p>

```cpp
max_velocity[j] = 1.0;                       // 关节没有速度上限时使用
if (bounds.velocity_bounded_)
  max_velocity[j] = std::min(std::fabs(bounds.max_velocity_), std::fabs(bounds.min_velocity_))
                    * velocity_scaling_factor;
else
  RCLCPP_WARN_STREAM_ONCE(LOGGER, "Joint velocity limits are not defined. Using the default "
                                  << max_velocity[j] << " rad/s. ...");
```

## 7. Remibot 的 MoveIt 配置
{: #config}

<figure class="tfig">
<img src="{{ '/assets/tutorials/moveit-pipeline.svg' | relative_url }}" alt="示意图。MotionPlanRequest 进入 move_group 的 ompl 规划管线：请求适配器修正起始状态，OMPL 规划器（默认 RRTConnect）采样并对照规划场景检测碰撞，位姿目标通过 pick_ik 求解，时间最优参数化适配器为路径计时。执行经 FollowJointTrajectory、trajectory_bridge.py、关节映射器和 md_node 到达驱动器。右侧是绕过规划器的 /compute_ik 和 /compute_cartesian_path。">
<figcaption><b>图 3.</b> Remibot 上一个请求在 move_group 中经历了什么，以及两个绕过规划器的服务。</figcaption>
</figure>

| `src/kitchen_arm_moveit_config/config/` 中的文件 | 内容 |
| --- | --- |
| `kitchen_arm.urdf.xacro`、`kitchen_arm.srdf` | 机器人模型；`arm` 组 = 链 `base_link` → `link5`；命名状态 `Home`；禁用碰撞的连杆对 |
| `kinematics.yaml` | pick_ik，global 模式，50 次尝试，0.5 s（[IK 一章](../inverse-kinematics_CN/#remibot)） |
| `joint_limits.yaml` | 速度与加速度限制，目前未启用（第 6 节）；默认缩放 0.1 |
| `pilz_cartesian_limits.yaml` | Pilz `LIN`/`CIRC` 的工具速度与加速度限制 |
| `moveit_controllers.yaml` | 一个 `FollowJointTrajectory` 控制器 `arm_controller`，对应 joint1–joint5 |
| *（没有 `*_planning.yaml`）* | `MoveItConfigsBuilder` 从 `moveit_configs_utils` 加载默认的 `ompl`、`chomp` 和 `pilz_industrial_motion_planner` 配置；默认管线是 `ompl`，其默认规划器是 RRTConnect |
{: .notation}

控制台使用关节目标，容差 ±0.01 rad，10 次尝试，规划时间 5 s：

<p class="src"><span>src/remibot_console/remibot_console/system_state_manager.py · 回放移动</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/src/remibot_console/remibot_console/system_state_manager.py#L1644-L1660">L1644–1660 ↗</a></p>

```python
request = MotionPlanRequest()
request.group_name = "arm"
request.num_planning_attempts = 10
request.allowed_planning_time = 5.0
request.max_velocity_scaling_factor = 0.3      # 设置限制前不起作用（第 6 节）
request.max_acceleration_scaling_factor = 0.3
constraints = Constraints()
for joint, position in zip(JOINT_NAMES, positions):
    constraint = JointConstraint()
    constraint.joint_name = joint
    constraint.position = float(position)
    constraint.tolerance_above = 0.01
    constraint.tolerance_below = 0.01
    constraint.weight = 1.0
    constraints.joint_constraints.append(constraint)
request.goal_constraints = [constraints]
```

换规划器只需改请求字段，不必重新配置：`request.pipeline_id = "pilz_industrial_motion_planner"` 配合 `request.planner_id = "PTP"`（或 `"LIN"`、`"CIRC"`），或在 OMPL 管线内设 `request.planner_id = "RRTstarkConfigDefault"`。要改 OMPL 对手臂的默认设置，就在配置包中加一个 `ompl_planning.yaml`，构建器会用它取代默认配置。下面是一个示例，仓库中还没有：

```yaml
# src/kitchen_arm_moveit_config/config/ompl_planning.yaml（示例）
planning_plugin: ompl_interface/OMPLPlanner
request_adapters: >-
  default_planner_request_adapters/AddTimeOptimalParameterization
  default_planner_request_adapters/ResolveConstraintFrames
  default_planner_request_adapters/FixWorkspaceBounds
  default_planner_request_adapters/FixStartStateBounds
  default_planner_request_adapters/FixStartStateCollision
  default_planner_request_adapters/FixStartStatePathConstraints
arm:
  default_planner_config: RRTConnectkConfigDefault
  planner_configs: [RRTConnectkConfigDefault, RRTstarkConfigDefault, PRMkConfigDefault]
  longest_valid_segment_fraction: 0.005
  enforce_constrained_state_space: false
```

执行按图 3 下方的框进行：`trajectory_bridge.py` 提供 `FollowJointTrajectory` 服务，开始前逐点检查关节限位，再沿轨迹时间轴把各点发布到 `/arm/joint_targets`；映射器把它们转换成 `/md/motion_command`。

## 8. 练习
{: #exercises}

1. 在图 1 中，锅明明是一个物体，为什么在 $$\mathcal C$$ 中会变成几块分开的区域？
2. 在 RViz 中从 prep 规划到锅上方的一个位姿目标，先用 RRTConnect，再用 RRTstar（预算 5 s）。各运行五次，比较路径长度和规划时间。
3. 在仿真启动模式下（见[启动模式](../launch-profiles_CN/)），在 `joint_limits.yaml` 中设置真实速度限制，分别用缩放 0.1 和 0.5 规划同一个运动，比较轨迹时长。"Using the default 1 rad/s" 警告还在吗？
4. 在规划场景中手臂上方加一个盒子，使 home 到 prep 的直接路径被挡住。RRTConnect、CHOMP 和 Pilz `PTP` 分别返回什么？
5. 给 `/compute_cartesian_path` 一条中段需要肘部翻转的直线。`jump_threshold = 0.0` 时得到什么？`jump_threshold = 2.0` 时呢？

## 参考文献
{: #references}

- S. M. LaValle, *Planning Algorithms*, Cambridge University Press, 2006，第 4–5 章。[免费在线版](http://lavalle.pl/planning/)
- J. J. Kuffner, S. M. LaValle, "RRT-Connect: an efficient approach to single-query path planning", *IEEE ICRA*, 2000.
- L. E. Kavraki, P. Švestka, J.-C. Latombe, M. H. Overmars, "Probabilistic roadmaps for path planning in high-dimensional configuration spaces", *IEEE Transactions on Robotics and Automation* 12(4), 1996.
- S. Karaman, E. Frazzoli, "Sampling-based algorithms for optimal motion planning", *International Journal of Robotics Research* 30(7), 2011.
- N. Ratliff, M. Zucker, J. A. Bagnell, S. Srinivasa, "CHOMP: gradient optimization techniques for efficient motion planning", *IEEE ICRA*, 2009.
- M. Kalakrishnan, S. Chitta, E. Theodorou, P. Pastor, S. Schaal, "STOMP: stochastic trajectory optimization for motion planning", *IEEE ICRA*, 2011.
- J. Schulman 等, "Motion planning with sequential convex optimization and convex collision checking", *International Journal of Robotics Research* 33(9), 2014.
- T. Kunz, M. Stilman, "Time-optimal trajectory generation for path following with bounded acceleration and velocity", *Robotics: Science and Systems*, 2012.
- I. A. Şucan, M. Moll, L. E. Kavraki, "The Open Motion Planning Library", *IEEE Robotics & Automation Magazine* 19(4), 2012.
- [MoveIt 2 Humble 文档](https://moveit.picknik.ai/humble/index.html)
