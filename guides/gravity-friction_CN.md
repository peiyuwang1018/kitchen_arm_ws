---
layout: handbook
lang: zh-CN
translation_key: gravity-friction
title: 重力与摩擦补偿
nav_title: "重力与摩擦补偿"
summary: 关节的保持力矩从哪里来、怎样从 URDF 算出来、摩擦怎样测量，以及 Remibot 怎样把两者变成前馈力矩。
section: Learning
subgroup: principles
math: true
nav_order: 10
permalink: /guides/gravity-friction_CN/
---

<ul class="chapter-map">
<li class="cm-pre"><strong>预备知识</strong><a href="../inverse-kinematics_CN/">逆运动学</a>（正运动学与雅可比）；读懂 URDF。</li>
<li class="cm-learn"><strong>本章内容</strong>运动方程的静态部分、重力作为势能梯度、摩擦模型及其辨识。</li>
<li class="cm-code"><strong>相关代码</strong><code>scripts/gravity_model.py</code>、<code>friction_sweep_test.py</code>、<code>impedance_test.py</code>、<code>teach_controller.py</code></li>
<li class="cm-next"><strong>下一章</strong><a href="../impedance-control_CN/">阻抗控制（基于 MAB 驱动）</a></li>
</ul>

电机把机械臂停在空中并不是"什么都没做"。每个关节都在输出一个力矩，正好抵消重力对该关节后方所有连杆的作用，另外还要加上让减速器不打滑所需的摩擦力矩。在位置模式下，驱动器自己去找这个力矩：位置误差不断增大，直到积分项和比例项产生足够的电流。所谓补偿，就是用模型把这个力矩算出来、提前发给驱动器，反馈环只需修正模型没算准的部分。这样关节才能在刚度很低的情况下不下垂，这也是拖动示教的基础。

前两章讨论的是机械臂该去哪里，从这一章起要回答的是：靠什么力矩把它送到那里、稳在那里。本章先从第一性原理推导重力力矩，然后逐行讲解 `gravity_model.py` 中的实现，再讨论摩擦：它在测量中怎样表现出来，12 月 2 日是怎样辨识的，以及我们敢抵消其中多少。

## 1. 关节空间运动方程
{: #eom}

对于 $$n$$ 个关节、关节角为 $$\mathbf q \in \R^n$$ 的串联机械臂，电机需要提供的力矩为

$$
\boldsymbol\tau = \mathbf M(\mathbf q)\,\ddot{\mathbf q} + \mathbf C(\mathbf q,\dot{\mathbf q})\,\dot{\mathbf q} + \mathbf g(\mathbf q) + \boldsymbol\tau_f(\dot{\mathbf q}) - \mathbf J(\mathbf q)\T \mathbf F_{\text{ext}} \tag{3.1}
$$

| 符号 | 含义 | 单位 |
| --- | --- | --- |
| $$\mathbf q,\ \dot{\mathbf q},\ \ddot{\mathbf q}$$ | 关节角、角速度、角加速度 | rad, rad/s, rad/s² |
| $$\mathbf M(\mathbf q)$$ | 关节空间惯量矩阵，对称正定 | kg·m² |
| $$\mathbf C(\mathbf q,\dot{\mathbf q})\dot{\mathbf q}$$ | 科氏力与离心力项，对速度是二次的 | N·m |
| $$\mathbf g(\mathbf q)$$ | 重力力矩，即静止保持所需的力矩 | N·m |
| $$\boldsymbol\tau_f$$ | 关节与传动中的摩擦 | N·m |
| $$\mathbf J\T\mathbf F_{\text{ext}}$$ | 末端外力（手推、接触）在关节上产生的力矩 | N·m |
{: .notation}

各项的性质不同。$$\mathbf M\ddot{\mathbf q}$$ 只在加速时出现；$$\mathbf C\dot{\mathbf q}$$ 随速度平方增长，在手动拖动的 0.1–0.8 rad/s 范围内很小；$$\mathbf g(\mathbf q)$$ 只取决于姿态，即使静止也一直存在；$$\boldsymbol\tau_f$$ 取决于运动方向，而在静止时根本不是一个确定的数（见第 5 节）。

因此对慢速机械臂而言，主导项是 $$\mathbf g$$ 和 $$\boldsymbol\tau_f$$。控制器只要知道这两项，就可以把它们前馈出去，其余交给反馈。

> **在 Remibot 上。** 驱动器在 `/md/joint_states.effort` 中给出估计的输出力矩。机械臂静止时，这个值等于 $$\mathbf g(\mathbf q)$$ 加上摩擦带内某个位置的摩擦力矩。[重力实验报告](../gravity-report_CN/)中的所有保持测试都是围绕把这两者分开来设计的。
{: .remibot}

## 2. 重力是势能的梯度
{: #gravity}

设连杆 $$i$$ 的质量为 $$m_i$$，质心在基座坐标系中的位置为 $$\mathbf c_i(\mathbf q)$$，重力加速度为 $$\mathbf g_0 = (0,0,-9.81)\ \text{m/s}^2$$。机械臂的势能为

$$
V(\mathbf q) = -\sum_i m_i\,\mathbf g_0\T \mathbf c_i(\mathbf q). \tag{3.2}
$$

静止姿态下，给一个微小的虚位移 $$\delta\mathbf q$$，电机力矩所做的虚功等于势能变化，$$\boldsymbol\tau\T\delta\mathbf q = \delta V$$，于是

<div class="key-eq" markdown="1">

$$
g_j(\mathbf q) = \frac{\partial V}{\partial q_j} = -\sum_i m_i\,\mathbf g_0\T \frac{\partial \mathbf c_i}{\partial q_j}. \tag{3.3}
$$

关节 $$j$$ 的保持力矩就是势能沿该关节方向的斜率。
</div>

对于转动关节，设其原点为 $$\mathbf o_j$$、单位轴向为 $$\mathbf z_j$$（均在基座系中）。关节转过 $$\delta q_j$$ 时，它后方的每个点都绕这根轴转动：子树 $$\mathcal S(j)$$ 中的点 $$\mathbf c$$ 移动 $$\delta\mathbf c = \mathbf z_j \times (\mathbf c - \mathbf o_j)\,\delta q_j$$，关节前方的点不动。代入 (3.3)：

<div class="key-eq" markdown="1">

$$
g_j(\mathbf q) = -\sum_{i\in\mathcal S(j)} m_i\,\big(\mathbf z_j \times (\mathbf c_i - \mathbf o_j)\big)\cdot \mathbf g_0 . \tag{3.4}
$$

这就是 `holding_torque_from_lists` 中的公式。它只需要正运动学，不需要惯量张量，也不需要速度。
</div>

有三个推论值得和直觉对照一下。

1. **竖直轴不承受重力。** 对 J1 有 $$\mathbf z_1 \parallel \mathbf g_0$$，因此对任意 $$\mathbf r$$ 都有 $$(\mathbf z_1\times\mathbf r)\cdot\mathbf g_0 = 0$$。Remibot 的 J1 在任何姿态下重力力矩都为零。静止时在 J1 上测到的力矩只能来自摩擦或线缆。
2. **只有关节后方的总质量和合成质心起作用。** 利用混合积，$$g_j = -\mathbf z_j\cdot\big((\mathbf c_{\mathcal S}-\mathbf o_j)\times m_{\mathcal S}\mathbf g_0\big)$$，其中 $$m_{\mathcal S}$$、$$\mathbf c_{\mathcal S}$$ 是整个子树的质量和质心。对于水平轴，这就是熟悉的"重量 × 水平力臂"。
3. **重力力矩对质量参数是线性的。** 把各连杆的 $$m_i$$ 和 $$m_i\mathbf c_i^{(i)}$$（连杆坐标系中的一阶矩）写成参数向量 $$\boldsymbol\pi$$，(3.4) 就成为 $$\mathbf g(\mathbf q) = \mathbf Y(\mathbf q)\,\boldsymbol\pi$$。因此，只要在许多姿态下测到力矩，就能用普通最小二乘拟合出未知质量。前臂上缺失的 0.4 kg 正是这样找到的（第 4 节）。

<figure class="tfig narrow">
<img src="{{ '/assets/tutorials/gravity-lever-arms.svg' | relative_url }}" alt="Remibot 在 prep 姿态的侧视图，标出 J2 后方各连杆的质心、向下的重力箭头，以及从 J2 轴量起的水平力臂（虚线）。">
<figcaption><b>图 1.</b> prep 姿态下作用在 J2 上的重力。每个连杆的重力作用在其质心上，对 \(\tau_2\) 的贡献等于重量乘以到 J2 轴的水平距离。大臂和前臂在 J2 后方，把它往后拉；腕部在前方，抵消了一部分。</figcaption>
</figure>

### prep 姿态下的算例
{: #prep-example}

在 prep（$$\mathbf q = (0,\ 0.471,\ 0.436,\ 0.035,\ 0)$$）下，J2 的轴为 $$\mathbf z_2 = (0,1,0)$$。对相对关节水平偏移为 $$\ell$$、高度为 $$h$$ 的点，$$\mathbf z_2\times(\ell,0,h) = (h,0,-\ell)$$，与 $$\mathbf g_0$$ 的点积为 $$\ell g$$。所以每个连杆贡献 $$-m_i g\,\ell_i$$：

| 连杆 | 质量 (kg) | $$\ell_i$$ (m) | 对 $$\tau_2$$ 的贡献 (N·m) |
| --- | --- | --- | --- |
| link2（大臂） | 0.538 | −0.097 | +0.512 |
| link3（前臂，URDF） | 0.387 | −0.059 | +0.222 |
| link3，拟合的附加质量 | 0.400 | −0.108 | +0.423 |
| link4 | 0.135 | +0.058 | −0.077 |
| link5 | 0.062 | +0.074 | −0.045 |
| **合计** | | | **+1.035** |

仅用 URDF 得到 0.613 N·m；加上拟合的点质量是 1.035 N·m；再乘以阻抗测试最终确定的经验系数 1.10，得到 1.139 N·m。正号表示驱动器要把 J2 往正方向（向前）推，才能防止后方的质量把手臂往后掀。

## 3. 从 URDF 计算
{: #implementation}

URDF 描述的是由关节连接起来的连杆树。每个关节都有一个相对父连杆的固定原点变换（`<origin xyz rpy>`）和一个在自身坐标系中的转轴（`<axis>`）。正运动学（即[逆运动学一章](../inverse-kinematics_CN/#fk)的 (1.1)）从根部向外依次复合：

$$
\mathbf T_{\text{child}} = \mathbf T_{\text{parent}}\;\mathbf T_{\text{origin}}\;\begin{pmatrix}\mathbf R(\mathbf a, q) & \mathbf 0\\ \mathbf 0\T & 1\end{pmatrix}, \qquad \mathbf R(\mathbf a,q) = \mathbf I + \sin q\,[\mathbf a]_\times + (1-\cos q)\,[\mathbf a]_\times^2 \tag{3.5}
$$

其中 $$\mathbf R(\mathbf a, q)$$ 是绕单位轴 $$\mathbf a$$ 的 Rodrigues 旋转。关节原点在基座系中的位置是 $$\mathbf T_{\text{parent}}\mathbf T_{\text{origin}}$$ 的平移部分，轴向是其旋转部分作用在 $$\mathbf a$$ 上的结果。(3.4) 需要的就只有这些。

<p class="src"><span>scripts/gravity_model.py · 正运动学</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/gravity_model.py#L277-L294">L277–294 ↗</a></p>

```python
# 节选
for spec in self.chain.joints:                       # 父连杆总在子连杆之前
    p_parent, r_parent = link_pose[spec.parent]
    p_joint = _add(p_parent, _matvec(r_parent, spec.origin_xyz))
    r_joint = _matmul(r_parent, rpy_matrix(*spec.origin_rpy))
    if spec.joint_type in MOVABLE_TYPES:
        axis_world = _matvec(r_joint, spec.axis)       # 基座系中的 z_j
        joint_frames[spec.name] = (p_joint, axis_world) # o_j, z_j
        r_child = _matmul(r_joint, axis_angle_matrix(spec.axis, q[spec.name]))
    else:
        r_child = r_joint
    link_pose[spec.child] = (p_joint, r_child)
```

<p class="src"><span>scripts/gravity_model.py · 公式 (3.4)</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/gravity_model.py#L353-L368">L353–368 ↗</a></p>

```python
for name in self.joint_names:
    origin, axis = joint_frames[name]               # o_j, z_j
    subtree = self._descendants[name]               # S(j)
    tau = 0.0
    for link, mass, com in points:                  # 基座系中的 c_i
        if link in subtree:
            tau -= mass * _dot(_cross(axis, _sub(com, origin)), self.g_base)
    torques[name] = tau
```

`g_base` 是在 `base_link` 中表示的 $$\mathbf g_0$$，因此也支持倾斜安装的基座（`base_rpy`）。该模块只用 Python 标准库，所以能在实验室电脑、Mac 和 CI 上运行，不依赖 ROS。

**两种独立验证。** 离线测试把 (3.4) 与 `potential_energy` 的中心差分导数（即数值计算的 (3.3)）进行比较。另一种验证用 [Pinocchio](https://github.com/stack-of-tasks/pinocchio)，一个 C++ 刚体动力学库：`pinocchio.computeGeneralizedGravity(model, data, q)` 用递归牛顿–欧拉算法在零速度、零加速度下计算 $$\mathbf g(\mathbf q)$$。在 Remibot URDF 的 500 个随机姿态上，两种实现的差别为 $$9\times10^{-16}$$ N·m，也就是浮点舍入误差。

> **Pinocchio 用在哪里。** 只用在控制台的 MuJoCo 软件在环控制器中（`kitchen_qt/ui/widgets/sim_controllers.py` 里的 `PinocchioGravityCompController`），而且只在装了 `pin` 包时才启用。硬件链路用的是 `gravity_model.py`：静态项的结果完全相同，又避免了在实验室电脑上引入编译依赖。等到需要在控制频率下计算 $$\mathbf M(\mathbf q)$$、$$\mathbf C$$ 或雅可比矩阵时，比如六轴臂的完整逆动力学，Pinocchio 才真正值得引入。`docs/architecture.md` 已经把它列为计划项。
{: .remibot}

### 超出静力学：递归牛顿–欧拉算法
{: #rnea}

(3.4) 是逆动力学在零速度、零加速度下的特例。一般算法（递归牛顿–欧拉，RNEA）对连杆树做两遍。向外一遍：从父连杆递推每个连杆的角速度、角加速度和线加速度，再加上本关节的贡献。向内一遍：计算每个连杆所需的力和力矩（$$m\,\mathbf a_c$$ 与 $$\mathbf I\boldsymbol\alpha + \boldsymbol\omega\times\mathbf I\boldsymbol\omega$$），加上子连杆传来的部分，再把力矩投影到关节轴上。把基座加速度设为 $$-\mathbf g_0$$，就一次性给所有连杆加上了重力。计算量与连杆数成线性关系，所以 Pinocchio、KDL 等库都用它。对 Remibot 的慢速运动，这些额外项低于摩擦水平（见 6.1 节），静态模型就够了。

## 4. 模型不准时
{: #model-error}

URDF 是从 CAD 导出的，包含了建模时的打印件和执行器，但没有线缆、接插件和螺钉，而且打印件的质量还取决于填充率。12 月 2 日的双向保持测试中，J2 实测约为 URDF 模型的 $$1.45$$ 倍再加 0.22 N·m，J3 约为 $$1.3$$ 倍。

第 2 节的推论 3 给出了修正方法。前臂上任何位置缺失的质量都会引入一项，它对未知质量和一阶矩是线性的。能同时解释两个关节的最简模型，是在 link3 坐标系 $$(0.04, 0, 0)$$ m 处加一个 0.4 kg 的点质量；它把保持测试的 RMS 误差从 0.24 降到了 0.07 N·m。随后 A 阶段的阻抗测试显示，J2 还剩约 1.10 倍、J3 约 1.05 倍的比值，以缩放系数的形式加上：

$$
\hat{\mathbf g}(\mathbf q) = \operatorname{diag}(\mathbf s)\;\mathbf g_{\text{URDF}+0.4\,\text{kg}}(\mathbf q), \qquad \mathbf s = (1,\ 1.10,\ 1.05,\ 1,\ 1). \tag{3.6}
$$

缩放系数只是权宜之计：缩放是把整条力矩曲线同比例放大，而真实缺失的质量会让曲线形状随姿态改变。在我们用到的姿态范围内，两者在测试 ±0.15 N·m 的重复精度下无法区分。做六轴臂时，更干净的做法是先称重、更新 URDF，再在大量姿态上用最小二乘辨识剩余的基参数。

## 5. 摩擦
{: #friction}

摩擦是关节内部阻碍相对运动的力矩，来自齿轮啮合、轴承、密封件，对 J1 来说还有同步带。常用的模型由以下几部分组成：

$$
\tau_f(v) = \underbrace{F_c\,\operatorname{sgn}(v)}_{\text{库仑}} + \underbrace{F_v\,v}_{\text{黏性}} + \underbrace{(F_s-F_c)\,e^{-(v/v_s)^2}\operatorname{sgn}(v)}_{\text{Stribeck}}, \qquad \lvert\tau_f(0)\rvert \le F_s. \tag{3.7}
$$

| 符号 | 含义 | Remibot 数值 |
| --- | --- | --- |
| $$F_c$$ | 库仑（动）摩擦，与速度无关 | J1 0.51, J2 0.91, J3 0.41, J4 0.08 N·m |
| $$F_v$$ | 黏性系数 | 在 0.05–0.3 rad/s 范围内 ≈ 0 |
| $$F_s$$ | 静摩擦（起动摩擦），$$F_s \ge F_c$$ | 未直接测量；J1 在无重力负载时保持了 0.65 N·m |
| $$v_s$$ | Stribeck 速度，摩擦从 $$F_s$$ 降到 $$F_c$$ 的速度尺度 | 未辨识 |
{: .notation}

(3.7) 中最后一个条件对静止状态最重要。静止的关节可以在任一方向上传递不超过 $$F_s$$ 的摩擦力矩。如果电机输出 $$\tau$$，只要满足

$$
g(\mathbf q) - F_s \;\le\; \tau \;\le\; g(\mathbf q) + F_s, \tag{3.8}
$$

关节就保持不动。因此保持测量得到的是宽度为 $$2F_s$$ 的带内某个值，具体是哪个值，取决于关节是从哪个方向停下来的。这就是第一次单向保持测试把 J2 测成模型 3.6 倍的原因：它从一侧接近，读到的是带的上沿。

<figure class="tfig">
<img src="{{ '/assets/tutorials/friction-models.svg' | relative_url }}" alt="左：库仑模型、库仑加黏性、以及低速时带 Stribeck 峰值的摩擦力矩随速度变化曲线。右：J2 辨识出的 0.91 N·m 库仑摩擦（阶跃）、平滑补偿 0.7×0.91×tanh(v/0.03)，以及加 0.02 rad/s 死区后的同一曲线，死区内为零。">
<figcaption><b>图 2.</b> 左：(3.7) 各组成部分，数值仅作示意。右：Remibot 在 J2 上实际前馈的摩擦，与辨识出的库仑摩擦对比。补偿在任何速度下都小于真实摩擦，在 ±0.02 rad/s 死区内为零。</figcaption>
</figure>

## 6. 用恒速扫描辨识摩擦
{: #identification}

让关节 $$j$$ 单独在同一区间来回各扫一遍，一次以 $$+v$$ 向上，一次以 $$-v$$ 向下，同时记录驱动器力矩。在恒速段的同一角度 $$q$$ 处：

$$
\tau_{\uparrow}(q) = g(q) + \tau_f(+v), \qquad \tau_{\downarrow}(q) = g(q) + \tau_f(-v). \tag{3.9}
$$

如果摩擦对称，即 $$\tau_f(-v) = -\tau_f(v)$$，则

<div class="key-eq" markdown="1">

$$
g(q) = \tfrac12\big(\tau_{\uparrow}(q) + \tau_{\downarrow}(q)\big), \qquad \tau_f(v) = \tfrac12\big(\tau_{\uparrow}(q) - \tau_{\downarrow}(q)\big). \tag{3.10}
$$

求和与求差把两个未知量分开，完全不依赖重力模型。
</div>

### 6.1 为什么动力学项消失了
{: #sweep-dynamics}

恒速时 $$\ddot q_j = 0$$，被扫描关节上的 $$\mathbf M\ddot{\mathbf q}$$ 为零（其他关节保持不动，加速度也为零）。关节 $$j$$ 上的速度项为 $$\sum_{k,l} c_{jkl}\dot q_k \dot q_l$$；只有 $$\dot q_j \neq 0$$ 时，它化为 $$c_{jjj}\dot q_j^2$$，其中 Christoffel 符号 $$c_{jjj} = \tfrac12\,\partial M_{jj}/\partial q_j$$。$$M_{jj}$$ 是子树绕关节 $$j$$ 自身轴线的转动惯量，而刚体绕某轴转动并不改变它绕这根轴的转动惯量，所以 $$c_{jjj} = 0$$。因此单关节恒速扫描测到的恰好是 $$g + \tau_f$$，只需去掉两端的加减速段，脚本用 `STEADY_MARGIN` 做了这一步。

### 6.2 脚本做了什么
{: #sweep-script}

`friction_sweep_test.py` 以 0.05、0.1、0.2、0.3 rad/s 运行梯形速度曲线，把恒速段样本按角度分箱（每箱 0.05 rad），逐箱应用 (3.10)，再对速度做直线拟合：

$$
\hat\tau_f(v) = F_c + F_v\,v \quad\text{（对各速度做最小二乘）}. \tag{3.11}
$$

<p class="src"><span>scripts/friction_sweep_test.py · 单关节分析</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/friction_sweep_test.py#L273-L303">L273–303 ↗</a></p>

```python
for key in sorted(set(bins_up) & set(bins_down)):    # 两个方向都覆盖到的角度箱
    tu = _mean(s.tau for s in bins_up[key])
    td = _mean(s.tau for s in bins_down[key])
    q_mean = tuple(_mean(s.q[k] for s in bins_up[key] + bins_down[key]) for k in range(5))
    g_hat = model_tau(q_mean)
    f_sym.append(0.5 * (tu - td))                    # (3.10)，摩擦
    f_up.append(tu - g_hat)                          # 分方向的值，需要模型
    f_down.append(g_hat - td)
    g_pairs.append((g_hat, 0.5 * (tu + td)))         # (3.10)，重力与模型对比
...
fits = [fit_line(speeds, [row[col] for row in usable]) for col in (1, 2, 3)]   # (3.11)
scale = sum(g * m for g, m in g_pairs) / denom if denom > 1e-9 and load >= 0.3 else math.nan
```

(3.10) 中的重力部分与模型做过原点的比例拟合，$$\hat s = \sum g\,m / \sum g^2$$。相对于原始 URDF，J2 得到 1.86，J3 得到 1.31，与保持测试一致。

<figure class="tfig narrow">
<img src="{{ '/assets/tutorials/friction-sweep-principle.svg' | relative_url }}" alt="J2 力矩随 J2 角度的变化。向上扫描曲线比重力曲线高 0.91 N·m，向下扫描曲线低 0.91 N·m，两者之间的阴影带宽为两倍库仑摩擦。灰色虚线是偏小的原始 URDF 重力。">
<figcaption><b>图 3.</b> J2 上的扫描原理，用当前重力模型和辨识出的 \(F_c\) 绘制。两条扫描曲线的中线是重力，间距的一半是摩擦。原始 URDF（虚线）明显低于中线，这就是第 4 节说的模型误差。</figcaption>
</figure>

**12 月 2 日的结果**（[报告 7.2](../gravity-report_CN/#sweep-all)）：四个关节都只表现出库仑摩擦。在 0.05–0.3 rad/s 之间摩擦不随速度增长（$$\lvert F_v\rvert < 0.05$$ N·m·s/rad），所以前馈每个关节只需一个参数。J2 的 0.91 N·m 与它在 prep 姿态下的重力力矩差不多大，这也是每次拖动测试中 J2 都感觉最重的原因。

## 7. 从辨识到补偿
{: #compensation}

发给每个驱动器的前馈力矩为

<div class="key-eq" markdown="1">

$$
\tau_{\text{ff}} = \operatorname{clamp}\Big(\hat g(\mathbf q) + \alpha\,\hat F_c \tanh\!\big(\tilde v/\varepsilon\big) + \tau_{\text{wall}}(\mathbf q),\ \pm\tau_{\max}\Big) \tag{3.12}
$$

$$
\tilde v = \operatorname{sgn}(v)\,\max\big(0,\ \lvert v\rvert - v_{\text{dead}}\big)
$$

$$\alpha = 0.7$$，$$\varepsilon = 0.03$$ rad/s，$$v_{\text{dead}} = 0.02$$ rad/s；$$\tau_{\text{wall}}$$ 是下一章的软限位。
</div>

(3.12) 中的每一个选择都对应一种具体的失效。

**为什么 $$\alpha < 1$$。** 在 (3.1) 的各项中，只有摩擦总是在耗散能量：它的功率 $$\tau_f v$$ 从不为负。补偿之后，手感受到的净摩擦为 $$F_c\operatorname{sgn}(v) - \alpha F_c\tanh(\tilde v/\varepsilon)$$。只要在任何速度下补偿都小于真实摩擦，净力矩就仍然阻碍运动，关节不会自己加速。如果取 $$\alpha = 1$$ 而 $$\hat F_c$$ 又估大了，符号就会翻转，控制器反而沿着关节已有的运动方向推它：松手后机械臂会自己漂走。30 % 的余量覆盖了辨识的 ±0.15 N·m 不确定度，以及摩擦随温度和姿态的变化。

**为什么用 $$\tanh$$ 而不是 $$\operatorname{sgn}$$。** 测得的速度有噪声，每次换向都会过零。符号函数会在每次过零时把补偿从 $$+\alpha F_c$$ 整个跳到 $$-\alpha F_c$$，手上感觉就是一下"磕碰"。$$\tanh(v/\varepsilon)$$ 在 $$v = \varepsilon$$ 时达到终值的 76 %；我们把 $$\varepsilon$$ 从 0.05 降到 0.03 rad/s，是因为 J2 在开始推动时仍然发涩。

**为什么要死区。** 静止时速度估计的标准差约 0.007 rad/s，峰值可达 0.02 rad/s。没有死区时，这些噪声让 J2 的补偿在机械臂静止不动时来回跳 ±0.35 N·m（18:50 那次运行）。现在 $$\lvert v\rvert < 0.02$$ 时摩擦项为零，关节由静摩擦保持，这正是 (3.8) 所允许的。

**做不到的事。** 静止时补偿为零，所以手必须先克服完整的起动摩擦 $$F_s$$，关节才会动。在 J2 上这就是"起步发涩"。控制器无法预判这一推，因为驱动器测不到外力矩；这个信息只能来自关节力矩传感器或腕部六维力传感器。我们试过 25 Hz 的力矩抖动（叠加一个小的交变力矩让减速器保持微动），最后放弃了：低于起动摩擦时没有实际作用，高于它关节又会蠕动。

<p class="src"><span>scripts/impedance_test.py · (3.12) 中的摩擦项</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/impedance_test.py#L168-L178">L168–178 ↗</a></p>

```python
def friction_ff(v, friction, eps: float, alpha: float, deadband: float = 0.0) -> list:
    out = []
    for x, f in zip(v, friction):
        x = math.copysign(max(0.0, abs(x) - deadband), x)   # (3.12) 中的 v~
        out.append(alpha * f * math.tanh(x / eps))
    return out
```

<p class="src"><span>scripts/teach_controller.py · 重力项 (3.6) 与求和 (3.12)</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/teach_controller.py#L129-L131">L129–131</a> · <a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/teach_controller.py#L349-L351">L349–351 ↗</a></p>

```python
def g_hat(self, q) -> list:
    torques = self.model.holding_torque_from_lists(list(JOINTS), list(q))
    return it.clamp([s * torques[j] for s, j in zip(self.cfg["gravity_scale"], JOINTS)], self.cfg["max_torque"])

# _tick_drag 中：
fric = it.friction_ff(dq, self.cfg["friction"], self.cfg["eps"], drag["alpha"], self.cfg["deadband"])
tau = it.clamp([a + b + c for a, b, c in zip(self.g_hat(q), fric, wall)], self.cfg["max_torque"])
```

摩擦前馈用的是测得的速度。在轨迹跟踪控制器中会改用无噪声的指令速度；拖动示教没有指令，只能用测量值，死区就是为它的噪声付出的代价。

## 8. 小结
{: #summary}

| 量 | Remibot 五轴取值 | 配置位置 |
| --- | --- | --- |
| 重力模型 | URDF + link3 上 (0.04, 0, 0) 处 0.4 kg | `impedance_test.yaml` → `payloads` |
| 重力缩放 | (1, 1.10, 1.05, 1, 1) | `gravity_scale` |
| 库仑摩擦 $$F_c$$ | (0.51, 0.91, 0.41, 0.08, 0) N·m | `friction` |
| 补偿比例 $$\alpha$$ | 0.7 | `drag.friction_fraction` |
| 平滑 $$\varepsilon$$、死区 | 0.03 rad/s、0.02 rad/s | `friction_eps`、`friction_deadband` |
| 前馈限幅 | (4, 6, 4, 2, 1.5) N·m | `max_torque` |
{: .notation}

## 9. 练习
{: #exercises}

1. 结合图 1，解释为什么 home 姿态下的 $$\tau_2$$（仅 URDF，1.20 N·m）比 prep 姿态（0.61 N·m）大。两种姿态之间，哪些连杆离 J2 轴更近了？
2. 由 (3.4) 证明：当 J5 轴水平且 link5 质心位于轴线上时，$$g_5 \equiv 0$$。装上质心偏离轴线的夹爪后会怎样？
3. 用 `python3 scripts/gravity_model.py --q joint1=0,joint2=0.8,joint3=0.6,joint4=0,joint5=0` 计算某个姿态下的模型，再加上 `--payload link3:0.4:0.04,0,0` 算一次。在哪些姿态下附加质量对 $$\tau_3$$ 的影响最大？
4. 有同学提议取 $$\alpha = 1.0$$，理由是"扫描已经把 $$F_c$$ 测准了"。结合 (3.8) 和 ±0.15 N·m 的重复精度，描述如果真实 $$F_c$$ 是 0.80 N·m，松手后的 J2 会怎样。
5. 如果摩擦随角度变化（比如减速器某处偏紧），但在该角度下两个方向相同，为什么 (3.10) 仍然能给出正确的重力？

## 参考文献
{: #references}

- K. M. Lynch, F. C. Park, *Modern Robotics: Mechanics, Planning, and Control*, Cambridge University Press, 2017，第 8 章（动力学）。[免费预印本](http://hades.mech.northwestern.edu/index.php/Modern_Robotics)
- B. Siciliano, L. Sciavicco, L. Villani, G. Oriolo, *Robotics: Modelling, Planning and Control*, Springer, 2009，第 7、8 章。
- R. Featherstone, *Rigid Body Dynamics Algorithms*, Springer, 2008（RNEA 及其推导）。
- H. Olsson, K. J. Åström, C. Canudas de Wit, M. Gäfvert, P. Lischinsky, "Friction models and friction compensation", *European Journal of Control* 4(3), 1998.
- B. Armstrong-Hélouvry, P. Dupont, C. Canudas de Wit, "A survey of models, analysis tools and compensation methods for the control of machines with friction", *Automatica* 30(7), 1994.
- W. Khalil, E. Dombre, *Modeling, Identification and Control of Robots*, Hermes Penton, 2002（基参数与辨识）。
- [Pinocchio 文档](https://stack-of-tasks.github.io/pinocchio/) · [重力与摩擦实验报告（2026-12-02）](../gravity-report_CN/)
