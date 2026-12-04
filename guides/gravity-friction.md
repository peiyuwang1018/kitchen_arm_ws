---
layout: handbook
lang: en
translation_key: gravity-friction
title: Gravity and friction compensation
nav_title: "Gravity & friction"
summary: Where a joint's holding torque comes from, how to compute it from a URDF, how to measure friction, and how Remibot turns both into a feedforward torque.
section: Learning
subgroup: principles
math: true
nav_order: 10
permalink: /guides/gravity-friction/
---

<ul class="chapter-map">
<li class="cm-pre"><strong>Prerequisites</strong><a href="../inverse-kinematics/">Inverse kinematics</a> (forward kinematics and the Jacobian); reading a URDF.</li>
<li class="cm-learn"><strong>You will learn</strong>The static part of the equation of motion, gravity as a potential-energy gradient, friction models and how to identify them.</li>
<li class="cm-code"><strong>Code</strong><code>scripts/gravity_model.py</code>, <code>friction_sweep_test.py</code>, <code>impedance_test.py</code>, <code>teach_controller.py</code></li>
<li class="cm-next"><strong>Next chapter</strong><a href="../impedance-control/">Impedance control on MAB drives</a></li>
</ul>

A motor that holds an arm still is not idle. It supplies a torque at every joint that exactly cancels what gravity does to the links behind that joint, plus whatever friction is needed to keep the gearbox from slipping. In position mode the drive finds that torque by itself: the position error grows until the integral and proportional terms produce enough current. Compensation means computing the torque from a model and sending it in advance, so the feedback loop only has to correct what the model got wrong. That is what lets a joint become soft (low stiffness) without sagging, and it is the basis of drag teaching.

The two previous chapters were about where the arm should go. From here on the question is which torques get it there and hold it. This chapter derives the gravity torque from first principles, walks through its implementation in `gravity_model.py`, and then treats friction: how it shows up in measurements, how we identified it on 2 December, and how much of it we dare to cancel.

## 1. The joint-space equation of motion
{: #eom}

For a serial arm with $$n$$ joints and joint angles $$\mathbf q \in \R^n$$, the torques the motors must supply are

$$
\boldsymbol\tau = \mathbf M(\mathbf q)\,\ddot{\mathbf q} + \mathbf C(\mathbf q,\dot{\mathbf q})\,\dot{\mathbf q} + \mathbf g(\mathbf q) + \boldsymbol\tau_f(\dot{\mathbf q}) - \mathbf J(\mathbf q)\T \mathbf F_{\text{ext}} \tag{3.1}
$$

| Symbol | Meaning | Unit |
| --- | --- | --- |
| $$\mathbf q,\ \dot{\mathbf q},\ \ddot{\mathbf q}$$ | joint angles, velocities, accelerations | rad, rad/s, rad/s² |
| $$\mathbf M(\mathbf q)$$ | joint-space inertia matrix, symmetric positive definite | kg·m² |
| $$\mathbf C(\mathbf q,\dot{\mathbf q})\dot{\mathbf q}$$ | Coriolis and centrifugal torques, quadratic in velocity | N·m |
| $$\mathbf g(\mathbf q)$$ | gravity torque, the torque needed to hold the arm at rest | N·m |
| $$\boldsymbol\tau_f$$ | friction in the joint and transmission | N·m |
| $$\mathbf J\T\mathbf F_{\text{ext}}$$ | joint torque produced by an external wrench at the tool (a hand, a contact) | N·m |
{: .notation}

Each term has a different character. $$\mathbf M\ddot{\mathbf q}$$ matters only while accelerating. $$\mathbf C\dot{\mathbf q}$$ grows with the square of speed; at the 0.1–0.8 rad/s of a hand-guided arm it is small. $$\mathbf g(\mathbf q)$$ depends only on the pose and is present even when nothing moves. $$\boldsymbol\tau_f$$ depends on the direction of motion and, at rest, is not a single number at all (section 5).

For a slow arm the dominant terms are therefore $$\mathbf g$$ and $$\boldsymbol\tau_f$$. A controller that knows these two can feed them forward and leave the rest to feedback.

> **In Remibot.** The drives report an estimated output torque in `/md/joint_states.effort`. When the arm is still, this is $$\mathbf g(\mathbf q)$$ plus some friction torque somewhere inside the friction band. All holding tests in the [gravity report](../gravity-report/) are built around separating these two.
{: .remibot}

## 2. Gravity as the gradient of potential energy
{: #gravity}

Let link $$i$$ have mass $$m_i$$ and centre of mass $$\mathbf c_i(\mathbf q)$$ in the base frame, and let gravity be $$\mathbf g_0 = (0,0,-9.81)\ \text{m/s}^2$$. The potential energy of the arm is

$$
V(\mathbf q) = -\sum_i m_i\,\mathbf g_0\T \mathbf c_i(\mathbf q). \tag{3.2}
$$

In a static pose the motor torques do no net work under a small virtual displacement $$\delta\mathbf q$$, so $$\boldsymbol\tau\T\delta\mathbf q = \delta V$$, which gives

<div class="key-eq" markdown="1">

$$
g_j(\mathbf q) = \frac{\partial V}{\partial q_j} = -\sum_i m_i\,\mathbf g_0\T \frac{\partial \mathbf c_i}{\partial q_j}. \tag{3.3}
$$

The holding torque of joint $$j$$ is the slope of the potential energy along that joint.
</div>

For a revolute joint with origin $$\mathbf o_j$$ and unit axis $$\mathbf z_j$$ (both in the base frame), turning the joint by $$\delta q_j$$ rotates every point behind it about that axis. A point $$\mathbf c$$ in the joint's subtree $$\mathcal S(j)$$ moves by $$\delta\mathbf c = \mathbf z_j \times (\mathbf c - \mathbf o_j)\,\delta q_j$$; points in front of the joint do not move. Substituting into (3.3):

<div class="key-eq" markdown="1">

$$
g_j(\mathbf q) = -\sum_{i\in\mathcal S(j)} m_i\,\big(\mathbf z_j \times (\mathbf c_i - \mathbf o_j)\big)\cdot \mathbf g_0 . \tag{3.4}
$$

This is the formula in `holding_torque_from_lists`. It needs only forward kinematics: no inertia tensors, no velocities.
</div>

Three consequences are worth checking against intuition.

1. **A vertical axis carries no gravity.** For J1, $$\mathbf z_1 \parallel \mathbf g_0$$, so $$(\mathbf z_1\times\mathbf r)\cdot\mathbf g_0 = 0$$ for every $$\mathbf r$$. Remibot's J1 holding torque is zero in every pose. Any torque you measure on J1 at rest is friction or a cable.
2. **Only the total mass and combined centre of mass behind a joint matter.** Using the triple product, $$g_j = -\mathbf z_j\cdot\big((\mathbf c_{\mathcal S}-\mathbf o_j)\times m_{\mathcal S}\mathbf g_0\big)$$, where $$m_{\mathcal S}$$ and $$\mathbf c_{\mathcal S}$$ are the mass and centre of mass of the whole subtree. For a horizontal axis this is the familiar weight × horizontal lever arm.
3. **The gravity torque is linear in the mass parameters.** Writing $$m_i$$ and $$m_i\mathbf c_i^{(i)}$$ (first moments in the link frames) as a parameter vector $$\boldsymbol\pi$$, (3.4) becomes $$\mathbf g(\mathbf q) = \mathbf Y(\mathbf q)\,\boldsymbol\pi$$. Unknown masses can therefore be fitted with ordinary least squares from torques measured in many poses. This is how the missing 0.4 kg on the forearm was found (section 4).

<figure class="tfig narrow">
<img src="{{ '/assets/tutorials/gravity-lever-arms.svg' | relative_url }}" alt="Side view of Remibot at the prep pose with the centre of mass of each link behind J2, a downward weight arrow at each, and dashed horizontal lever arms measured from the J2 axis.">
<figcaption><b>Figure 1.</b> Gravity on J2 at the prep pose. Each link's weight acts at its centre of mass; its contribution to \(\tau_2\) is the weight times the horizontal distance from the J2 axis. The upper arm and forearm lie behind J2 and pull it backwards; the wrist lies in front and partly cancels them.</figcaption>
</figure>

### A worked example at the prep pose
{: #prep-example}

At prep ($$\mathbf q = (0,\ 0.471,\ 0.436,\ 0.035,\ 0)$$) the J2 axis is $$\mathbf z_2 = (0,1,0)$$. For a point at horizontal offset $$\ell$$ and height $$h$$ relative to the joint, $$\mathbf z_2\times(\ell,0,h) = (h,0,-\ell)$$, and the dot product with $$\mathbf g_0$$ is $$\ell g$$. So each link contributes $$-m_i g\,\ell_i$$:

| Link | Mass (kg) | $$\ell_i$$ (m) | Contribution to $$\tau_2$$ (N·m) |
| --- | --- | --- | --- |
| link2 (upper arm) | 0.538 | −0.097 | +0.512 |
| link3 (forearm, URDF) | 0.387 | −0.059 | +0.222 |
| link3, fitted extra mass | 0.400 | −0.108 | +0.423 |
| link4 | 0.135 | +0.058 | −0.077 |
| link5 | 0.062 | +0.074 | −0.045 |
| **Sum** | | | **+1.035** |

The URDF alone gives 0.613 N·m; with the fitted point mass it is 1.035 N·m, and with the empirical scale of 1.10 that the impedance tests settled on, 1.139 N·m. The positive sign means the drive must push J2 in its positive direction (forwards) to stop the mass behind it from tipping the arm back.

## 3. Computing it from a URDF
{: #implementation}

A URDF describes a tree of links connected by joints. Each joint has a fixed origin transform from its parent link (`<origin xyz rpy>`) and an axis in its own frame (`<axis>`). Forward kinematics, as in (1.1) of the [IK chapter](../inverse-kinematics/#fk), composes them from the root outwards:

$$
\mathbf T_{\text{child}} = \mathbf T_{\text{parent}}\;\mathbf T_{\text{origin}}\;\begin{pmatrix}\mathbf R(\mathbf a, q) & \mathbf 0\\ \mathbf 0\T & 1\end{pmatrix}, \qquad \mathbf R(\mathbf a,q) = \mathbf I + \sin q\,[\mathbf a]_\times + (1-\cos q)\,[\mathbf a]_\times^2 \tag{3.5}
$$

where $$\mathbf R(\mathbf a, q)$$ is Rodrigues' rotation about the unit axis $$\mathbf a$$. The joint origin in the base frame is the translation of $$\mathbf T_{\text{parent}}\mathbf T_{\text{origin}}$$, and the axis in the base frame is its rotation applied to $$\mathbf a$$. That is all (3.4) needs.

<p class="src"><span>scripts/gravity_model.py · forward kinematics</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/gravity_model.py#L277-L294">L277–294 ↗</a></p>

```python
# abridged
for spec in self.chain.joints:                       # parents before children
    p_parent, r_parent = link_pose[spec.parent]
    p_joint = _add(p_parent, _matvec(r_parent, spec.origin_xyz))
    r_joint = _matmul(r_parent, rpy_matrix(*spec.origin_rpy))
    if spec.joint_type in MOVABLE_TYPES:
        axis_world = _matvec(r_joint, spec.axis)       # z_j in base_link
        joint_frames[spec.name] = (p_joint, axis_world) # o_j, z_j
        r_child = _matmul(r_joint, axis_angle_matrix(spec.axis, q[spec.name]))
    else:
        r_child = r_joint
    link_pose[spec.child] = (p_joint, r_child)
```

<p class="src"><span>scripts/gravity_model.py · equation (3.4)</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/gravity_model.py#L353-L368">L353–368 ↗</a></p>

```python
for name in self.joint_names:
    origin, axis = joint_frames[name]               # o_j, z_j
    subtree = self._descendants[name]               # S(j)
    tau = 0.0
    for link, mass, com in points:                  # c_i in base_link
        if link in subtree:
            tau -= mass * _dot(_cross(axis, _sub(com, origin)), self.g_base)
    torques[name] = tau
```

`g_base` is $$\mathbf g_0$$ expressed in `base_link`, which allows a tilted base (`base_rpy`). The module uses only the Python standard library, so it runs on the lab PC, on a Mac and in CI without ROS.

**Two independent checks.** The offline tests compare (3.4) with a central-difference derivative of `potential_energy`, which is (3.3) evaluated numerically. A second check uses [Pinocchio](https://github.com/stack-of-tasks/pinocchio), a C++ rigid-body dynamics library: `pinocchio.computeGeneralizedGravity(model, data, q)` evaluates $$\mathbf g(\mathbf q)$$ with the recursive Newton–Euler algorithm at zero velocity and acceleration. On 500 random poses of the Remibot URDF the two implementations agree to $$9\times10^{-16}$$ N·m, which is floating-point rounding.

> **Where Pinocchio is used.** Only in the console's MuJoCo software-in-the-loop controller (`kitchen_qt/ui/widgets/sim_controllers.py`, `PinocchioGravityCompController`), and only if the `pin` package is installed. The hardware path uses `gravity_model.py`: for the static term the results are identical and it avoids a compiled dependency on the lab PC. Pinocchio becomes worth it once we need $$\mathbf M(\mathbf q)$$, $$\mathbf C$$ or Jacobians at control rate, for example for full inverse dynamics on the six-axis arm. `docs/architecture.md` lists that as planned.
{: .remibot}

### Beyond statics: recursive Newton–Euler
{: #rnea}

Equation (3.4) is the zero-velocity, zero-acceleration case of inverse dynamics. The general algorithm (recursive Newton–Euler, RNEA) makes two passes over the tree. Outwards, it propagates each link's angular velocity, angular acceleration and linear acceleration from its parent, adding the joint's contribution. Inwards, it computes the force and moment each link needs ($$m\,\mathbf a_c$$ and $$\mathbf I\boldsymbol\alpha + \boldsymbol\omega\times\mathbf I\boldsymbol\omega$$), adds what its children transmit, and projects the moment onto the joint axis. Setting the base acceleration to $$-\mathbf g_0$$ adds gravity to every link at once. The cost is linear in the number of links, which is why libraries such as Pinocchio and KDL use it. For Remibot's slow motions the extra terms are below the friction level (section 6.1), so the static model is enough.

## 4. When the model is wrong
{: #model-error}

The URDF is exported from CAD. It contains the printed parts and the actuators as modelled, but not the cables, connectors and screws, and the masses of printed parts depend on infill. The two-sided holding test of 2 December measured J2 at about $$1.45\times$$ the URDF model plus 0.22 N·m, and J3 at about $$1.3\times$$.

Property 3 of section 2 says how to fix this. Missing mass anywhere on the forearm adds a term that is linear in the unknown mass and first moment. The simplest model that explained both joints was one extra point mass of 0.4 kg on link3 at $$(0.04, 0, 0)$$ m in the link frame; it reduced the RMS error of the holding test from 0.24 to 0.07 N·m. The stage-A impedance runs then put the remaining ratio at 1.10 for J2 and 1.05 for J3, which are applied as scale factors:

$$
\hat{\mathbf g}(\mathbf q) = \operatorname{diag}(\mathbf s)\;\mathbf g_{\text{URDF}+0.4\,\text{kg}}(\mathbf q), \qquad \mathbf s = (1,\ 1.10,\ 1.05,\ 1,\ 1). \tag{3.6}
$$

The scale factors are a pragmatic patch: a scale multiplies the whole torque curve, whereas a real missing mass would change its shape with the pose. Over the poses we use, the two are indistinguishable at the ±0.15 N·m repeatability of the test. When the six-axis arm is built, the cleaner route is to weigh parts, update the URDF, and identify the remaining base parameters by least squares over many poses.

## 5. Friction
{: #friction}

Friction is the torque that opposes relative motion inside the joint: in gear meshes, bearings, seals and, for J1, the timing belt. The standard model components are:

$$
\tau_f(v) = \underbrace{F_c\,\operatorname{sgn}(v)}_{\text{Coulomb}} + \underbrace{F_v\,v}_{\text{viscous}} + \underbrace{(F_s-F_c)\,e^{-(v/v_s)^2}\operatorname{sgn}(v)}_{\text{Stribeck}}, \qquad \lvert\tau_f(0)\rvert \le F_s. \tag{3.7}
$$

| Symbol | Meaning | Remibot value |
| --- | --- | --- |
| $$F_c$$ | Coulomb (kinetic) friction, independent of speed | J1 0.51, J2 0.91, J3 0.41, J4 0.08 N·m |
| $$F_v$$ | viscous coefficient | ≈ 0 between 0.05 and 0.3 rad/s |
| $$F_s$$ | static (breakaway) friction, $$F_s \ge F_c$$ | not measured directly; J1 held 0.65 N·m without gravity |
| $$v_s$$ | Stribeck velocity, where friction drops from $$F_s$$ to $$F_c$$ | not identified |
{: .notation}

The last condition in (3.7) is the important one at rest. A stationary joint can transmit any friction torque up to $$F_s$$ in either direction. If the motor supplies $$\tau$$, the joint stays still as long as

$$
g(\mathbf q) - F_s \;\le\; \tau \;\le\; g(\mathbf q) + F_s. \tag{3.8}
$$

A holding measurement therefore returns a value somewhere inside a band of width $$2F_s$$, and which value you get depends on how the joint arrived. This is why the first single-direction holding test reported J2 at 3.6 times the model: it had approached from one side and read the top of the band.

<figure class="tfig">
<img src="{{ '/assets/tutorials/friction-models.svg' | relative_url }}" alt="Left: friction torque against velocity for a Coulomb model, Coulomb plus viscous, and with a Stribeck peak at low speed. Right: for J2, the identified Coulomb friction of 0.91 N·m as a step, the smooth compensation 0.7 times 0.91 times tanh of v over 0.03, and the same curve with a 0.02 rad/s deadband, which is flat at zero near rest.">
<figcaption><b>Figure 2.</b> Left: the components of (3.7), with illustrative values. Right: what Remibot actually feeds forward on J2, compared with the identified Coulomb friction. The compensation stays below the real friction at every speed, and is zero inside the ±0.02 rad/s deadband.</figcaption>
</figure>

## 6. Identifying friction with constant-speed sweeps
{: #identification}

Drive joint $$j$$ alone through the same range twice, once upwards at speed $$+v$$ and once downwards at $$-v$$, and record the drive torque. At the same angle $$q$$, during the constant-speed part,

$$
\tau_{\uparrow}(q) = g(q) + \tau_f(+v), \qquad \tau_{\downarrow}(q) = g(q) + \tau_f(-v). \tag{3.9}
$$

If friction is symmetric, $$\tau_f(-v) = -\tau_f(v)$$, then

<div class="key-eq" markdown="1">

$$
g(q) = \tfrac12\big(\tau_{\uparrow}(q) + \tau_{\downarrow}(q)\big), \qquad \tau_f(v) = \tfrac12\big(\tau_{\uparrow}(q) - \tau_{\downarrow}(q)\big). \tag{3.10}
$$

Sum and difference separate the two unknowns without trusting the gravity model.
</div>

### 6.1 Why the dynamic terms drop out
{: #sweep-dynamics}

At constant speed $$\ddot q_j = 0$$, so $$\mathbf M\ddot{\mathbf q}$$ vanishes on the joint being swept (the other joints are held, so their accelerations are zero too). The velocity term on joint $$j$$ is $$\sum_{k,l} c_{jkl}\dot q_k \dot q_l$$; with only $$\dot q_j \neq 0$$ it reduces to $$c_{jjj}\dot q_j^2$$, where the Christoffel symbol is $$c_{jjj} = \tfrac12\,\partial M_{jj}/\partial q_j$$. $$M_{jj}$$ is the inertia of the subtree about joint $$j$$'s own axis, and rotating a rigid body about an axis does not change its inertia about that axis, so $$c_{jjj} = 0$$. A single-joint sweep at constant speed therefore measures exactly $$g + \tau_f$$, up to the ramps at both ends, which the script discards (`STEADY_MARGIN`).

### 6.2 What the script does
{: #sweep-script}

`friction_sweep_test.py` runs trapezoidal profiles at 0.05, 0.1, 0.2 and 0.3 rad/s, bins the steady samples by angle (0.05 rad bins), applies (3.10) bin by bin, and fits a line in speed:

$$
\hat\tau_f(v) = F_c + F_v\,v \quad\text{(least squares over the speeds)}. \tag{3.11}
$$

<p class="src"><span>scripts/friction_sweep_test.py · per-joint analysis</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/friction_sweep_test.py#L273-L303">L273–303 ↗</a></p>

```python
for key in sorted(set(bins_up) & set(bins_down)):    # angle bins seen in both directions
    tu = _mean(s.tau for s in bins_up[key])
    td = _mean(s.tau for s in bins_down[key])
    q_mean = tuple(_mean(s.q[k] for s in bins_up[key] + bins_down[key]) for k in range(5))
    g_hat = model_tau(q_mean)
    f_sym.append(0.5 * (tu - td))                    # (3.10), friction
    f_up.append(tu - g_hat)                          # per direction, needs the model
    f_down.append(g_hat - td)
    g_pairs.append((g_hat, 0.5 * (tu + td)))         # (3.10), gravity vs model
...
fits = [fit_line(speeds, [row[col] for row in usable]) for col in (1, 2, 3)]   # (3.11)
scale = sum(g * m for g, m in g_pairs) / denom if denom > 1e-9 and load >= 0.3 else math.nan
```

The gravity half of (3.10) is compared with the model as a ratio fitted through the origin, $$\hat s = \sum g\,m / \sum g^2$$. That gave 1.86 on J2 and 1.31 on J3 against the plain URDF, consistent with the holding test.

<figure class="tfig narrow">
<img src="{{ '/assets/tutorials/friction-sweep-principle.svg' | relative_url }}" alt="J2 torque against J2 angle. The upward-sweep curve lies 0.91 N·m above the gravity curve and the downward curve 0.91 N·m below; the shaded band between them is twice the Coulomb friction. A dashed grey curve shows the smaller plain-URDF gravity.">
<figcaption><b>Figure 3.</b> The sweep principle on J2, drawn with the current gravity model and the identified \(F_c\). The midline of the two sweeps is gravity; half the gap is friction. The plain URDF (dashed) lies well below the midline, which is the model error of section 4.</figcaption>
</figure>

**Results of 2 December** ([report, 7.2](../gravity-report/#sweep-all)): all four joints showed Coulomb friction only. The friction did not grow between 0.05 and 0.3 rad/s ($$\lvert F_v\rvert < 0.05$$ N·m·s/rad), so the feedforward needs one number per joint. J2's 0.91 N·m is about as large as its gravity torque at prep, which is why J2 felt the heaviest in every drag test.

## 7. From identification to compensation
{: #compensation}

The feedforward torque sent to each drive is

<div class="key-eq" markdown="1">

$$
\tau_{\text{ff}} = \operatorname{clamp}\Big(\hat g(\mathbf q) + \alpha\,\hat F_c \tanh\!\big(\tilde v/\varepsilon\big) + \tau_{\text{wall}}(\mathbf q),\ \pm\tau_{\max}\Big) \tag{3.12}
$$

$$
\tilde v = \operatorname{sgn}(v)\,\max\big(0,\ \lvert v\rvert - v_{\text{dead}}\big)
$$

$$\alpha = 0.7$$, $$\varepsilon = 0.03$$ rad/s, $$v_{\text{dead}} = 0.02$$ rad/s; $$\tau_{\text{wall}}$$ is the soft range limit of the next chapter.
</div>

Each choice in (3.12) answers a specific failure.

**Why $$\alpha < 1$$.** Friction is the only term in (3.1) that always removes energy: its power $$\tau_f v$$ is never negative. The net friction the hand feels after compensation is $$F_c\operatorname{sgn}(v) - \alpha F_c\tanh(\tilde v/\varepsilon)$$. As long as the compensation is smaller than the real friction at every speed, the net torque still opposes motion and the joint cannot accelerate on its own. With $$\alpha = 1$$ and an overestimated $$\hat F_c$$, the sign flips and the controller pushes the joint along the direction it is already moving: a released arm would drift away. A 30 % margin covers the ±0.15 N·m uncertainty of the identification and the friction changing with temperature and pose.

**Why $$\tanh$$ instead of $$\operatorname{sgn}$$.** The measured velocity is noisy and passes through zero at every reversal. A sign function would switch the full compensation from $$+\alpha F_c$$ to $$-\alpha F_c$$ at every zero crossing, which is felt as a knock. $$\tanh(v/\varepsilon)$$ reaches 76 % of its final value at $$v = \varepsilon$$; we lowered $$\varepsilon$$ from 0.05 to 0.03 rad/s because J2 still felt sticky when a push started.

**Why a deadband.** At rest the velocity estimate has a standard deviation of about 0.007 rad/s with peaks of 0.02 rad/s. Without the deadband, that noise switched J2's compensation by ±0.35 N·m while the arm was standing still (run 18:50). Inside $$\lvert v\rvert < 0.02$$ the friction term is now zero and the joint is held by static friction, which is what (3.8) allows.

**What it cannot do.** At rest the compensation is zero, so the hand has to overcome the full breakaway friction $$F_s$$ before anything moves. On J2 that is the "sticky start". The controller cannot anticipate the push because the drives measure no external torque; the information would have to come from a joint torque sensor or a wrist force/torque sensor. A 25 Hz torque dither (adding a small alternating torque to keep the gearbox moving) was tried and dropped: below the breakaway level it did nothing useful, and above it the joint would creep.

<p class="src"><span>scripts/impedance_test.py · friction term of (3.12)</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/impedance_test.py#L168-L178">L168–178 ↗</a></p>

```python
def friction_ff(v, friction, eps: float, alpha: float, deadband: float = 0.0) -> list:
    out = []
    for x, f in zip(v, friction):
        x = math.copysign(max(0.0, abs(x) - deadband), x)   # v~ in (3.12)
        out.append(alpha * f * math.tanh(x / eps))
    return out
```

<p class="src"><span>scripts/teach_controller.py · gravity term (3.6) and the sum (3.12)</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/teach_controller.py#L129-L131">L129–131</a> · <a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/teach_controller.py#L349-L351">L349–351 ↗</a></p>

```python
def g_hat(self, q) -> list:
    torques = self.model.holding_torque_from_lists(list(JOINTS), list(q))
    return it.clamp([s * torques[j] for s, j in zip(self.cfg["gravity_scale"], JOINTS)], self.cfg["max_torque"])

# in _tick_drag:
fric = it.friction_ff(dq, self.cfg["friction"], self.cfg["eps"], drag["alpha"], self.cfg["deadband"])
tau = it.clamp([a + b + c for a, b, c in zip(self.g_hat(q), fric, wall)], self.cfg["max_torque"])
```

The friction feedforward uses the measured velocity. In a trajectory-tracking controller one would use the commanded velocity instead, which is noise-free; in drag teaching there is no command, so the measurement is the only choice, and the deadband pays for its noise.

## 8. Summary
{: #summary}

| Quantity | Remibot five-axis value | Where it is set |
| --- | --- | --- |
| Gravity model | URDF + 0.4 kg at (0.04, 0, 0) on link3 | `impedance_test.yaml` → `payloads` |
| Gravity scale | (1, 1.10, 1.05, 1, 1) | `gravity_scale` |
| Coulomb friction $$F_c$$ | (0.51, 0.91, 0.41, 0.08, 0) N·m | `friction` |
| Compensated fraction $$\alpha$$ | 0.7 | `drag.friction_fraction` |
| Smoothing $$\varepsilon$$, deadband | 0.03 rad/s, 0.02 rad/s | `friction_eps`, `friction_deadband` |
| Feedforward clamp | (4, 6, 4, 2, 1.5) N·m | `max_torque` |
{: .notation}

## 9. Exercises
{: #exercises}

1. Using Figure 1, explain why $$\tau_2$$ at home (1.20 N·m, URDF only) is larger than at prep (0.61 N·m). Which links move closer to the J2 axis between the two poses?
2. Show from (3.4) that $$g_5 \equiv 0$$ when J5's axis is horizontal and link5's centre of mass lies on that axis. What changes when a gripper with an off-axis centre of mass is mounted?
3. Evaluate the model at a pose of your choice with `python3 scripts/gravity_model.py --q joint1=0,joint2=0.8,joint3=0.6,joint4=0,joint5=0`, once as is and once with `--payload link3:0.4:0.04,0,0`. At which poses does the payload change $$\tau_3$$ most?
4. A colleague proposes $$\alpha = 1.0$$ because "the sweep measured $$F_c$$ exactly". Using (3.8) and the ±0.15 N·m repeatability, describe what a released J2 would do if the true $$F_c$$ were 0.80 N·m.
5. Why does (3.10) still give the right gravity if friction depends on the angle (for example a tight spot in the gearbox), as long as it is the same in both directions at that angle?

## References
{: #references}

- K. M. Lynch, F. C. Park, *Modern Robotics: Mechanics, Planning, and Control*, Cambridge University Press, 2017, ch. 8 (dynamics). [Free preprint](http://hades.mech.northwestern.edu/index.php/Modern_Robotics)
- B. Siciliano, L. Sciavicco, L. Villani, G. Oriolo, *Robotics: Modelling, Planning and Control*, Springer, 2009, ch. 7 (dynamics) and 8.
- R. Featherstone, *Rigid Body Dynamics Algorithms*, Springer, 2008 (RNEA and its derivation).
- H. Olsson, K. J. Åström, C. Canudas de Wit, M. Gäfvert, P. Lischinsky, "Friction models and friction compensation", *European Journal of Control* 4(3), 1998.
- B. Armstrong-Hélouvry, P. Dupont, C. Canudas de Wit, "A survey of models, analysis tools and compensation methods for the control of machines with friction", *Automatica* 30(7), 1994.
- W. Khalil, E. Dombre, *Modeling, Identification and Control of Robots*, Hermes Penton, 2002 (base parameters and identification).
- [Pinocchio documentation](https://stack-of-tasks.github.io/pinocchio/) · [Gravity and friction report, 2 Dec 2026](../gravity-report/)
