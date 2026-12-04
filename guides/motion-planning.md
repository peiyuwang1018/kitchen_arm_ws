---
layout: handbook
lang: en
translation_key: motion-planning
title: Motion planning in MoveIt
nav_title: "Motion planning"
summary: From a goal to a collision-free, timed trajectory. Configuration space, sampling-based and optimising planners, why planning fails, Cartesian paths and constraints, time parameterisation, and how Remibot's MoveIt configuration is put together.
section: Learning
subgroup: principles
math: true
nav_order: 9
permalink: /guides/motion-planning/
---

<ul class="chapter-map">
<li class="cm-pre"><strong>Prerequisites</strong><a href="../inverse-kinematics/">Inverse kinematics</a>; basic graph search.</li>
<li class="cm-learn"><strong>You will learn</strong>Configuration space, RRT-Connect and its relatives, CHOMP and Pilz, how constraints and Cartesian paths work, what time parameterisation does, and how to read MoveIt failures.</li>
<li class="cm-code"><strong>Code</strong><code>kitchen_arm_moveit_config/</code>, <code>system_state_manager.py</code>, <code>joy_arm_control.py</code>, <code>trajectory_bridge.py</code></li>
<li class="cm-next"><strong>Next chapter</strong><a href="../gravity-friction/">Gravity and friction compensation</a>: from where the arm goes to what holds it there</li>
</ul>

IK answers "which joint angles put the tool there". It says nothing about how to get there. Interpolating the joint angles in a straight line from start to goal is the simplest answer and often a bad one: the line can pass through the table, through the pot or through the robot itself. Motion planning finds a path that does not, and time parameterisation turns that path into a trajectory the controllers can follow.

The three problems are worth keeping apart, because they fail for different reasons:

| Stage | Input → output | Typical failure |
| --- | --- | --- |
| Path planning | start and goal configuration → collision-free path $$\mathbf q(s),\ s\in[0,1]$$ | no path found in time; goal invalid |
| Time parameterisation | path → trajectory $$\mathbf q(t)$$ within velocity and acceleration limits | missing or wrong limits |
| Execution | trajectory → motor commands, tracking | controller rejects the start; tracking error |
{: .notation}

## 1. Configuration space
{: #cspace}

The configuration space $$\mathcal C$$ is the set of all joint vectors; for Remibot a five-dimensional box given by the joint limits. A configuration is *in collision* if the robot, placed at it, intersects itself or an object in the world. These configurations form the obstacle region $$\mathcal C_{\text{obs}}$$, and the rest is the free space $$\mathcal C_{\text{free}}$$. A path is valid if it lies entirely in $$\mathcal C_{\text{free}}$$.

The difficulty is that $$\mathcal C_{\text{obs}}$$ is never constructed. A simple box on the table becomes, in joint space, a curved region whose shape depends on every link. Planners only ever ask a yes/no question, "is this configuration free?", which the collision checker (FCL in MoveIt) answers by placing the link meshes and testing them against each other and against the world objects. Pairs listed as `disable_collisions` in the SRDF are skipped; for Remibot those are adjacent links and pairs the Setup Assistant found never touching.

<figure class="tfig">
<img src="{{ '/assets/tutorials/cspace-rrt.svg' | relative_url }}" alt="Left: a two-dimensional slice of Remibot's configuration space over q2 and q3, with grey regions where the arm hits the table, a beige band where the forearm comes too close to the upper arm, and red regions where it hits a pot. A light tree from RRT-Connect, a blue path from a start point in the lower middle to a goal pocket among the red regions, and a dashed shortcut path. Right: the same motion drawn as a series of arm poses in the arm plane, swinging up and over the pot wall into the pot.">
<figcaption><b>Figure 1.</b> A two-dimensional slice of \(\mathcal C\) (J1 at 0, J4 fixed at 0.035), computed from the URDF link frames with the links as line segments, a 6 cm tool, a table at \(z = 0\) and a hollow pot. The beige band is J3 below 0.20 rad, where the mesh check found the forearm within 34 mm of the upper arm. RRT-Connect found the blue path; shortcutting reduced it to the dashed one. Right: the shortcut path in the arm plane. In \(\mathcal C\) the pot becomes several disconnected curved regions.</figcaption>
</figure>

Continuous motion has to be checked too, not only the end points. MoveIt checks a path segment by sampling states along it at a resolution set by `longest_valid_segment_fraction` (a fraction of the largest extent of $$\mathcal C$$). A thin obstacle between two samples is missed, which is one reason to add padding to collision objects.

## 2. Sampling-based planners
{: #sampling}

Instead of building $$\mathcal C_{\text{free}}$$, sampling-based planners build a graph of free configurations connected by free straight-line segments, and search it.

**RRT-Connect**, MoveIt's default, grows two trees, one from the start and one from the goal:

1. Sample a random configuration $$\mathbf q_{\text{rand}}$$.
2. *Extend* tree A one step of length $$\eta$$ from its nearest node towards $$\mathbf q_{\text{rand}}$$, if the step is free.
3. *Connect*: repeatedly extend tree B towards the new node of tree A until it reaches it or hits an obstacle.
4. If they met, the path is found. Otherwise swap the roles of A and B and repeat.

The greedy connect step is what makes it fast in open space; random sampling is what lets it find its way around obstacles. Figure 1 shows the result on the two-dimensional slice.

| Planner (OMPL name) | Idea | When to use it |
| --- | --- | --- |
| RRTConnect | two trees, greedy connection | default; fast single queries |
| RRT | one tree | rarely better than RRTConnect |
| PRM, LazyPRM | random roadmap reused across queries | many queries in the same static scene |
| RRT\*, PRM\* | rewires the tree for shorter paths; uses the whole time budget | when path length matters more than planning time |
| BiTRRT, TRRT | tree growth guided by a cost (e.g. clearance) | prefer paths away from obstacles |
| KPIECE, BKPIECE, EST | exploration guided by a projection of $$\mathcal C$$ | hard, cluttered spaces |
{: .notation}

Common properties:

- **Probabilistically complete.** If a path exists, the probability of finding it goes to one as the planning time grows. They can never prove that no path exists, so a failure only means "not found within `allowed_planning_time`".
- **Random results.** Two plans for the same request differ. `num_planning_attempts` runs several planners in parallel and keeps the best.
- **Jagged raw paths.** The raw path follows the tree. MoveIt simplifies it (shortcutting, removing waypoints, B-spline smoothing) before returning it, which is where most of the visible path quality comes from.
- **Narrow passages are hard.** A passage that occupies a small fraction of $$\mathcal C$$ is rarely sampled. Reaching into the pot is such a passage: the goal pocket in Figure 1 is reachable only through a thin gap in $$q_2$$–$$q_3$$.

## 3. Optimising and deterministic planners
{: #other-planners}

A different family starts from an initial trajectory, often the straight line in joint space, and improves it by minimising a cost that combines smoothness and distance to obstacles:

$$
\min_{\mathbf q_{1..N}}\ \sum_k \big\lVert\mathbf q_{k+1} - 2\mathbf q_k + \mathbf q_{k-1}\big\rVert^2 + w\sum_k c_{\text{obs}}(\mathbf q_k). \tag{2.1}
$$

- **CHOMP** minimises (2.1) by covariant gradient descent, using a precomputed distance field of the scene.
- **STOMP** samples noisy variations of the trajectory and keeps the weighted best, so it needs no gradient and can use any cost.
- **TrajOpt** solves a sequence of convex programs with collision constraints linearised around the current trajectory.

They produce smooth paths with clearance but are local: if the initial guess passes on the wrong side of an obstacle, they can get stuck in a collision. A common pattern is OMPL for a feasible path, then an optimiser to smooth it.

The **Pilz Industrial Motion Planner** is deterministic and does not avoid obstacles. It generates the motions an industrial controller would: `PTP` (all joints start and stop together on a trapezoidal velocity profile), `LIN` (the tool moves on a straight line) and `CIRC` (the tool moves on an arc), and rejects the request if the result collides. It is the right tool when the motion itself is specified, for example a straight approach or a stirring circle.

## 4. Why planning fails
{: #failures}

MoveIt returns a `MoveItErrorCodes` value. The common ones and what they usually mean on Remibot:

| Code | Name | Usual cause | What to check |
| --- | --- | --- | --- |
| −10 | START_STATE_IN_COLLISION | the measured start state touches something, often by a few mm | world objects, padding; the `FixStartStateCollision` adapter only nudges by a small `jiggle_fraction` |
| −12 | GOAL_IN_COLLISION | the goal configuration collides | goal values, the scene |
| −31 | NO_IK_SOLUTION | a pose goal has no IK solution | condition (1.3) of the IK chapter; tolerances; seed and timeout |
| −1 | PLANNING_FAILED | no path found in time | narrow passage, too strict path constraints, too little time |
| −6 | TIMED_OUT | planning or execution ran over time | `allowed_planning_time`; execution duration monitoring |
| −4 | CONTROL_FAILED | the controller aborted execution | `trajectory_bridge.py` limit check; start deviation |
{: .notation}

Three causes deserve more detail.

**Tolerances on a five-axis arm.** A pose goal with tight orientation tolerance in all three axes asks for something (1.3) may forbid. Either express the goal in joint space (as the console does), make the sideways tilt tolerance large, or project the goal onto the reachable set first.

**Path constraints.** A path constraint (for example "keep the spoon upright within 5°") restricts every state on the path, not only the goal. If the allowed set has a small volume in $$\mathcal C$$, random samples almost never satisfy it, and rejection sampling fails. Remedies are larger tolerances, a constraint approximation database, or planning directly on the constraint manifold: MoveIt 2 Humble's OMPL interface can do this for one box or equality position constraint and one orientation constraint when the group parameter `enforce_constrained_state_space` is set; states are then projected onto the constraint instead of being rejected.

**A wrong scene.** The planner only knows what the planning scene contains. A stale object from an earlier run, a missing pot, or an allowed-collision entry that is too generous all produce plans that are valid on paper and wrong on the bench. Look at the scene in RViz before tuning the planner.

## 5. Cartesian paths
{: #cartesian}

Some tasks prescribe the tool path itself: a straight approach, a circle around the pot. `/compute_cartesian_path` interpolates tool poses between waypoints at a fixed step (`max_step`), solves IK at every step, seeded with the previous solution, and checks each segment for collisions. It does not search; it returns how far along the path it got as `fraction`.

Two settings decide whether the result can be trusted:

- **`jump_threshold`.** Seeding with the previous step usually keeps the solver on the same IK branch. If it switches branch (elbow flip, J1 turning round), consecutive joint vectors jump while the tool barely moves. `jump_threshold` compares joint-space step sizes with their mean and cuts the path where they jump; `0.0` disables the check.
- **The acceptance rule for `fraction`.** Anything below 1.0 means the end of the path was not reached.

`joy_arm_control.py` builds a 5 cm circle above the pot from 37 waypoints, with `max_step = 0.005` m, `jump_threshold = 0.0`, and executes it if `fraction ≥ 0.9`:

<p class="src"><span>scripts/joy_arm_control.py · stirring circle</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/scripts/joy_arm_control.py#L496-L520">L496–520 ↗</a></p>

```python
req = GetCartesianPath.Request()
req.header.frame_id  = 'base_link'
req.group_name       = 'arm'
req.link_name        = 'link5'
req.waypoints        = waypoints          # 37 poses on the circle, tool pointing down
req.max_step         = STIR_EEF_STEP      # 0.005 m
req.jump_threshold   = 0.0                # branch-jump check disabled
req.avoid_collisions = True
resp = self._sync_call(self._cartesian_client, req, timeout=5.0)
...
if resp.fraction < 0.9:                   # up to 10 % of the circle may be missing
    ...retry
```

For this particular circle the closed-form IK shows that only one solution branch lies within the joint limits at every point (Figure 2), so a branch jump cannot happen and the disabled check is harmless. For a new path that is not guaranteed; setting `jump_threshold` (or checking the largest joint step in the result) and requiring `fraction` close to 1.0 is the safer default. Pilz `CIRC` would produce the same circle deterministically, with a defined velocity profile.

<figure class="tfig narrow">
<img src="{{ '/assets/tutorials/stir-ik.svg' | relative_url }}" alt="Joint angles in degrees against the angle on the stirring circle. J1 and J5 coincide, varying between about 99 and 121 degrees; J2 and J3 vary between about 72 and 104 degrees; J4 stays near minus 90 degrees. All curves are smooth and periodic.">
<figcaption><b>Figure 2.</b> The stirring circle solved with the closed-form IK of the previous chapter, on the only branch inside the joint limits. The joints move smoothly. J5 copies J1 because the tool points straight down: turning the arm plane would turn the tool about the vertical, and J5 turns it back so the tool keeps its fixed heading.</figcaption>
</figure>

## 6. Time parameterisation
{: #timing}

A planner returns a geometric path, a list of configurations. Time parameterisation assigns a time to each point so that every joint respects its velocity and acceleration limits, scaled by the request's `max_velocity_scaling_factor` and `max_acceleration_scaling_factor`. MoveIt's default adapter, `AddTimeOptimalParameterization` (TOTG, Kunz and Stilman 2012), finds the fastest timing along the given path under those limits: with $$s$$ the path parameter,

$$
\big\lvert q_i'(s)\,\dot s\big\rvert \le v_{i,\max},\qquad \big\lvert q_i'(s)\,\ddot s + q_i''(s)\,\dot s^2\big\rvert \le a_{i,\max}\quad\text{for every joint } i, \tag{2.2}
$$

and it maximises $$\dot s$$ everywhere subject to (2.2).

> **Remibot's limits are not set.** `kitchen_arm.urdf` has `velocity="0"` on every joint, and `joint_limits.yaml` sets `has_velocity_limits: false` and `has_acceleration_limits: false`. MoveIt treats a zero URDF velocity as "unbounded". In Humble's TOTG an unbounded joint gets a default of 1.0 rad/s and 1.0 rad/s², and the scaling factors are only applied to bounded joints. The console's `max_velocity_scaling_factor` of 0.3 and 0.5 therefore has no effect at present: every trajectory MoveIt plans is timed with 1 rad/s and 1 rad/s² per joint, whatever the scaling factor. move_group prints "Joint velocity limits are not defined. Using the default 1 rad/s" once when this happens. Setting real limits in `joint_limits.yaml` (`has_velocity_limits: true`, `max_velocity`, and the same for acceleration) makes the scaling factors work. This should be checked on the lab PC before relying on it.
{: .pitfall}

<p class="src"><span>moveit2 (humble) · time_optimal_trajectory_generation.cpp, abridged</span><a href="https://github.com/moveit/moveit2/blob/humble/moveit_core/trajectory_processing/src/time_optimal_trajectory_generation.cpp">source ↗</a></p>

```cpp
max_velocity[j] = 1.0;                       // used when the joint has no velocity bound
if (bounds.velocity_bounded_)
  max_velocity[j] = std::min(std::fabs(bounds.max_velocity_), std::fabs(bounds.min_velocity_))
                    * velocity_scaling_factor;
else
  RCLCPP_WARN_STREAM_ONCE(LOGGER, "Joint velocity limits are not defined. Using the default "
                                  << max_velocity[j] << " rad/s. ...");
```

## 7. Remibot's MoveIt configuration
{: #config}

<figure class="tfig">
<img src="{{ '/assets/tutorials/moveit-pipeline.svg' | relative_url }}" alt="Diagram. A MotionPlanRequest enters move_group's ompl planning pipeline: request adapters fix the start state, the OMPL planner (RRTConnect by default) samples and checks against the planning scene and uses pick_ik for pose goals, and the time-optimal parameterisation adapter times the path. Execution goes through FollowJointTrajectory, trajectory_bridge.py, the joint mapper and md_node to the drives. Separate entry points /compute_ik and /compute_cartesian_path are shown on the right.">
<figcaption><b>Figure 3.</b> What happens to a request in move_group on Remibot, and the two services that bypass the planner.</figcaption>
</figure>

| File in `src/kitchen_arm_moveit_config/config/` | Content |
| --- | --- |
| `kitchen_arm.urdf.xacro`, `kitchen_arm.srdf` | robot model; group `arm` = chain `base_link` → `link5`; named state `Home`; disabled collision pairs |
| `kinematics.yaml` | pick_ik in global mode, 50 attempts, 0.5 s ([IK chapter](../inverse-kinematics/#remibot)) |
| `joint_limits.yaml` | velocity and acceleration limits, currently disabled (section 6); default scaling 0.1 |
| `pilz_cartesian_limits.yaml` | tool speed and acceleration limits for Pilz `LIN`/`CIRC` |
| `moveit_controllers.yaml` | one `FollowJointTrajectory` controller, `arm_controller`, for joint1–joint5 |
| *(no `*_planning.yaml`)* | `MoveItConfigsBuilder` loads the default `ompl`, `chomp` and `pilz_industrial_motion_planner` configurations from `moveit_configs_utils`; `ompl` is the default pipeline and RRTConnect its default planner |
{: .notation}

The console asks for joint goals with a tolerance of ±0.01 rad, 10 attempts and 5 s of planning time:

<p class="src"><span>src/remibot_console/remibot_console/system_state_manager.py · replay move</span><a href="https://github.com/peiyuwang1018/remibot/blob/ebaf2d1/src/remibot_console/remibot_console/system_state_manager.py#L1644-L1660">L1644–1660 ↗</a></p>

```python
request = MotionPlanRequest()
request.group_name = "arm"
request.num_planning_attempts = 10
request.allowed_planning_time = 5.0
request.max_velocity_scaling_factor = 0.3      # no effect until limits are set (section 6)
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

Choosing another planner is a request field, not a reconfiguration: `request.pipeline_id = "pilz_industrial_motion_planner"` with `request.planner_id = "PTP"` (or `"LIN"`, `"CIRC"`), or `request.planner_id = "RRTstarkConfigDefault"` within the OMPL pipeline. To change OMPL's defaults for the arm, add an `ompl_planning.yaml` to the config package; the builder then uses it instead of the default. An example, not yet in the repository:

```yaml
# src/kitchen_arm_moveit_config/config/ompl_planning.yaml (example)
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

Execution then follows the path in the lower box of Figure 3: `trajectory_bridge.py` serves `FollowJointTrajectory`, checks every waypoint against its joint limits before starting, and republishes the points on `/arm/joint_targets` along the trajectory's time axis; the mapper converts them to `/md/motion_command`.

## 8. Exercises
{: #exercises}

1. In Figure 1, why does the pot appear as several separate regions in $$\mathcal C$$ although it is one object?
2. Plan from prep to a pose goal above the pot in RViz with RRTConnect, then with RRTstar and a 5 s budget. Compare path length and planning time over five runs each.
3. In a simulation launch profile (see [Launch profiles](../launch-profiles/)), set real velocity limits in `joint_limits.yaml`, plan the same motion with scaling 0.1 and 0.5, and compare the trajectory durations. Is the "Using the default 1 rad/s" warning gone?
4. Add a box above the arm to the planning scene so that the direct path from home to prep is blocked. What does each of RRTConnect, CHOMP and Pilz `PTP` return?
5. Give `/compute_cartesian_path` a straight line whose middle requires the elbow to flip. What do you get with `jump_threshold = 0.0`, and with `jump_threshold = 2.0`?

## References
{: #references}

- S. M. LaValle, *Planning Algorithms*, Cambridge University Press, 2006, ch. 4–5. [Free online](http://lavalle.pl/planning/)
- J. J. Kuffner, S. M. LaValle, "RRT-Connect: an efficient approach to single-query path planning", *IEEE ICRA*, 2000.
- L. E. Kavraki, P. Švestka, J.-C. Latombe, M. H. Overmars, "Probabilistic roadmaps for path planning in high-dimensional configuration spaces", *IEEE Transactions on Robotics and Automation* 12(4), 1996.
- S. Karaman, E. Frazzoli, "Sampling-based algorithms for optimal motion planning", *International Journal of Robotics Research* 30(7), 2011.
- N. Ratliff, M. Zucker, J. A. Bagnell, S. Srinivasa, "CHOMP: gradient optimization techniques for efficient motion planning", *IEEE ICRA*, 2009.
- M. Kalakrishnan, S. Chitta, E. Theodorou, P. Pastor, S. Schaal, "STOMP: stochastic trajectory optimization for motion planning", *IEEE ICRA*, 2011.
- J. Schulman et al., "Motion planning with sequential convex optimization and convex collision checking", *International Journal of Robotics Research* 33(9), 2014.
- T. Kunz, M. Stilman, "Time-optimal trajectory generation for path following with bounded acceleration and velocity", *Robotics: Science and Systems*, 2012.
- I. A. Şucan, M. Moll, L. E. Kavraki, "The Open Motion Planning Library", *IEEE Robotics & Automation Magazine* 19(4), 2012.
- [MoveIt 2 Humble documentation](https://moveit.picknik.ai/humble/index.html)
