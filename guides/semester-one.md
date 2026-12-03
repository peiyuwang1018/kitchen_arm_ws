---
layout: handbook
lang: en
translation_key: semester-one
title: First-semester project
summary: Summer 2026 · CAD Engineering Project for Intelligent Systems. From the first packaging study to a five-axis arm stirring an empty pot on a real cooktop.
section: Project
subgroup: archive
widget: report
nav_order: 18
permalink: /guides/semester-one/
---

{% include report-intro.html %}


Two dimensions shaped the project. During cooking the wrist had to reach a pot across the cooktop. After use the arm had to fold into a draft-intake slot about 80 mm wide. The team developed a folding arm, an interchangeable utensil interface and a lift that moved the assembly between those positions.

<figure class="report-figure">
  <a href="../../assets/report/bench.jpg"><img src="../../assets/report/bench.jpg" alt="Three photographs showing cooktop integration, the test rig and the arm stirring over an empty pot." loading="lazy" decoding="async"></a>
  <figcaption>Report Fig. 43 · printed p. 55. Left to right: cooktop integration, system test and autonomous stirring. The final acceptance demonstration used an empty pot.</figcaption>
</figure>

## Designing a five-axis arm around a storage slot
{: #mechanics}

Base yaw swept the cooking area, the shoulder and elbow set reach, and wrist pitch and roll oriented the utensil. An offset belt drive at the base left a hollow path for cables. A second belt allowed the wrist-pitch actuator to sit closer to the elbow. The folded envelope had to accommodate the bearings, printed parts, motors and wiring as well as the links.

<figure class="report-figure">
  <a href="../../assets/report/folding.jpg"><img src="../../assets/report/folding.jpg" alt="Dimensioned projections of the mechanical arm in its folded configuration." loading="lazy" decoding="async"></a>
  <figcaption>Report Fig. 4 · printed p. 11. The folded dimensions constrained the joint layout. A wider camera fitted later exceeded the available storage width.</figcaption>
</figure>
<figure class="report-figure">
  <a href="../../assets/report/assembly.jpg"><img src="../../assets/report/assembly.jpg" alt="Printed parts, the assembly bench and the assembled arm." loading="lazy" decoding="async"></a>
  <figcaption>Report Fig. 15 · printed p. 22. The build progressed from individual printed parts to joint assemblies and the full arm.</figcaption>
</figure>

Before printing the final parts, the team sampled the workspace in MATLAB and estimated joint torques along a representative trajectory. The simulated stirring circle constrained position only. Tool orientation and wrist limits still needed evaluation in MoveIt and on the bench. The [hardware index](../hardware-resources/) lists the actuator selected for each joint.

<figure class="report-figure">
  <a href="../../assets/report/workspace.jpg"><img src="../../assets/report/workspace.jpg" alt="MATLAB cooktop and arm model beside the sampled end-effector workspace." loading="lazy" decoding="async"></a>
  <figcaption>Report Fig. 16 · printed p. 23. The workspace and cooktop geometry share a coordinate frame so the team could evaluate reach at the target pots.</figcaption>
</figure>

## Utensils and lifting mechanism

The team built a rack for the removable utensils and demonstrated manual exchange and rack reachability. Two lead screws raised the assembly. The lift moved in stand-alone tests and later jammed under integrated conditions, drawing attention to alignment and assembly tolerances. Both mechanisms belong to the original cooktop system.

<figure class="report-figure">
  <a href="../../assets/report/tool-rack.jpg"><img src="../../assets/report/tool-rack.jpg" alt="The physical rack holding three utensil assemblies." loading="lazy" decoding="async"></a>
  <figcaption>Report Fig. 27 · printed p. 29. The built rack supported the interface and reachability checks. Autonomous exchange remained open.</figcaption>
</figure>
<figure class="report-figure">
  <a href="../../assets/report/lift.jpg"><img src="../../assets/report/lift.jpg" alt="The assembled lift and a close view of the motor-to-screw coupling." loading="lazy" decoding="async"></a>
  <figcaption>Report Fig. 28 · printed p. 30. The close-up shows the coupling. Alignment of the two guided sides became important under the assembled load.</figcaption>
</figure>

## From a trajectory to the actuator
{: #controls}

A console or joystick on the Ubuntu 22.04 host initiated a task. MoveIt 2 produced the trajectory, a bridge dispatched waypoints at their scheduled times, and a mapper converted joint targets into actuator coordinates. CANdle carried these commands to the MAB **MD20** controllers, where the position loops ran. A separate feedback bridge converted encoder readings back to ROS joint angles. The baseline action completed after dispatching its last waypoint, so tracking performance needs a separate comparison against measurements.

<figure class="report-figure">
  <a href="../../assets/report/drives.jpg"><img src="../../assets/report/drives.jpg" alt="MAB actuator modules and a controller board exposed inside a housing." loading="lazy" decoding="async"></a>
  <figcaption>Report Fig. 31 · printed p. 32. Each module combines a motor, planetary reducer, encoder and controller.</figcaption>
</figure>
<figure class="report-figure">
  <a href="../../assets/report/console.jpg"><img src="../../assets/report/console.jpg" alt="The Remibot operator console with its state graph, arm view and operator controls." loading="lazy" decoding="async"></a>
  <figcaption>Report Fig. 40 · printed p. 48. The console brought the state machine, joint state and operator commands together. The control architecture chapter describes the interfaces.</figcaption>
</figure>

The perception team demonstrated pot detection with a RealSense D435i and YOLO-World. The stirring routine used preset poses. Using vision to guide motion would require a calibrated camera-to-arm transform and time-aligned observations.

<figure class="report-figure">
  <a href="../../assets/report/vision.jpg"><img src="../../assets/report/vision.jpg" alt="Two pots identified by bounding boxes in the depth camera image." loading="lazy" decoding="async"></a>
  <figcaption>Report Fig. 34 · printed p. 37. This was a stand-alone perception result. The detection boxes did not feed the demonstrated motion planner.</figcaption>
</figure>

## What the bench tests established
{: #results}

| Question | Evidence at the end of the semester |
| --- | --- |
| Could it complete a sequence? | The team closed the startup and stow cycle and demonstrated autonomous stirring in an empty pot. Performance with water or food remained untested. |
| How much did base belt tension matter? | The team estimated J1 error from the observed tip position: about 2° before tensioning and below 1° afterward. This indicates a trend. There was no independent joint-angle measurement. |
| Where did the J4 noise come from? | With the same control parameters, replacing the actuator with another MA-p-45-10 eliminated the loud noise. Slight vibration remained at some poses. Report §7.1 describes the diagnosis. |
| What was left to measure? | Independent tip repeatability, long-duration reliability and perception-guided motion. Intermittent actuator connections and CANdle disconnections also remained open. |

The original assessment listed 65 sub-requirements. Excluding four additional items left **39 met, 18 partly met and 4 unmet** out of 61. FR‑7.4 records that a physical safety switch had not been procured for the course build. Confirm the present bench's physical stop before commissioning the next revision. Recording a repeatable trajectory with its commanded positions, measurements, software revision and assembly state would give the six-axis rebuild a quantitative baseline. [Experiment roadmap](../experiment-roadmap/)

**Original report**　*Remibot: A Compact Kitchen Assistant Robotic Arm Integrated into an Induction Stove*, Group 5. Authors: Yanjun Lai, Rahadyan Muhammad, Katia Schmidlin and Peiyu Wang. Supervisor: Björn-Felix Dettmar. All figures above are from that report. Select a figure to open the full crop.

{% include report-reader.html %}
