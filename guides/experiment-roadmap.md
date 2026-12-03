---
layout: handbook
lang: en
translation_key: experiment-roadmap
title: Experiment roadmap
section: Project
subgroup: current
nav_order: 20
permalink: /guides/experiment-roadmap/
legacy: experiment-roadmap
summary: Track the work from the five-axis baseline to the first learned policy.
---

| Milestone | Evidence to collect |
| --- | --- |
| Before the five-axis teardown | Locate the physical emergency stop. With the lab supervisor verify which drive supply it interrupts, the supported-arm stop behavior and the manual restart procedure. Record connector state, reference pose, configuration revision and a short five-axis tracking trace. |
| Fixed-base bringup | A separate arm-only profile reaches ready with fresh feedback and a verified zero. Remove the lift dependency from transitions and GUI. Exercise missing feedback, cancel and stop in simulation before energizing hardware. Lift removal is in `main` (merged 30 Nov 2026); the lift-free state flow ran on hardware on 29–30 Nov, see [launch profiles](../launch-profiles/). |
| Measured trajectory completion | Reject invalid joint sets and stale feedback. On a low-speed repeatable trajectory, plot desired vs. measured position, settling time and final error. Test a delayed or missing-feedback case offline and check the action result. |
| Six axes and gripper | Verify axis direction, transmission, limits and zero on each joint. Update model, SRDF, controllers, mapper, recorder and GUI. Define a fixed tool-center point and measure gripper opening independently. Measure physical tip repeatability using an external reference. |
| One learning episode | Record RGB, measured joints, gripper state and the command accepted for execution, along with source and receipt timestamps, task, outcome and calibration version. Keep raw streams and export aligned episodes. Compare frame overlays with commanded events. |
| First learned policy | Use a scripted pick-and-place baseline and joystick demonstrations on the same objects. Evaluate an ACT policy on held-out starting poses. Report interventions and failed runs alongside successes. |
| Tactile investigation | Once the gripper repeats reliably, log left and right tactile arrays during grasp and lift. Compare simple contact thresholds with learned feedback under a controlled change of object or approach. |
| Collaborative assembly demo | Staging, progress tracking, mistake reports and tidy-up for one designed kit, first from recorded camera data and then on the arm. Report staging success, latency, detected versus scripted mistakes and operator interventions. See [Collaborative assembly demo](../assembly-demo/). |
