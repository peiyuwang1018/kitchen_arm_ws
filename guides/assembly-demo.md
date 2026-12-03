---
layout: handbook
lang: en
translation_key: assembly-demo
title: Collaborative assembly demo
nav_title: "Assembly demo"
section: Project
subgroup: current
nav_order: 21
permalink: /guides/assembly-demo/
summary: Semester demo in which the arm stages parts, follows a person's assembly from a distance, flags mistakes and tidies up; design decisions, interfaces and team split.
---

## 0. Status
{: #status}

| Item | State (2026-12-02) |
| --- | --- |
| Direction | Agreed in a discussion with Prof. Rönnau on 2026-12-01: LLM-supported task planning for a collaborative assembly, as an application of the earlier kitchen task-flow idea |
| Object set and deadline | Not fixed yet. This page proposes a designed kit (§2) |
| Design | Draft on this page, to be reviewed with Björn |
| Code | Not started |

This page collects the decisions for the demo. Each conclusion is added here with its date, and the dated discussion goes into the [project board](../project-board/) log.

## 1. Goal and scope
{: #goal}

A person assembles a small object at a table. The robot works **at a distance**: it never hands a part directly to the person and never touches the assembly. It

1. lets the person choose what to build, by speech, touch or pointing;
2. places the parts for the next step in a handover area before they are needed;
3. follows the progress with a camera and shows the next instruction on a screen;
4. reports a wrong part or a wrong step;
5. puts unused or scattered parts back into their tray positions.

The demo covers **task planning** (a task graph per product), **intent perception** (which step the person is on, which object they point at) and **distanced human–robot collaboration**.

Out of scope this semester: direct handover, contact with the assembly, general recognition of arbitrary products.

## 2. Scene and kit
{: #scene}

| Zone | Content |
| --- | --- |
| Parts tray | Fixed slots, one per part, on the robot side. This is the “tidy” reference state. |
| Handover area | Two or three marked slots between robot and person. The robot places parts here. |
| Work area | The person builds here. Only the person touches it. |
| Screen | Facing the person: current step, next parts, warnings. Connected to the host PC. |
| Camera | D435i looking down on all three zones, mounted fixed and calibrated to the robot base. |

Proposed kit: 6–10 large, rigid parts (large building blocks or a 3D-printed set) that the servo gripper can pick from above. Each part type has a distinct colour or an AprilTag on top. Two or three products are defined, each as a fixed step sequence.

A five-axis arm can already pick from above: J1 sets the direction, J2 and J3 set reach and height, J4 keeps the gripper vertical and J5 sets the grasp angle around the vertical. Check that the tray and handover slots lie inside the reachable workspace once the gripper is mounted. If they do, the demo does not have to wait for the six-axis arm.

## 3. Interaction flow
{: #flow}

| Step | Person | System |
| --- | --- | --- |
| Choose | “I want to build the house”, or points at a picture on the screen | Language model maps the request to one product; screen confirms |
| Prepare | — | Robot places the parts of step 1 in the handover area |
| Build | Takes parts and assembles | Camera sees the parts leave the handover area and appear in the work area; progress advances one step; robot stages the next parts |
| Mistake | Uses a wrong part or skips a step | Step check fails; screen shows what is expected and what was seen |
| Point | “Not this one, that one” while pointing | Hand keypoints and depth select the object; robot swaps the staged part |
| Tidy | “Clean up”, or the product is done | Robot returns remaining parts to their tray slots |

## 4. Architecture and interfaces
{: #architecture}

The language model **interprets**; it does not move the robot. Progress, checks and action order come from a deterministic task graph, and every model output is validated before execution.

| Module | Input | Output |
| --- | --- | --- |
| Perception | D435i colour and depth | `world_state`: each part with type, pose and zone (tray slot, handover, work area, unknown); hand keypoints |
| Progress tracker | `world_state`, active task graph | Current step, completed steps, failed step checks |
| Task executive | Progress, user requests | Skill calls in order: `stage(part, slot)`, `return(part)`, `tidy()` |
| Skills | Skill call | Pick and place through the existing MoveIt and drive stack; result and failure reason |
| Language adapter | Speech or text, optionally an image | One structured request: `choose_product`, `swap_part`, `tidy`, `question`; rejected if it names an unknown product or part |
| Assembler display | Progress, warnings | Full-screen view for the person (§5) |
| Operator console | All of the above | Existing Qt console with an assembly panel for the operator |

Task graph format (one file per product):

```yaml
product: house
steps:
  - id: base
    parts: [plate_red]
    check: {part: plate_red, zone: work}
  - id: walls
    after: [base]
    parts: [brick_blue, brick_blue]
    check: {part: brick_blue, count: 2, zone: work, on: plate_red}
```

Perception publishes `world_state` at a fixed rate; the tracker and executive only read it. Then each module can be tested from recorded camera data without the arm.

## 5. Assembler display
{: #display}

The screen is for the person who builds, not the operator. Large text and pictures, readable from about one metre:

- the chosen product and a step counter, for example “Step 3 of 6”;
- a picture of the current step with the parts to use highlighted;
- which parts are waiting in the handover area;
- a warning in a distinct colour when a step check fails, with expected and seen;
- what the robot is doing now (“bringing two blue bricks”).

A browser page served from the host PC is the simplest option: any screen or tablet can show it, and it stays separate from the operator console.

## 6. Language and vision model
{: #model}

The model sits behind one adapter interface so it can be swapped.

| Phase | Choice | Reason |
| --- | --- | --- |
| Prototype | A hosted model through its API | Fastest way to get the flow working |
| Demo and experiments | [Qwen3-VL](https://github.com/QwenLM/Qwen3-VL) 8B Instruct, run locally | Open weights under Apache-2.0, runs on one GPU when quantized, built-in 2D grounding for “this one”; no network delay and reproducible results |

Check the GPU memory on the lab PC with `nvidia-smi` before choosing the quantization.

## 7. Team split
{: #team}

Three workstreams with one owner each. Interfaces are fixed in §4, so each stream can be developed and tested on its own.

| Stream | Content | Owner |
| --- | --- | --- |
| A · Robot and integration | Gravity compensation and impedance control, camera–robot calibration, pick-and-place skills, gripper, integration on the arm | Peiyu |
| B · Perception and kit | Kit design and printing, tags or colours, `world_state`, hand keypoints and pointing, recorded test scenes | to agree |
| C · Tasks, language and display | Task graph files, progress tracker and step checks, task executive, language adapter, assembler display | to agree |

Weekly: each stream shows one recorded or live result against its milestone.

## 8. Milestones and evaluation
{: #milestones}

| Milestone | Done when | Arm needed |
| --- | --- | --- |
| M0 Design | This page is reviewed; kit and products are fixed | No |
| M1 Camera only | From recorded scenes the tracker follows a full build of one product and the display shows each step | No |
| M2 Language and checks | Product choice by speech or text works; scripted mistakes are reported | No |
| M3 Pick and place | The arm stages and returns every part type from and to its slots | Yes |
| M4 Integrated demo | A person builds one product start to finish with staging, one mistake and tidy-up | Yes |

Report for M4: staging success rate, time from step completion to next parts ready, detected versus scripted mistakes (and false warnings), tidy-up success, and the number of operator interventions.

## 9. Open questions
{: #open}

- Which product and kit? Check with Prof. Rönnau whether a domain object (kitchen tools, a lab part) is preferred over building blocks.
- Deadline for the demo.
- Screen hardware and where it stands.
- Input: speech, touch on the screen, or both.
- GPU on the lab PC for the local model.

## 10. Decision log
{: #decisions}

| Date | Decision |
| --- | --- |
| 2026-12-02 | Assembly with a designed kit instead of arbitrary objects. Language model only interprets requests; task graph and step checks are deterministic. A screen shows instructions to the person. Model behind an adapter: hosted for the prototype, local Qwen3-VL 8B for the demo. Three workstreams as in §7. |
