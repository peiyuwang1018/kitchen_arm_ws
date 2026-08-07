# Remibot Kitchen Arm — Software Architecture

This document is the single source of truth for how the software stack is organized: which
node talks to which, over what topic/action/service, and where each piece of code lives in
the repository. It complements `docs/state_machine_design.md` (which covers the state graph
in detail) and `docs/iteration3a_summary.md` / `docs/iteration3b_demo_summary.md` (which cover
what shipped in each development iteration).

Read this file top to bottom for the full picture, or jump to the reference table for a
specific node.

## Design principle: strict layering

Every layer only depends on the layer directly below it. The GUI never talks to CAN
directly; MoveIt never touches serial ports; the state manager never parses register
values. This is enforced by convention, not by code — but every node added to this repo
should be placed in exactly one layer and should not skip layers when calling other nodes.

```mermaid
graph TD
    A["Operator interfaces"] --> B["State & safety orchestration"]
    B --> C["Motion planning"]
    C --> D["Control & hardware abstraction"]
    D --> E["Physical hardware"]
```

## Full system diagram

Solid arrows = command flow (a request that causes motion or a state change).
Dashed arrows = feedback flow (sensor data, status, or acknowledgement flowing back up).

```mermaid
graph TD
    subgraph L1["Interfaces"]
        GUI["kitchen_qt GUI<br/>PySide6, src/remibot_console/kitchen_qt/app.py"]
        JOYN["joy_node<br/>publishes /joy"]
    end

    subgraph L2["State & safety orchestration"]
        SSM["system_state_manager.py<br/>src/remibot_console/remibot_console/<br/>Layer2/3/4 state machine"]
    end

    subgraph L3["Motion planning"]
        MG["MoveIt2 move_group<br/>TRAC-IK + OMPL, planning scene"]
        POSES["poses.yaml<br/>src/remibot_bringup/config/<br/>home / safe_lifting / prep / over_pot"]
    end

    subgraph L4["Control & hardware abstraction"]
        TB["trajectory_bridge.py<br/>scripts/<br/>FollowJointTrajectory action server"]
        MAP["arm_joint_mapper_filtered.py<br/>scripts/<br/>direction & gear ratio conversion"]
        LD["lift_driver.py<br/>src/remibot_console/remibot_console/<br/>Arduino serial protocol"]
        MI["motor_init.py<br/>scripts/<br/>manual zero calibration"]
    end

    subgraph L5["Physical hardware"]
        CAN["candle_ros2 md_node<br/>CAN driver, 5× MD20 motors"]
        ARD["Arduino UNO + CNC shield<br/>lift column stepper + limit switch"]
    end

    subgraph DATA["Data infrastructure (cross-cutting)"]
        REC["data_recorder.py<br/>src/remibot_console/remibot_console/<br/>event-driven segmentation"]
        MCAP[("mcap + parquet<br/>data/recordings/")]
    end

    GUI -- "/remibot/transition_cmd" --> SSM
    SSM -. "/remibot/transition_result" .-> GUI
    SSM -. "/remibot/system_state (transient_local)" .-> GUI
    JOYN -- "/joy" --> SSM

    SSM -- "MoveGroup action /move_action" --> MG
    SSM -- "FollowJointTrajectory action" --> TB
    SSM -- "/lift/goto_cmd" --> LD
    POSES -. "joint target lookup" .-> SSM
    MG -. "planned trajectory" .-> SSM

    TB -- "publishes /joint_states (interpolated)" --> MAP
    MAP -- "publishes /md/motion_command" --> CAN
    CAN -. "/md/joint_states (real position feedback)" .-> TB

    LD -- "serial: HOME / STATUS / target position" --> ARD
    ARD -. "serial: EVENT lines, STATUS response" .-> LD
    LD -. "/lift/state (10 Hz), /lift/events" .-> SSM

    MI -. "/arm/motors_ready (transient_local)" .-> SSM

    GUI -. "/joint_states, /joy, /md/*, /arm/motors_ready" .-> REC
    REC --> MCAP

    classDef interfaceStyle fill:#EEEDFE,stroke:#534AB7
    classDef stateStyle fill:#FAECE7,stroke:#993C1D
    classDef planStyle fill:#E1F5EE,stroke:#0F6E56
    classDef ctrlStyle fill:#FBEAF0,stroke:#993556
    classDef hwStyle fill:#F1EFE8,stroke:#5F5E5A
    classDef dataStyle fill:#E6F1FB,stroke:#185FA5

    class GUI,JOYN interfaceStyle
    class SSM stateStyle
    class MG,POSES planStyle
    class TB,MAP,LD,MI ctrlStyle
    class CAN,ARD hwStyle
    class REC,MCAP dataStyle
```

**Known limitation, matching the PPT slide 3.2.1**: `trajectory_bridge.py` is open-loop and
time-driven. It publishes interpolated targets on schedule; it does not currently use
`/md/joint_states` feedback for online trajectory correction. Feedback is read for status
monitoring only. This is a deliberate scope boundary of the current implementation, not a bug.

## Node reference table

| Node / file | Layer | Subscribes | Publishes | Services / actions | Role |
|---|---|---|---|---|---|
| `kitchen_qt` GUI (`src/remibot_console/kitchen_qt/app.py`) | Interfaces | `/remibot/system_state`, `/remibot/transition_result` | `/remibot/transition_cmd` | — | Qt operator console; backend swappable via `--backend mock\|ros2\|ros2_state` |
| `joy_node` (ROS2 stock) | Interfaces | — | `/joy` | — | Reads PS4-style controller input |
| `system_state_manager.py` | State & safety | `/joint_states`, `/arm/motors_ready`, `/joy`, `/lift/state`, `/lift/events` | `/remibot/system_state`, `/remibot/transition_result` | `/move_action` (client), FollowJointTrajectory (client) | Layer 2/3/4 state machine, joystick heartbeat, ESTOP |
| `move_group` (MoveIt2) | Motion planning | planning scene, `/joint_states` | — | `/move_action`, `/compute_cartesian_path` | TRAC-IK kinematics, collision-aware planning |
| `poses.yaml` | Motion planning | — | — | — | Static config: home/safe_lifting/prep/over_pot joint targets |
| `trajectory_bridge.py` | Control & HW abstraction | `/md/joint_states` (feedback only) | `/joint_states` (interpolated) | `FollowJointTrajectory` action server | Time-driven, open-loop trajectory playback |
| `arm_joint_mapper_filtered.py` | Control & HW abstraction | `/joint_states` | `/md/motion_command` | — | Direction & gear ratio conversion, joint↔motor space |
| `motor_init.py` | Control & HW abstraction | — | `/arm/motors_ready` (transient_local) | — | One-shot manual zero calibration |
| `lift_driver.py` | Control & HW abstraction | `/lift/goto_cmd` (Int32) | `/lift/state` (10 Hz), `/lift/events` | `/lift/home`, `/lift/stop`, `/lift/trust_up` (Trigger) | Arduino serial protocol wrapper, 30 s motion timeout |
| `candle_ros2 md_node` | Physical hardware | `/md/motion_command` | `/md/joint_states` | — | CAN driver, talks to 5× MD20 motors |
| Arduino UNO + CNC shield | Physical hardware | serial commands | serial STATUS/EVENT lines | — | Lift column stepper control, bottom limit switch |
| `data_recorder.py` | Data (cross-cutting) | `/joint_states`, `/joy`, `/md/*`, `/arm/motors_ready`, trajectory action status | — | — | Event-driven segmentation, writes mcap + parquet |

## Debug profile system

One launch file, seven profiles, each toggling a subset of the graph above. Defined in
`src/remibot_bringup/remibot_bringup/profile.py`, wired into
`src/remibot_bringup/launch/kitchen_arm_system.launch.py` and `start_kitchen_arm.sh`.

| Profile | What it starts | Use case |
|---|---|---|
| `hardware` | Everything | Full demo / integrated hardware testing |
| `sim` | Everything except `candle_ros2`, with `fake_hardware` controller | State machine + joystick testing without real motors |
| `lift-only` | GUI, `lift_driver`, no arm nodes | Isolated lift column debugging |
| `arm-inspect` | `candle_ros2`, `motor_init`, GUI — motion nodes excluded | Motor connection / parameter inspection without motion risk |
| `ui-dev` | GUI only, mock state backend | GUI development with zero hardware/ROS2 dependency |
| `hardware-legacy` | Full hardware stack, no GUI, no recorder | Pre-GUI manual workflow (Iteration 1 baseline) |
| `preview` | Everything, MuJoCo controller (falls back to `fake_hardware` if unavailable) | Demo rehearsal without touching real hardware |

This is why the architecture diagram above is not "the whole system always running" — it's
the maximal graph. Any given run is a subset selected by profile.

## State machine (summary — see `docs/state_machine_design.md` for the full graph)

Three orthogonal layers, all owned by `system_state_manager.py`:

- **Layer 2** (system-level): `BOOT → WAITING_MANUAL_INIT → CALIBRATING → CHECK_LIFT_STATE →
  STOWED ⇄ READY`, with `LIFT_UNKNOWN` and `EMERGENCY_STOP` branches.
- **Layer 3** (READY substates): `IDLE → PREP_POSE → OVER_POT → STIRRING`, plus
  docking/undocking states (designed, not yet implemented in the demo build).
- **Layer 4** (tool state): scalar `current_tool ∈ {NONE, SPOON, GRIPPER, SPATULA}`,
  orthogonal to Layer 2/3.

## Data infrastructure

`data_recorder.py` is deliberately decoupled from the control loop — it only subscribes,
never publishes into the control path. One recording segment = one `.mcap` (full topic
fidelity, primary source of truth) + one `.parquet` (flattened joint_states, for pandas
analysis). Segmentation is event-driven (trajectory action start/end, joystick activity),
not continuous, so idle time produces no data.

```mermaid
graph LR
    T1["/joint_states"] --> REC["data_recorder.py"]
    T2["/joy"] --> REC
    T3["/md/*"] --> REC
    T4["/arm/motors_ready"] --> REC
    REC --> MCAP[("segment.mcap<br/>full fidelity")]
    REC --> PARQ[("segment.parquet<br/>flattened joint data")]
    MCAP --> FOX["Foxglove Studio<br/>(external tool)"]
    PARQ --> AN["analyze_run.py<br/>scripts/<br/>tracking error, plots"]
    MCAP --> GUI2["GUI History panel<br/>replay via ros2 bag play"]

    classDef srcStyle fill:#E1F5EE,stroke:#0F6E56
    classDef storeStyle fill:#E6F1FB,stroke:#185FA5
    classDef toolStyle fill:#F1EFE8,stroke:#5F5E5A

    class T1,T2,T3,T4 srcStyle
    class MCAP,PARQ storeStyle
    class FOX,AN,GUI2 toolStyle
```

## Planned extensions and where they attach

None of the following are implemented yet. Each is designed to attach at one specific
layer boundary, without requiring changes to the layers above or below it.

```mermaid
graph TD
    subgraph CURRENT["Implemented"]
        SSM2["system_state_manager"]
        MG2["MoveIt2"]
        TB2["trajectory_bridge"]
        REC2["data_recorder"]
    end

    subgraph FUTURE["Planned"]
        PERC["Perception module<br/>Intel D435 + YOLO + FoundationPose"]
        DYN["Dynamics compensation<br/>Pinocchio gravity + friction, feeds τ_ff"]
        TEACH["Teaching capture<br/>kinesthetic drag + UMI-style capture"]
        MP["motor_params.py<br/>register read/write abstraction (Iteration 4)"]
    end

    PERC -. "target 6D pose" .-> MG2
    PERC -. "triggers grasp task" .-> SSM2
    DYN -. "feedforward torque" .-> TB2
    TEACH -. "recorded drag trajectory" .-> REC2
    MP -. "PID / limit read-write" .-> TB2

    classDef doneStyle fill:#E1F5EE,stroke:#0F6E56
    classDef futureStyle fill:#F1EFE8,stroke:#5F5E5A,stroke-dasharray: 5 5

    class SSM2,MG2,TB2,REC2 doneStyle
    class PERC,DYN,TEACH,MP futureStyle
```

**Perception (D435 + YOLO + FoundationPose)** attaches at the motion planning layer.
RGB-D stream → YOLO 2D detection → depth back-projection → FoundationPose 6D pose refinement
→ output becomes a Cartesian target for MoveIt2, exactly like `over_pot` in `poses.yaml`
today, except computed at runtime instead of pre-coded. It also informs the state manager
when a graspable object is detected, which can trigger a task transition — but the state
manager does not need to understand vision internals, only receive a pose and a trigger.

**Dynamics compensation (Pinocchio)** attaches at the control layer, specifically inside
`trajectory_bridge.py` (or a new node feeding into it). It computes gravity and friction
feedforward torque from the URDF and current joint state, and adds it to the commanded
torque before the mapper converts to motor space. This requires the motor control mode to
be switched from position PID to impedance/MIT mode (already supported by the MD20 firmware,
confirmed via `candletool md -i <id> info`; not yet activated in software).

**Teaching / data capture** attaches at the hardware layer, feeding back into the existing
data infrastructure. In impedance mode, a human can physically drag the arm; `data_recorder.py`
(already built in Iteration 2) captures the resulting joint trajectory at high frequency.
This becomes training data for imitation learning next semester — no new recording
infrastructure needed, only a new trigger mode.

**`motor_params.py`** (Iteration 4) attaches at the control layer as a sibling to
`arm_joint_mapper_filtered.py`. It wraps `candletool`'s register read/write commands
(PID gains, current limits, error flags) behind a Python API and a ROS2 service, so the
GUI's motor diagnostics panel can read and write parameters without shelling out per call.

## Repository layout (selected)

```
kitchen_arm_ws/
├── src/
│   ├── remibot_console/
│   │   ├── kitchen_qt/                  # Qt GUI application
│   │   │   ├── app.py                   # entry point, --backend flag
│   │   │   ├── backend/                 # mock_state_driver.py, ros2_state_driver.py, ros2.py
│   │   │   ├── ui/                      # main_window.py, system_state_panels.py, etc.
│   │   │   └── joy_mapping.py           # shared joystick button/axis constants
│   │   ├── remibot_console/             # ROS2 nodes package
│   │   │   ├── system_state_manager.py
│   │   │   ├── lift_driver.py
│   │   │   └── data_recorder.py
│   │   └── test/
│   └── remibot_bringup/
│       ├── remibot_bringup/profile.py   # profile definitions
│       ├── launch/kitchen_arm_system.launch.py
│       └── config/poses.yaml
├── scripts/
│   ├── trajectory_bridge.py
│   ├── arm_joint_mapper.py / arm_joint_mapper_filtered.py
│   ├── motor_init.py
│   ├── analyze_run.py
│   └── tune_motor.sh / tune_joint.sh
├── docs/
│   ├── architecture.md                  # this file
│   ├── state_machine_design.md          # full state graph, transition table
│   └── iteration*_summary.md            # per-iteration development log
└── data/recordings/                     # mcap + parquet output (gitignored)
```
