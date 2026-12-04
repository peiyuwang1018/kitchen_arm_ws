---
layout: handbook
lang: zh-CN
translation_key: drag-teaching
title: 控制台中的拖动示教
nav_title: "拖动示教"
section: Robot reference
subgroup: features
nav_order: 7
permalink: /guides/drag-teaching_CN/
summary: 从 STOWED 进入示教，在重力和摩擦补偿下用手拖动机械臂、录制，并从 PREP_POSE 回放。包括原理、安全设计和测试方法。
---

## 0. 当前状态（2026-12-03）
{: #status}

已在 `feat/impedance-control` 上实现（提交 `ebaf2d1`），离线测试和模拟均通过，**还没有通过控制台在实机上运行过**；12 月 3 日开始第一次实机测试，记录见[第 4 节](#test)。拖动手感本身已在 12 月 2 日用 `scripts/impedance_test.sh` 调好（见[重力与摩擦实验报告](../gravity-report_CN/)）；控制台使用同一个设置文件 `scripts/impedance_test.yaml`。

## 1. 操作方法
{: #operate}

| 步骤 | GUI（State Controls） | 手柄 |
| --- | --- | --- |
| 从 STOWED、AUTO 开始 | **Enter Teaching** | **Share** |
| 等待：在 home 切到 IMPEDANCE，然后 home → prep → J1 转到 1.867 → 示教姿态 | 状态 `TEACH_ENTERING` | |
| 用手拖动 J1–J4（J5 固定） | 状态 `TEACHING` | |
| 录制 | **Start Recording** / **Stop Recording** | **L1** 切换 |
| 退出：回 prep、回 home、切回 POSITION_PID | **Exit Teaching** | **Share** |
| 回放最新的录制（READY、PREP_POSE、AUTO） | **Replay Latest** | **Share** |
| 命名、查看或回放任意录制 | 标签页 **Trajectories**（[第 5 节](#library)） | |

停止录制时（或在录制中退出示教时），录制保存到 `~/remibot_teach/teach_<日期>_<时间>.json`。

拖动时，关节推过范围端点会遇到软墙（10 N·m/rad）；再往外 0.06 rad，或速度超过上限（0.8 rad/s，J4/J5 为 1.5），机械臂会被**接住**：硬弹簧在 1 秒内把它拉回范围内，0.5 秒后恢复拖动。

## 2. 实现方式
{: #design}

```
GUI / 手柄 ──/remibot/transition_cmd──▶ system_state_manager ──Trigger──▶ teach_controller
                                              ▲                                   │
                     /remibot/teach/status ───┘         /md/motion_command、/md/impedance_command、/md/set_mode
                                                                                  │
arm_joint_mapper ◀── /arm/teach_active（为 true 时停止转发 /arm/joint_targets）     ┘
```

* **teach_controller**（`scripts/teach_controller.py`，由 launch 文件随映射器一起启动）平时空闲，收到请求才工作。服务为 `/remibot/teach/{enter,exit,hold,record_start,record_stop}`；状态话题包含阶段、是否在录制、最近的文件以及事件计数（`entered`、`exited`、`recorded`、`fault`、`fault_hold`）。
* **状态管理器**：`STOWED → TEACH_ENTERING → TEACHING → TEACH_EXITING → STOWED`。只能从 STOWED 进入示教，也就是机械臂在 home 时。
* **回放**（第 3 层 `REPLAYING`，从 `PREP_POSE` 开始）：先在 prep 把 J1 转到录制的起始 J1，用 MoveIt 走到第一个点，通过轨迹桥在 POSITION_PID 下播放录制（重采样为 20 Hz，必要时减速到 ≤ 0.5 rad/s，J4/J5 为 0.8），在最终的 J1 角度收回 prep，再回到 prep。开头和结尾静止的部分会被去掉；超出关节限位的录制在任何动作之前就会被拒绝。

## 3. 内置的安全规则
{: #safety}

1. **驱动模式只在 home 切换。** `set_mode` 会把驱动的目标复位为 0，也就是 home（12 月 2 日在 prep 切换时 J1 从 1.85 rad 甩回）。进入和退出示教都在 home 进行，切换时力矩上限为前馈 + 0.6 N·m，之后观察 0.5 秒；任何关节动了超过 0.03 rad 就失能驱动，需要重新初始化。
2. **J1 只在 prep 转动。** 进入路线、退出路线（先在当前 J1 角度把 J2–J5 收回 prep）以及回放都遵守这一点。
3. **`/md/motion_command` 只有一个发送者。** `/arm/teach_active` 为 true 时映射器停止转发。
4. **示教中 ESTOP** 用硬弹簧保持机械臂（仍在 IMPEDANCE）；**复位**后走正常的退出流程回到 STOWED。驱动反馈丢失或切换失败会锁定 ESTOP，并要求重新初始化。
5. 示教结束时写回**驱动 maxTorque**（24/24/24/7/4.1 N·m）。
6. **丢失驱动**（12 月 3 日晚写好，只通过了离线测试，尚未上机）。驱动沉默 0.3 秒，或者仍在应答但实测力矩与指令要求的值（K × 位置误差 − D × 速度 + 前馈）相差超过 0.4 N·m 并持续 0.4 秒，就算丢失。示教随即进入 `LOST`：其余关节被硬弹簧锁在最后位置，丢失的关节既不加弹簧也不加前馈，指令中也不再包含丢失的驱动。同时锁定 ESTOP 并要求重新初始化。当所有驱动都沉默（断电）或状态管理器开始重新初始化时，控制器停止发送。用 12 月 3 日的数据检验：健康驱动超限最长只有 0.18 秒，不会误报；J3 不再执行指令后 1.8 秒就能被发现。

## 4. 第一次实机测试（2026-12-03）
{: #test}

被测版本：`feat/impedance-control` 的 `ebaf2d1`，加上下面的启动脚本修复。结果一栏在测试后填写。

**测试前发现的启动脚本问题。** `start_kitchen_arm.sh hardware` 没有启动 `teach_controller.py`，只有 ROS launch 文件会启动它。这样状态管理器找不到 `/remibot/teach/*` 服务，**Enter Teaching** 会直接失败。现在只要映射器在运行，脚本就会多开一个 *Teach controller* 窗格（hardware 模式共 11 个窗格，它是第 06 个）。

**准备**

```
cd ~/kitchen_arm_ws
git pull
colcon build --packages-select remibot_console remibot_bringup
source install/setup.bash
python3 -m unittest discover -s src/remibot_console/test -p "test_*.py"
./start_kitchen_arm.sh hardware
```

每一步只要机械臂会动，手都放在电源开关旁。任何一步不通过就停下。

| # | 操作 | 预期 | 出现以下情况立即断电或急停 | 结果 |
| --- | --- | --- | --- | --- |
| 0 | 在实验室电脑上跑离线测试 | 全部 OK（第一次在真实 ROS 环境中运行） | — | 通过：201/202，唯一失败是测试隔离问题，已修 |
| 1 | 启动，**Initialize → Zero** 到 STOWED | 06 窗格打印 `teach controller idle`；顶栏显示 `Feedback OK` | 五个驱动没找全：重启 | 通过；需开手柄（3 s 心跳超时会急停） |
| 2 | **Enter Teaching** | `TEACH_ENTERING`：在 home 切到 IMPEDANCE（观察 0.5 s），然后走到 prep → J1 转到 1.867 → 示教姿态；之后显示 `TEACHING` | 切模式时有关节甩动；J1 不在 prep 时转动 | 通过 |
| 3 | 轻拖 J1–J4，然后松手 | 手感与 12 月 2 日台架测试一致；J5 固定；松手后停在原处 | 松手后下坠或漂移 | 通过（第一轮） |
| 4 | **Exit Teaching** | 在当前 J1 下把 J2–J5 收回 prep，J1 在 prep 转回，然后回 home、切回 POSITION_PID，显示 `STOWED` | 同第 2 步 | 第一轮通过；第二轮急停，见下 |
| 5 | 再次进入，拖动中按 **Emergency Stop**，再按 **Reset from ESTOP** | 硬弹簧保持住机械臂（仍为 IMPEDANCE）；复位后走正常退出流程回 `STOWED` | 急停后机械臂下坠 | 待测 |
| 6 | 把 J2 或 J3 慢慢推向限位，再推过去 | 先感到软墙；越过 0.06 rad 后 1 s 内被拉回，0.5 s 后恢复可拖动 | 拉回动作过猛 | 第一轮：墙太窄；见下 |
| 7 | 进入，**Start Recording**，慢拖 10–20 s，**Stop Recording**，退出 | 生成新的 `~/remibot_teach/teach_<日期>_<时间>.json` | — | 通过（teach_20261203_143319，68.6 s） |
| 8 | **Enter Working State → Enter Prep Pose → Replay Latest** | J1 在 prep 转到起始角，MoveIt 走到第一个点，以 ≤ 0.5 rad/s 回放，回到 prep | MoveIt 那一段比预期快（见下） | 待测 |
{: .test-record}

**第 8 步注意 MoveIt 那一段。** URDF 里没有速度限制，TOTG 会退回到 1 rad/s、1 rad/s²，并且忽略速度缩放系数（见[运动规划第 6 节](../motion-planning_CN/)）。看一下 *MoveIt* 窗格里有没有"关节速度限制未定义"的警告；无论有没有，任务板上那条待确认项都可以就此关闭。

**测试后保留：** 录制文件、`data/recordings` 里最新的文件；如果有失败，再保留状态管理器和 teach controller 两个窗格的输出。

### 结果与发现（12 月 3 日）
{: #findings}

**第一轮（14:30）。** 进入、拖动、退出和录制都正常。拖动范围还是 12 月 2 日台架测试时围着 prep 划的小框：69 秒的录制里 J2 有 36 秒顶在 0.85 的墙上，被接住 5 次，J3 5 次，J4 2 次。之后按 URDF 自碰撞扫描放宽了范围，J4 下限改为随 J3 变化。

**第二轮（15:13，`teach_20261203_151313`，211 秒）。** 三个现象：J3"不动了"，J2 越来越拽不动，Exit Teaching 最后急停（`tracking error … rad`，即返回途中 0.3 rad 的跟踪检查）。根因（已由驱动的力矩数据确认）：

1. 40 秒时 J3 到达 +2.127 rad，正好是 `set_hardware_limits.py` 写进驱动的位置限位（0…2.182 软件范围的 95%）。放宽后的 J3 范围（墙 2.10、接住 2.16）超过了它。
2. 此后 13 号驱动仍在应答，但不执行任何指令：力矩只跟速度有关（−11.6 N·m/(rad/s)，即电机在制动），与前馈和接住弹簧无关。J3 以 0.03–0.04 rad/s 匀速下沉，穿过 0.20 的墙一直沉到 0.006，用手也很难拉回（[报告第 3 节](../teach-report_CN/#run2)）。
3. J3 低于接住点后，控制器每 1.5 秒重新接住一次，而接住时所有关节都被硬弹簧固定。这 37 秒里 J2 的平均速度只有之前的三分之一，这就是"J2 拽不动"。看起来 J2 和 J3 耦合，其实是松掉的前臂跟着 J2 晃。
4. J4 下限紧，是因为它随 J3 变化，而 J3 已经沉到 0.24 左右。J4 也有一次越过了它的固件限位（+1.146），到了 +1.19。
5. 退出时松掉的 J3 跟不上返回路径：跟踪误差、保持、急停。

**修改（feat/impedance-control）。** 所有拖动范围加上接住余量，现在都至少离固件限位 0.03 rad，读取设置时会检查：J3 0.20–2.00，J4 −1.65–1.00。J4 随 J3 的表格换成了更细的扫描（墙处 15 mm、接住处 10 mm）。范围接住后关节回不来时，现在会保持并报出是哪个关节，不再循环接住。

**第三轮（15:32，`teach_20261203_153209`）。** J2 往前倒，手动断电。J2 的驱动（ID 12）在 118.6 秒停止应答，5.7 秒后回来时位置计数已经重新开始，说明它复位了；软件保护是在这之后才触发的。同时暴露了一个缺口：丢失一个驱动时，示教控制器停止发送，其余关节没有被锁住。时间线、证据和待查原因见 [12 月 3 日报告](../teach-report_CN/#run3)。

## 5. 录制与轨迹库
{: #library}

12 月 4 日写好，只通过了离线测试，尚未上机。这是示教–回放流程的第 1 阶段，编辑器和相机录制在后面。

**录制保存什么（格式 2）。** 录制期间每 10 ms 记录一次：关节角度、关节速度、实测关节力矩，以及示教控制器的每次状态变化（接住、保持等）和发生时间。文件里还有固定的编号（`teach_<日期>_<时间>`，也是文件名）、标题、说明，以及几项设置信息。录下的数据之后不会再改：只能修改标题和说明；**Move to Trash** 把文件移到 `~/remibot_teach/.trash/`，需要时可以再移回来。格式 1 的文件（只有角度，50 Hz，12 月 4 日之前）仍然可以读取。

**Trajectories 标签页。** 按从新到旧列出录制，显示标题、时间、时长和采样数。选中一条后显示详细信息、五个关节角度随时间的曲线（单位为度）、被接住或保持的位置（虚线标记），以及能否回放（按回放限速放慢后需要多长时间）。录制停止后，标签页会自动选中新文件并请你起标题。**Replay** 把选中的编号发给状态管理器，和 **Replay Latest** 一样只在 AUTO 模式的 PREP_POSE 下可用。

<figure class="report-figure">
<a href="{{ '/assets/trajectory-library-2026-12-04.png' | relative_url }}"><img src="{{ '/assets/trajectory-library-2026-12-04.png' | relative_url }}" width="1300" height="640" style="height:auto" alt="Trajectories 标签页：左侧是 12 月 3 日的五条录制；右侧是选中的 teach_20261203_163029，显示编号、时间、88.2 秒时长、数据通道、预计回放 151.9 秒，以及 J1 到 J5 在 88 秒内的角度曲线（度），下方是 Title and Description、Move to Trash 和 Replay 按钮。"></a>
<figcaption>Trajectories 标签页，显示 12 月 3 日的录制（格式 1，因此没有速度、力矩和标记）。</figcaption>
</figure>

**后续阶段。**

| 阶段 | 内容 |
| --- | --- |
| 2. 编辑器 | 五条关节轨道共用一条时间轴；裁掉首尾、删除所有关节都静止的停顿、在速度和加速度限制内平滑并重新分配时间；每个结果都检查关节限位、驱动限位和自碰撞，在 RViz 里预演，并另存为指向原始录制的新版本 |
| 3. 单关节操作 | 冻结不该动的关节；把操作者逐个关节完成的动作合并成同时运动；每次操作后做同样的检查 |
| 4. 相机 | 用同一时钟录制图像和关节数据；导出用于策略学习 |

**12 月 4 日确定的两条限制。** 单独裁剪某个关节的轨道，会让它和其他关节在时间上错开，末端走出一条从未示范过的路径；因此单关节编辑只限于第 3 阶段的几种操作，并且每次都重新检查。整理后的轨迹配上相机回放，每张图像对应的动作都相同，策略会学会忽略图像；diffusion policy 的训练数据需要有变化的示范（带相机直接示教、遥操作，或由分段示范生成变体）。整理后的轨迹回放用于技能库。
