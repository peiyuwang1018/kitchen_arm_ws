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

<figure class="tfig ss26-plate">
  <div class="ss26-panels cols-2 portrait-pair">
    <div class="ss26-clip portrait">
      <video controls="controls" muted="muted" playsinline="playsinline" preload="metadata" data-loop width="1080" height="1512" aria-label="推动 J2 后松手，再握住末端引导后松手" poster="{{ '/assets/drag-teaching-2026-12-03-release.jpg' | relative_url }}">
        <source src="{{ '/assets/drag-teaching-2026-12-03-release.mp4' | relative_url }}" type="video/mp4">
        <a href="{{ '/assets/drag-teaching-2026-12-03-release.mp4' | relative_url }}">推动 J2 后松手，再握住末端引导后松手</a>
      </video>
      <span>推一下 J2 后松手：机械臂停在原处。然后握住末端引导，再次松手。</span>
    </div>
    <div class="ss26-clip portrait">
      <video controls="controls" muted="muted" playsinline="playsinline" preload="metadata" data-loop width="1080" height="1512" aria-label="握住机械臂末端引导经过几个姿态" poster="{{ '/assets/drag-teaching-2026-12-03-guide.jpg' | relative_url }}">
        <source src="{{ '/assets/drag-teaching-2026-12-03-guide.mp4' | relative_url }}" type="video/mp4">
        <a href="{{ '/assets/drag-teaching-2026-12-03-guide.mp4' | relative_url }}">握住机械臂末端引导经过几个姿态</a>
      </video>
      <span>握住末端引导经过几个姿态，J4 随手转动。</span>
    </div>
  </div>
  <figcaption><b>机械臂上的拖动示教，12 月 3 日 16:33</b>（16:26 那一轮，驱动 12 复位前两分钟）。两段视频均以 2 倍速播放，角上有标注；手机 HDR 视频已转换，无声音。</figcaption>
</figure>

## 1. 操作方法
{: #operate}

| 步骤 | GUI（State Controls） | 手柄 |
| --- | --- | --- |
| 从 STOWED、AUTO 开始 | **Enter Teaching** | **Share** |
| 等待：在 home 切到 IMPEDANCE，然后 home → prep，在 prep 开始示教（12 月 4 日起；之前还会把 J1 转到 1.867） | 状态 `TEACH_ENTERING` | |
| 用手拖动 J1–J4（J5 固定） | 状态 `TEACHING` | |
| 录制 | **Start Recording** / **Stop Recording** | **L1** 切换 |
| 退出：回 prep、回 home、切回 POSITION_PID | **Exit Teaching** | **Share** |
| 回放最新的录制（READY、PREP_POSE、AUTO） | **Replay Latest** | **Share** |
| 命名、查看或回放任意录制 | 标签页 **Trajectories**（[第 5 节](#library)） | |
| 把录制整理成干净的版本 | 标签页 **Trajectory Editor**（[第 6 节](#editor)） | |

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

<figure class="tfig ss26-plate">
  <div class="ss26-clip landscape clip-single">
    <video controls="controls" muted="muted" playsinline="playsinline" preload="metadata" data-loop width="1280" height="720" aria-label="上位机在 RViz 中预演一条录制，然后机械臂回放这条录制" poster="{{ '/assets/drag-teaching-2026-12-04-replay.jpg' | relative_url }}">
      <source src="{{ '/assets/drag-teaching-2026-12-04-replay.mp4' | relative_url }}" type="video/mp4">
      <a href="{{ '/assets/drag-teaching-2026-12-04-replay.mp4' | relative_url }}">12 月 4 日回放测试</a>
    </video>
  </div>
  <figcaption><b>12 月 4 日 17:55 的实机回放测试。</b>先是 Trajectories 标签页和 RViz 中对一条录制的预演，然后机械臂从 PREP_POSE 回放这条录制。2 倍速，无声音；拍摄于当晚驱动 12 出故障之前。</figcaption>
</figure>

**后续阶段。**

| 阶段 | 内容 |
| --- | --- |
| 2. 编辑器（12 月 4 日写好，[第 6 节](#editor)） | 五条关节轨道共用一条时间轴；裁掉首尾、删除所有关节都静止的停顿、在速度和加速度限制内平滑并重新分配时间；每个结果都检查关节限位、驱动限位和自碰撞，在 RViz 里预演，并另存为指向原始录制的新版本 |
| 3. 单关节操作 | 冻结不该动的关节（编辑器里已有）；把操作者逐个关节完成的动作合并成同时运动；每次操作后做同样的检查 |
| 4. 相机 | 用同一时钟录制图像和关节数据；导出用于策略学习 |

**12 月 4 日确定的两条限制。** 单独裁剪某个关节的轨道，会让它和其他关节在时间上错开，末端走出一条从未示范过的路径；因此单关节编辑只限于第 3 阶段的几种操作，并且每次都重新检查。整理后的轨迹配上相机回放，每张图像对应的动作都相同，策略会学会忽略图像；diffusion policy 的训练数据需要有变化的示范（带相机直接示教、遥操作，或由分段示范生成变体）。整理后的轨迹回放用于技能库。

## 6. 轨迹编辑器
{: #editor}

12 月 4 日写好，只通过了离线测试，尚未上机。这是流程的第 2 阶段。

**思路。** 编辑从不改动录制本身。一次编辑就是按顺序作用在原始录制上的一串操作；保存时写出新的库文件 `<录制编号>_v1`、`_v2` ……，文件里记着来源编号和操作列表。因此打开已保存的版本时，打开的是它的原始录制加上这串操作，可以继续编辑，也随时可以重建。版本和录制一样出现在轨迹库里（Id 一行写明它来自哪条录制），回放方式也一样。

**操作。**

| 操作 | 作用 |
| --- | --- |
| Keep Only Selection | 裁剪：保留选中的时间段，去掉两头 |
| Cut Out Selection | 删掉选中的时间段，两侧用一段平滑（五次多项式）运动接起来，时长按回放限速计算 |
| Shorten Pauses | 所有关节都静止（低于 0.03 rad/s）且持续至少 0.6 秒的段落缩短到 0.2 秒；两个数值都可调 |
| Smooth | 对所有角度做高斯平滑（σ 以毫秒计）；首尾姿态保持不变 |
| Set Speed | 整体加快或放慢（0.1–4 倍） |
| Freeze Joint | 该关节在整条轨迹中保持起始角度 |

在关节轨道上拖动即可选择时间段（也可以直接输入起止时间）；鼠标悬停可读出该时刻五个关节的角度。灰线是上一步编辑之前的轨迹。**Undo Last** 和 **Reset** 作用于操作列表。

**结果与检查。** 每次编辑后，版本以 100 Hz 重新采样，并整体放慢，直到没有关节超过回放限速（J1–J3 为 0.5 rad/s，J4–J5 为 0.8 rad/s）；速度的算法和回放时一致，所以回放会严格按这个时长执行。每个版本还会做一次 30 ms 的平滑：驱动器大约以 70 Hz 上报，而控制器以 100 Hz 记录，由此产生的时间抖动看起来像速度尖峰，曾让回放把动作放慢到 2.5 倍（12 月 3 日的录制）；这次平滑对角度的改变远小于 1°。检查项：

- **错误（不能保存）：** 关节离驱动器位置限位不到 1.1°（0.02 rad）（与 `set_hardware_limits.py` 相同的 95% 规则；J2、J3 在 home 处可以停在 0）；相邻采样之间跳变超过 0.05 rad；没有剩下任何运动。
- **警告：** 关节加速度超过 143°/s²（J1–J3）或 229°/s²（J4–J5）；版本开始或结束时仍有关节在动（回放会突然起步或急停）。
- **Check Self-Collision** 对版本运行 `scripts/trajectory_collision_check.py`：使用 URDF 碰撞网格和 MoveIt 检查的连杆对，每 0.05 秒一次，余量 10 mm。需要先执行一次 `pip install trimesh python-fcl`；一分钟的运动大约需要 15 秒。不包括：线缆、夹爪、桌面和厨房场景。

Result 下面的表格列出每个关节在实际回放时的范围、最大速度和最大加速度。

**Preview in RViz** 在 MoveIt 的 RViz 窗口里把版本播放一遍，机械臂不动：上位机把回放时会发送的那些点（去掉首尾静止段，每 0.05 秒一个）发到 `/display_planned_path`，MotionPlanning 显示里的 *Planned Path* 按实际时间播放，规划中的机械臂在半透明的当前机械臂上方运动。从 PREP_POSE 到第一个点、以及回到 PREP_POSE 的两段由 MoveIt 在回放时才规划，不在预演里。没通过检查的版本也可以预演，用来看问题出在哪里。Trajectories 标签页里的同名按钮可以预演任意录制或版本；因为机械臂不动，所以在任何状态下都能用。

<figure class="report-figure">
<a href="{{ '/assets/trajectory-editor-2026-12-04.png' | relative_url }}"><img src="{{ '/assets/trajectory-editor-2026-12-04.png' | relative_url }}" width="1500" height="900" style="height:auto" alt="Trajectory Editor 标签页，打开录制 teach_20261203_163029：缩短停顿并平滑后，J1 到 J5 五条轨道共用 41 秒的时间轴，选中 30.5 到 33 秒，悬停框显示 14 秒处的五个角度；右侧是工具、操作列表、结果（录制 88.2 秒，编辑后 41.4 秒，回放 63.2 秒，放慢 1.53 倍）、范围/最大速度/最大加速度表、检查结论、碰撞检查按钮和保存栏。"></a>
<figcaption>12 月 3 日第四轮的录制经过 Shorten Pauses 和 Smooth 后：88 秒的录制变成 63 秒的回放；按钮下方那行是 Preview in RViz 的反馈（离线截图）。</figcaption>
</figure>

**分开测试录制和编辑器。** 编辑器是单独的标签页，录制、轨迹库和回放都不依赖它。不带编辑器启动上位机：

```bash
REMIBOT_EDITOR=0 ./start_kitchen_arm.sh hardware
```

或者 `ros2 run remibot_console kitchen_arm_gui --backend ros2_state --no-editor`。没有编辑器时，轨迹库里的 **Edit Trajectory…** 按钮会隐藏。如果编辑器加载失败，上位机照常启动，只是没有这个标签页，并在日志里说明原因。

**尚未实现：** 把逐个关节完成的动作合并成同时运动（第 3 阶段）。
