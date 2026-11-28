---
layout: handbook
lang: zh-CN
translation_key: git-workflow
title: Git 工作流
section: Start here
nav_order: 2
permalink: /guides/git-workflow_CN/
legacy: mac-to-lab-pc
summary: 把改动从 Mac 送到 Ubuntu 实验台，并为每次实验保存准确的提交号。
---

## Ubuntu 工作会话交接

每次开始时先写本次任务单，注明日期、基线分支和提交、建议修改的入口、测试命令、预期结果与回退方法。Ubuntu 端从 GitHub 核对代码，在任务分支实施、运行测试并提交，回报提交号、数据片段和仍待验证的事项。可重复使用的排错过程整理进手册，日期与结果写入工作日志。[关节跟踪排错](../tracking-diagnostics_CN/)

<span id="选哪个分支"></span>

## 实验分支
{: #branches}

截至 2026-11-28，三个实验分支在同一条提交链上。测试新版控制台只需检出最后一行的代码分支。

| 分支 | 检查的提交 | 用途 |
| --- | --- | --- |
| `main` | `a11ee42` | 五轴课程版，保留原升降流程，作为对照。 |
| `lab/tracking-recordings` | `9231eb9` | 增加下发目标记录和五轴、六轴数据分析。[记录器测试](../six-axis-test_CN/) |
| `lab/gravity-compensation` | `632f518` | 继承记录器，增加离线重力模型与片段回放。[重力补偿评估](../gravity-compensation_CN/) |
| `lab/console-no-lift` | `a8c2c03` | 继承以上功能，移除升降台，增加反馈健康状态、关节力矩和录制控件。[控制台检查](../launch-profiles_CN/) |

`gh-pages` 单独发布本站。查阅关系时可在 `git fetch origin` 后运行 `git log --oneline origin/main..origin/lab/console-no-lift`；本次核对有 5 个提交。

分支名指向一条开发线，提交号对应一个确定的版本。把提交号写进每次实验记录，分支合并删除后仍能找回那次测试用的代码。

在 Mac 上编辑、提交、推送，再在 Ubuntu 22.04 电脑上编译并验证同一提交。换版本前先停止实机运行，检查实验室电脑尚未提交的修改，并单独备份当地的标定值。

## 在 Mac 上开发

把 `branch` 改成能描述任务的新分支名。运行到提示处时，输入本次修改的文件路径。

```bash
cd ~/kitchen_arm_ws  # or the actual Mac checkout
git status -sb
git fetch origin
branch=lab/my-change
git switch -c "$branch" origin/lab/console-no-lift
# Edit and review the file.
git diff
printf "Edited file path: "
IFS= read -r changed_file
git add -- "$changed_file"
git commit -m "Describe the change"
git push -u origin "$branch"
git rev-parse --short HEAD
```

## 在 Ubuntu 上测试

本轮使用 `lab/console-no-lift`。在实验室电脑上停止正在运行的上位机，确认工作区干净后，在新终端执行。

```bash
cd ~/kitchen_arm_ws
git status -sb
git fetch origin
git switch lab/console-no-lift
git pull --ff-only
git rev-parse --short HEAD
source /opt/ros/humble/setup.bash
source ~/motor_test_ws/install/setup.bash
colcon build --packages-select remibot_console remibot_bringup
source install/setup.bash
python3 -m unittest discover -s src/remibot_console/test -p 'test_*.py'
python3 scripts/gravity_model.py --poses src/remibot_bringup/config/poses.yaml
ros2 run remibot_console kitchen_arm_gui --backend mock
```

把短提交号和 Mac 上的输出对照，连同测试结果一并保存。如果 `git status -sb` 显示标定或源码有修改，先用 `git diff` 核对。需要回到五轴基线时，在干净的工作目录运行 `git switch main`、重新构建，再在新终端加载环境。

## 合入通过测试的改动

本轮建议在 `lab/console-no-lift` 继续联调，三个实验分支之间不需要互相合并。合入 `main` 前核对以下两项。

1. **力矩缺测。** 在 `a8c2c03`，五轴位置反馈新鲜而原始 `effort` 为空时，反馈桥仍报告 `ok` 并发布五个零。复核 `/md/joint_states` 的轴名与 effort 长度。修复后，缺测轴应显示 `--` 并排除在残差统计之外，真实零力矩仍应显示为零。
2. **台架验收。** 记录测试 SHA，核对 Mock 状态切换、实机回到 home 后进入 STOWED，以及一个完整片段的录制和离线重力回放。History 中的 **Gravity replay** 只读取文件；**Replay to ROS** 会在当前 ROS 域重发包内话题，其中可能包含电机指令，只在与实机隔离的 ROS 域使用。

通过后可从 `lab/console-no-lift` 向 `main` 提交一个 PR，附测试 SHA 和片段 ID。仍用于对照的分支可以保留。团队清理远端分支后，本机用以下命令刷新。

```bash
git fetch --prune origin
git branch -r
```

`--prune` 清理本机记录的旧远端分支名。本地创建的分支仍会保留，可以在[已合并的 PR](https://github.com/peiyuwang1018/kitchen_arm_ws/pulls?q=is%3Apr+is%3Amerged) 查阅改动和讨论。

## 更新在线手册

手册由 `gh-pages` 分支发布。单独建一个工作目录，就可以在写文档的同时保留实验代码所在分支。首次在代码仓库中运行下面的命令，已有手册目录时直接进入即可。

```bash
git fetch origin
git worktree add ../remibot-handbook gh-pages
cd ../remibot-handbook
# Example: edit the Git workflow chapter.
git diff -- guides/git-workflow.md guides/git-workflow_CN.md
git add guides/git-workflow.md guides/git-workflow_CN.md
git commit -m "Update the lab handbook"
git push origin gh-pages
```

英文与中文的 Markdown 文件成对维护，例如 `guides/git-workflow.md` 和 `guides/git-workflow_CN.md`。两种语言共用 `translation_key`。内容有变化时同步修改两页，再查看 [GitHub Actions 的发布结果](https://github.com/peiyuwang1018/kitchen_arm_ws/actions)。
