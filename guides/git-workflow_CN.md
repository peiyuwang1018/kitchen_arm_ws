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

## 选哪个分支？

| 分支 | 用途 | 何时使用 |
| --- | --- | --- |
| `main` | 已集成的机械臂软件。五轴课设基线的提交号为 [`a11ee42`](https://github.com/peiyuwang1018/kitchen_arm_ws/commit/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5)。 | 开始新改动，或回到已经合并的版本。 |
| `lab/tracking-recordings` | 等待 Ubuntu 验证的跟踪记录功能。 | 做[六轴记录器测试](../six-axis-test_CN/)。 |
| `gh-pages` | 在线手册的源码。 | 修改手册内容、图表和页面设计。 |

分支名指向一条开发线，提交号对应一个确定的版本。把提交号写进每次实验记录，分支合并删除后仍能找回那次测试用的代码。

在 Mac 上编辑、提交、推送，再在 Ubuntu 22.04 电脑上编译并验证同一提交。换版本前先停止实机运行，检查实验室电脑尚未提交的修改，并单独备份当地的标定值。

## 在 Mac 上开发

把 `branch` 改成能描述任务的新分支名。运行到提示处时，输入本次修改的文件路径。

```bash
cd ~/kitchen_arm_ws  # or the actual Mac checkout
git status -sb
git fetch origin
branch=lab/my-change
git switch -c "$branch" origin/main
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

第一版跟踪记录功能在 `lab/tracking-recordings` 的提交 `9231eb9`。从干净的工作目录开始。首次切换会跟踪已拉取的远端分支，以后可用相同命令进入本地分支。

```bash
cd ~/kitchen_arm_ws
git status -sb
git fetch origin
git switch lab/tracking-recordings
git pull --ff-only
git rev-parse --short HEAD
source /opt/ros/humble/setup.bash
colcon build --packages-select remibot_console remibot_bringup
source install/setup.bash
```

把短提交号和 Mac 上的输出对照，连同测试结果一并保存。如果 `git status -sb` 显示标定或源码有修改，先用 `git diff` 核对。需要回到五轴基线时，在干净的工作目录运行 `git switch main`、重新构建，再在新终端加载环境。

## 合入通过测试的改动

从测试分支向 `main` 提交 Pull Request，写明 Ubuntu 上测试的提交号、实验结果和硬件条件。团队合并后，在 PR 页面点 **Delete branch**。在两台电脑上刷新远端分支列表。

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
