---
layout: handbook
lang: en
translation_key: git-workflow
title: Git workflow
section: Start here
nav_order: 2
permalink: /guides/git-workflow/
legacy: mac-to-lab-pc
summary: Move a change from the Mac to the Ubuntu test bench and record the exact commit you tested.
---

## Hand off an Ubuntu work session

Start each session with a dated task brief. Include the base branch and commit, code entry points, test commands, expected results and rollback. On the Ubuntu PC, verify the source on GitHub, implement on the task branch, test and commit. Return the commit, segment IDs and outstanding checks. Document reusable diagnostics in a guide and link each dated result from the work log. [Diagnose joint tracking](../tracking-diagnostics/)

<span id="which-branch-should-i-use"></span>

## Experiment branches
{: #branches}

On 2026-11-28 the three lab branches form one commit chain. Use the last code branch in the table for the current console.

| Branch | Reviewed commit | Use |
| --- | --- | --- |
| `main` | `a11ee42` | Five-axis course baseline with the original lift sequence. |
| `lab/tracking-recordings` | `9231eb9` | Adds dispatched references and five- and six-axis recording analysis. [Recorder test](../six-axis-test/) |
| `lab/gravity-compensation` | `632f518` | Includes the recorder, offline gravity model and segment replay. [Gravity evaluation](../gravity-compensation/) |
| `lab/console-no-lift` | `a8c2c03` | Includes both earlier branches, removes the lift and adds feedback health, torque display and recording controls. [Console checks](../launch-profiles/) |

`gh-pages` publishes this handbook independently. After `git fetch origin`, use `git log --oneline origin/main..origin/lab/console-no-lift` to inspect the chain. It contained five commits at review.

A branch name points to a line of work. A commit ID identifies a fixed revision. Save the commit ID with each experiment so the same code can be recovered after its branch is retired.

Use the Mac to edit, commit and push. Use the Ubuntu 22.04 PC to build ROS 2 Humble and validate the same commit. Do not move an energized robot between software revisions. Set aside local calibration and inspect any uncommitted work on the lab PC before switching branches.

## Develop on the Mac

 Set `branch` to a new descriptive branch name. Stage the specific file you edited.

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

## Test on the Ubuntu PC

Use `lab/console-no-lift` for this round. Stop the running console, check for local edits, then use a fresh terminal on the bench PC.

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

Compare the short SHA with the Mac. Record it with the test outcome. If `git status -sb` lists edited calibration or source files, inspect them with `git diff` before switching. Use `git switch main` to return to the course baseline on a clean tree, rebuild and start a new sourced shell before the next test.

## Finish a code change

Continue integration on `lab/console-no-lift`. Its history already contains both earlier lab branches. Two checks matter before merging into `main`.

1. **Missing effort.** At `a8c2c03`, fresh positions on all five axes with an empty raw `effort` array produce an `ok` health status and five reported zeros. Compare names and effort lengths on `/md/joint_states`. After correction, missing measurements should display as `--` and be excluded from torque residuals. A measured zero should still display as zero.
2. **Bench acceptance.** Record the tested SHA. Verify the mock transitions, the physical return to home before STOWED, and recording and offline gravity replay for one complete segment. In History, **Gravity replay** reads files. **Replay to ROS** republishes recorded topics in the current ROS domain, potentially including motor commands. Use that action only in a domain isolated from the hardware.

Once these checks pass, a single PR from `lab/console-no-lift` into `main` covers the stack. Include the tested SHA and segment IDs. Keep branches still used for baseline comparisons. After the team retires a remote branch, refresh local tracking names.

```bash
git fetch --prune origin
git branch -r
```

Pruning updates remote-tracking names on that computer. Any local branch you created still exists. GitHub keeps the discussion and changes in the [merged pull request](https://github.com/peiyuwang1018/kitchen_arm_ws/pulls?q=is%3Apr+is%3Amerged).

## Publish a handbook edit

 The site builds from the `gh-pages` branch. A separate checkout lets you edit the page while keeping the code checkout on its experiment branch. From the code checkout, create the handbook worktree once:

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

Edit matching English and Chinese Markdown files together, for example `guides/git-workflow.md` and `guides/git-workflow_CN.md`. The pair shares a `translation_key`.

[View repository Actions](https://github.com/peiyuwang1018/kitchen_arm_ws/actions).
