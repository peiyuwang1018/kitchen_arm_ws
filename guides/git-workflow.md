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

## Which branch should I use?

| Branch | Role | When to use it |
| --- | --- | --- |
| `main` | Integrated robot software. The five-axis course baseline is commit [`a11ee42`](https://github.com/peiyuwang1018/kitchen_arm_ws/commit/a11ee42e2f510c31d7e328ab0f4e94f5cbead5a5). | Start new changes here and return here after a test is merged. |
| `lab/tracking-recordings` | Tracking recorder under evaluation on Ubuntu. | Pull this branch for the [six-axis recorder test](../six-axis-test/). |
| `gh-pages` | Source for the published handbook. | Edit a guide or the site design in the handbook worktree. |

A branch name points to a line of work. A commit ID identifies a fixed revision. Save the commit ID with each experiment so the same code can be recovered after its branch is retired.

Use the Mac to edit, commit and push. Use the Ubuntu 22.04 PC to build ROS 2 Humble and validate the same commit. Do not move an energized robot between software revisions. Set aside local calibration and inspect any uncommitted work on the lab PC before switching branches.

## Develop on the Mac

 Set `branch` to a new descriptive branch name. Stage the specific file you edited.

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

## Test on the Ubuntu PC

The first recording change lives on `lab/tracking-recordings`, commit `9231eb9`. On the **Ubuntu PC**, start from a clean checkout. The first switch automatically tracks the fetched branch. On subsequent visits, the same command selects the existing local branch.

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

Compare the short SHA with the Mac. Record it with the test outcome. If `git status -sb` lists edited calibration or source files, inspect them with `git diff` before switching. Use `git switch main` to return to the course baseline on a clean tree, rebuild and start a new sourced shell before the next test.

## Finish a code change

Open a pull request from the tested branch into `main`. Include the commit tested on Ubuntu, the test outcome and any hardware conditions. Once the team merges the PR, use **Delete branch** on that PR. On each computer, refresh the remote branch list:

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
