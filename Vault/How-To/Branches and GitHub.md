---
tags: [how-to, git]
---
# Branches and GitHub

Repo: https://github.com/deltateamftc-glitch/Quickstart

We work on **two computers** at the same time. Branches keep the work apart until it's ready.

```mermaid
%%{init: { 'gitGraph': { 'mainBranchName': 'master' } } }%%
gitGraph
    commit id: "robot-verified"
    branch feature/servo-arm
    checkout feature/servo-arm
    commit id: "work"
    commit id: "tested on robot"
    checkout master
    merge feature/servo-arm id: "Pull Request"
```

## The rules
- **`master` = the good code**: what worked on the robot and what we'd take to a match. Nobody works directly on it.
- **Every new job gets its own branch**, started from an up-to-date `master`: `feature/<what-it-is>`. Claude cloud sessions make `claude/...` branches; same thing.
- **Commit and push the branch often** so the other computer can get it.
- **Merge into `master`** only when it compiles **and** works on the robot: open a **Pull Request** on GitHub (branch → `master`), check the changes, click **Merge**. Then everyone switches to `master` and pulls.
- Before starting work: **Git → Pull**.
- The robot runs **whatever branch was deployed last**.

## Android Studio clicks
The branch menu = the branch name in the top-left toolbar.

| I want to… | Clicks |
|---|---|
| Start a new job | Switch to `master`, **Git → Pull**, then branch menu → **New Branch…** → name → **Create** |
| Open a branch from the other computer | **Git → Fetch**, branch menu → **Remote Branches** → `origin/<name>` → **Checkout** |
| Save my work to GitHub | **Git → Commit…** (Ctrl+K), then **Git → Push…** (Ctrl+Shift+K) → **Push** |
| Get new `master` work into my branch | On your branch: **Git → Merge…** → `master` |

Commit before switching branches. A **merge conflict** happens only if both branches changed the same lines; Claude can resolve those.

Related: [[Deploy to the Robot]], [[Use This Vault]]
