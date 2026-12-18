---
tags: [how-to, git]
updated: 2026-12-18
---
# Branches and GitHub

Repo: https://github.com/deltateamftc-glitch/Quickstart

Since 2026-12-18 **both computers work on one branch: `master`**. Before that the work sat on `claude/friendly-pasteur-3fdk7o`, and unpushed changes on both computers had to be merged by hand.

## The rules
- **Before you start: Git → Pull.** On both computers, every time.
- **After every finished change: commit + push.** Also at a competition, as soon as there is internet.
- `master` = the **newest** code. What is not tried on the robot yet is in [[Robot Test Checklist]].
- The robot runs **whatever was deployed last**, from either computer: commit what you deployed.
- No new branches, unless we decide to try something big.

## Android Studio clicks
The branch name is in the top-left toolbar. It must say `master`.

| I want to… | Clicks |
|---|---|
| Get the other computer's work | **Git → Pull…** → **Pull** |
| Save my work to GitHub | **Git → Commit…** (Ctrl+K), then **Git → Push…** (Ctrl+Shift+K) → **Push** |

**Push refused?** The other computer pushed in between. Pull first, then push again. If both changed the same lines (a **merge conflict**), ask Claude. Never use "Force Push".

Related: [[Deploy to the Robot]], [[Sync the Other Computer]], [[Use This Vault]]
