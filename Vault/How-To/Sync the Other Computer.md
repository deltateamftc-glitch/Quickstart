---
tags: [how-to, setup, git]
updated: 2026-12-09
---
# Sync the Other Computer

When one computer (e.g. the laptop) is behind the other: open **Claude Code** in the `Quickstart` folder on the computer that is behind and say:

> *Nézd meg, mi új a GitHubon, és hozd szinkronba ezt a gépet a SYNC_OTHER_COMPUTER.md szerint.*

Claude does the steps in `SYNC_OTHER_COMPUTER.md` (repo root). If that file is not on this computer yet, Claude first runs `git fetch` and reads it from GitHub.

## What happens, in short
1. This computer's own unsaved work goes onto a **backup branch** first (nothing gets thrown away).
2. `git fetch` + switch to the newest branch (on 2026-12-09: `claude/friendly-pasteur-3fdk7o`) + `git pull`.
3. One **online build** downloads the new libraries (Panels, since 2026-12-08).
4. You: Android Studio → **File → Sync Project with Gradle Files**, and **don't** accept an AGP upgrade ([[Upgrade SDK and Pedro]]).
5. You, with the robot on: **Connect robot**, Run ▶, and open **Panels** at http://192.168.43.1:8001 in Edge / Chrome ([[Pedro Pathing]]).

Both computers are equal when `git status` says "up to date" and `git log -1` shows the same commit on both.

Related: [[Branches and GitHub]], [[Set Up a New Computer]], [[Deploy to the Robot]]
