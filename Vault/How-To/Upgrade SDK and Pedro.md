---
tags: [how-to, versions]
---
# Upgrade SDK and Pedro

Current versions: FTC SDK **12.0.0**, Pedro Pathing **3.0.1**, Android Gradle Plugin (AGP) **8.13.2**, Gradle **9.1.0**.

> [!danger] Never accept Android Studio's "AGP Upgrade Assistant"
> It bumps versions that the FTC SDK isn't made for. Click **Don't ask again** / **Cancel**. See [[Lessons Learned]].

## How to upgrade
Our repo is a fork of **Pedro Pathing's Quickstart**, which follows the official FTC SDK. When they release an update:

```
git fetch upstream
git merge upstream/master
```
(`upstream` = https://github.com/Pedro-Pathing/Quickstart.git)

Don't edit version numbers by hand. Do it on its own branch ([[Branches and GitHub]]), compile, test on the robot, then merge.

Last upgrade: **2026-09-30** to SDK 12.0 / Pedro 3.0.1. SDK 12.0 only broke AprilTag code (we have none).
