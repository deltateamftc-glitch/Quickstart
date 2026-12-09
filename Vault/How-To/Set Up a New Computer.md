---
tags: [how-to, setup]
---
# Set Up a New Computer

Easiest way: install **Claude Code**, open it in the `StudioProjects` folder and say *"set up this project on this computer"*. The full checklist is in `CLAUDE.md` ("Setting up a new computer"), and Claude follows it.

## The steps in short
1. **Git** (usually already there).
2. **Android Studio**. Open it once and finish the Setup Wizard: **Standard**, accept every license, **Finish**, wait for downloads.
3. **Get the code** into `StudioProjects\Quickstart` (`git clone https://github.com/deltateamftc-glitch/Quickstart.git`). If GitHub asks you to sign in, do it yourself in the browser.
4. Repo settings: author `deltateamftc-glitch`, remote `upstream` = Pedro's Quickstart.
5. `local.properties` with the Android SDK path.
6. **First build** (5–15 minutes, needs internet).
7. **"Connect robot"** shortcut on the desktop.
8. Android Studio: **File → Open** → `Quickstart` → **Trust Project**, wait for Gradle sync. If it offers an AGP upgrade, **don't** ([[Upgrade SDK and Pedro]]).
9. Test the robot connection ([[Deploy to the Robot]]).
10. **Obsidian:** open the `Vault` folder as a vault ([[Use This Vault]]).

Already set up but behind the other computer? See [[Sync the Other Computer]].
