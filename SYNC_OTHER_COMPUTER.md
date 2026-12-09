# Bringing the other computer up to date

**For Claude Code on the team's second computer (the laptop).** The user will say something like *"nézd meg, mi új a GitHubon, és hozd szinkronba ezt a gépet"* ("see what's new on GitHub and bring this computer up to date"). Do the steps below in order. Tell the user what you are doing in simple words (they usually write in Hungarian, so answer in Hungarian). Give click-by-click instructions for the steps only they can do.

Goal: this computer ends up in the same state as the first computer: the same code (with all the Pedro Pathing / Pinpoint / Panels work), the same build, the same docs, and a working robot connection.

If the Quickstart folder does not exist yet, this is a brand-new computer: follow `CLAUDE.md` → "Setting up a new computer" instead, then come back to step 6.

## Which branch is "the latest"

- **As of 2026-12-09 the newest code is on the branch `claude/friendly-pasteur-3fdk7o`**, not on `master`. It holds the Pedro Pathing odometry, the Pinpoint, Panels, auto shooting, the Vault and these docs. Most of it is not yet confirmed on the robot, so it has not been merged into `master` yet (team rule: `master` = robot-verified code).
- If the user names a branch, use that one. Otherwise list the branches on GitHub, newest first, and show the user the top few before you switch:
  `git for-each-ref --sort=-committerdate refs/remotes/origin --format="%(committerdate:short) %(refname:short) %(subject)"`
- If this branch has been merged into `master` since then (`git branch -r --merged origin/master` lists it), use `master`.

## Steps

1. **Go to the project folder:** `%USERPROFILE%\StudioProjects\Quickstart` (Git Bash: `cd ~/StudioProjects/Quickstart`). Ask the user not to edit anything in Android Studio until step 8.

2. **Keep this computer's own work safe. Never throw anything away.** Check for:
   - uncommitted changes: `git status`
   - local commits that are not on GitHub: `git log --branches --not --remotes --oneline`
   - stashes: `git stash list`

   If any of these show something, tell the user what it is (which files, what changed), then save it on a new local branch:
   `git switch -c laptop/backup-<today's date>`, `git add -A`, `git commit -m "Laptop work saved before sync"`. Ask the user before pushing that branch. Never use `git reset --hard`, `git checkout -- .` or `git clean` here.

3. **Repo settings** (skip what is already set):
   - author: `git config user.name "deltateamftc-glitch"` and `git config user.email "deltateamftc-glitch@users.noreply.github.com"`
   - Pedro's repo as `upstream`: `git remote add upstream https://github.com/Pedro-Pathing/Quickstart.git` (check first with `git remote -v`)

4. **Get the latest code:**
   - `git fetch origin --prune`
   - `git switch <branch>` (for a branch that exists only on GitHub this creates the local copy and links it to `origin/<branch>`)
   - `git pull --ff-only`
   - Check: `git status` says "up to date with 'origin/<branch>'" and the working tree is clean, and `git log -1 --oneline` matches `git log -1 --oneline origin/<branch>`.
   - If `git pull --ff-only` refuses (the local branch went its own way), stop and tell the user. Do not force anything.

5. **Read the docs that just arrived:** `CLAUDE.md` (it changed: robot config, Pinpoint, Pedro, Panels), `FEATURE_LIST.md`, and in `FTC_HANDOFF.md` the dated notes from 2026-12-07 onward. Claude on this computer does not share memory with the first computer: everything it needs is in these files and in `Vault/`.

6. **`local.properties`:** it must exist in the Quickstart folder (git ignores it, so `git pull` never brings it). One line with this computer's Android SDK path, e.g. `sdk.dir=C\:\\Users\\<name>\\AppData\\Local\\Android\\Sdk`. Check that the folder really exists.

7. **Online build, to download the new libraries.** Since 2026-12-08 the code uses **Panels** (`com.bylazar:fullpanels:1.0.20`, from the new Maven repo `https://mymaven.bylazar.com/releases` in `build.dependencies.gradle`). This computer has never downloaded it, so the offline compile check would fail. Run once with internet, in the background (5–15 minutes the first time):
   `JAVA_HOME="/c/Program Files/Android/Android Studio/jbr" ./gradlew :TeamCode:assembleDebug`
   "BUILD SUCCESSFUL" = done. After that the normal offline compile check from `CLAUDE.md` → "Tooling" works. If `mymaven.bylazar.com` or `repo.dairy.foundation` can't be reached, the network is blocking it (school Wi-Fi?): try another network. Pedro (`com.pedropathing:revhub:3.0.1`, `tuning:1.0.1`) and SDK 12.0.0 were already used before 2026-12-08, so they are probably cached already.

8. **Android Studio (the user does this):**
   - Open Android Studio. If the project is not open: **File → Open** → `Quickstart` folder → **Trust Project**.
   - **File → Sync Project with Gradle Files** (or the small elephant icon at the top right), and wait until the bar at the bottom is done.
   - If it offers to upgrade the Android Gradle Plugin: **Don't ask again / Cancel**. Versions only change by merging Pedro's quickstart (see `CLAUDE.md` → "Versions").
   - The branch name in the top-left toolbar must be the branch from step 4.
   - The run configuration dropdown at the top must say **TeamCode**.
   - Project view: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` should now have `PedroOdometry.java`, `PinpointReset.java`, `GoToPose.java`, `FieldLocalizer.java`, the `pedro/` folder (`Constants.java`, `Tuning.java`) and in `experimental/` the new `PinpointCalibration`, `GoHomeTuner`, `SecondaryTeleOp`, `ServoTest`, `CameraServoTest`.

9. **"Connect robot" shortcut:** check that the user's desktop (`[Environment]::GetFolderPath('Desktop')`, may be inside OneDrive) has a "Connect robot" shortcut to `connect_robot.cmd` in the Quickstart folder. If not, create it (`CLAUDE.md` → "Setting up a new computer", step 8).

10. **Test with the robot (the user does this, when the robot is on):**
    - Join the robot's Wi-Fi, double-click **Connect robot**: it should say `connected to 192.168.43.1:5555`.
    - In Android Studio pick "REV Robotics Control Hub v1.0" in the device dropdown, then **Run ▶**. This puts the laptop's code on the robot. **The robot always runs whatever was deployed last, from either computer**, so deploy only the branch you mean to.
    - **Panels** (Pedro's live field view + telemetry): on the robot Wi-Fi open http://192.168.43.1:8001 in **Edge or Chrome** (not in Claude's built-in browser pane, which blocks Panels' websocket). Pedro's tuner page: http://192.168.43.1:10158. Start Main TeleOp, and the robot should move in Panels' field picture when it is pushed.
    - **Laptop gamepad (optional):** Main reads a gamepad plugged into the laptop through Panels while `PC_GAMEPAD` is `true` in `Final/MainTeleOp.java`. Plug the gamepad into the laptop, keep Panels open in the browser, and press a button so the browser notices it. Untested so far (stutter, stick direction, Wi-Fi delay unknown). Set `PC_GAMEPAD` to `false` before a competition.

11. **Obsidian (optional):** if Obsidian is installed, **Open folder as vault** → `Quickstart\Vault`. Start at `Home.md`.

12. **Report to the user:** which branch and commit this computer is on now (`git log -1 --oneline`), that the build worked, what they still have to do by hand (Gradle sync, robot test), and anything you saved in step 2.

## Things not to do (they cost us time before)

- **Never build in OnBot Java on the robot.** Old OnBot jars made the robot app crash every minute together with Pedro / Panels (2026-12-08).
- Don't change SDK / Pedro / AGP versions by hand, and don't accept Android Studio's AGP Upgrade Assistant.
- Don't push to GitHub without asking the user.

## Afterwards: working on both computers

- **Before starting work: Git → Pull** (or `git pull`) on your branch. **After finishing: commit + push** (after asking), so the other computer can get it.
- If both computers work on the **same branch**, always pull first and push when done, otherwise you get merge conflicts. Better: each job on its own `feature/...` branch (`CLAUDE.md` → "Working on two computers").
- To check that both computers are equal: `git fetch` and then `git status` on both; both should say "up to date with 'origin/<branch>'" with a clean working tree, and `git log -1 --oneline` should show the same commit.
