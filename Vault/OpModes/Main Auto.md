---
tags: [opmode, experimental, autonomous, odometry, untested]
file: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/experimental/MainAuto.java
ds-name: Main Auto
updated: 2026-12-10
---
# Main Auto

File: `experimental/MainAuto.java`. On the DS: **"Main Auto"**, group "Auto" (the Autonomous list). Not `@Disabled` (being tested). After it ends, the DS selects [[Main TeleOp]] by itself. Our first autonomous (30 s), made on 2026-12-10 from the team's drawing.

## What it does (red, start PIROS 1 = B1)
1. **First shot:** drives to the nearest shooting spot (red audience-side spot, `SPOT` 0: X 65, Y 68 cm, aim 45°) and shoots for 4 s (`SHOOT_SECONDS`) into the HIVE cell that **starts tipped UP** (`FIRST_CELL` = 0, the audience-side cell C3).
2. **Tip check (camera):** 0.5 s after the shot (`TIP_CHECK_DELAY_S`) it watches that cell's AprilTag group (RED AUDIENCE, tags 34-37) for 1 s (`TIP_CHECK_S`). **Seen before / during the shot and gone now = the HIVE tipped** (that cell went down, the other one is up). **Never seen at all = "CAN'T TELL"**, counted as not tipped (same cell again). The picture is kept bright by our own camera auto exposure (see [[Webcam]]) (since 2026-12-10d; before, a far too dark picture made every check say "tipped").
3. **Corner pollen:** stops next to the A1 corner (55, 55), turns the intake into the corner (225°), pushes gently into the corner (power 0.3, at most 1.5 s, then it just goes on), waits 1 s. Only `m0` (the outermost intake stage at the front) spins inward; **the arm stays UP**: from the floor the intake alone picks the pollen up, the arm is only needed at the flower.
4. **Second shot:** **tipped** → up along the red wall (through X 52, Y 166 cm, the drawn line, away from the flower and the loading zone) to the far spot (`SPOT` 1: X 65, Y 297.8, aim −45°) and shoots into the far cell (C4). **Not tipped** → back to the first spot, shoots into the same cell again.

A **blue** start position gets the mirror image (X → 365.76 − X, heading → 180 − heading; BLUE AUDIENCE / BLUE SCORING tags).

## How it works
- Same INIT as [[Main TeleOp]]: Pinpoint reset + gyro calibration (**robot still**), **LB / RB** = start position (KÉK 1, KÉK 2, PIROS 1, PIROS 2), **TRIANGLE** = recalibrate. Nothing moves during INIT.
- At START: [[Shooter]] soft start + Main's speed controller, ball arm UP, camera UP (tags), intake `m0` on.
- Driving: the shared `GoToPose` controller with Main's `HOME_*` gains ([[Go Home Tuner]]) on the [[Pedro Pathing]] field position. Pedro's own follower is not tuned, so it is not used.
- Shooting: all three [[Intake]] stages feed (Main's powers), the robot holds the spot. A shot waits at most 3 s for AT SPEED (`SHOOTER_SPEED_WAIT_S`).
- **Safety:** each drive has a time limit; **RUNAWAY** (30 cm farther from the target than it has been) or lost odometry **stops the auto** and the robot stands still. The telemetry says where and why.
- The path is a list of steps in `buildPath()` (drive, shoot, tip check, wait, arm, intake): easy to change.
- Main's numbers (arm, camera, intake, shooter, start positions, shooting spots) are **copied** into the file: keep them equal when Main changes.

## Telemetry
time, step (n / all + name), "to go" (cm / deg), "fed", **tip check** (TIPPED, not tipped, or CAN'T TELL if the tags were never seen), **camera** (brightness, exposure, gain, white balance), **tags seen**, shooter rpm, field position. Panels shows the robot and the current target.

## Not checked yet
- `SHOOTER_DIRECTION_DEG` (0 = balls leave over the front; the CAD says the shooter is at the back → 180?). This also decides whether the camera faces the HIVE while shooting: if the tip check says "CAN'T TELL", the camera can't see the cell from the spot (watch "tags seen" there).
- The shooting spots and start positions are first guesses (same as Main's).

Related: [[Main TeleOp]], [[Auto Shooting]], [[AprilTag Aim]], [[Go Home Tuner]], [[Robot Test Checklist]]
