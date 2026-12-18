---
tags: [opmode, experimental, autonomous, odometry, untested]
file: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/experimental/MainAuto.java
ds-name: Auto kamerával / Auto kamera nélkül
updated: 2026-12-18
---
# Main Auto

Two autonomous OpModes (30 s), group "Auto" (the Autonomous list), both untested. Neither is `@Disabled` (being tested). After either one ends, the DS selects [[Main TeleOp]] by itself. The first one was made on 2026-12-10 from the team's drawing; on 2026-12-10h it was split in two because the camera is not reliable.

| DS name | File | Camera |
|---|---|---|
| **"Auto kamerával"** | `experimental/MainAuto.java` | used for the tip check, second shot |
| **"Auto kamera nélkül"** | `experimental/MainAutoNoCamera.java` (only `useCamera()` = false, everything else is MainAuto's) | **not opened at all**, odometry only |

## "Auto kamerával" (red, start PIROS 1 = B1, order since 2026-12-11b: shot → garden → tip check → shot)
1. **First shot:** drives to the first shooting spot (red `SPOT` 0: **X 65, Y 68 cm, aim 45°** (the first spot; the team tried 57 / 81 / 38° and 37 / 60 / 34° and chose this one again on 2026-12-11)) and shoots for 2 s (`SHOOT_SECONDS`; 4 s until 2026-12-11; shooter aggressive only while feeding) into the HIVE cell that **starts tipped UP** (`FIRST_CELL` = 0: red C3, blue D4).
2. **Baseline look (since 2026-12-11b):** at the first spot, BEFORE feeding, the intake (`m0`) stops and the camera looks at that cell for up to 1 s (`BASELINE_LOOK_S`, after `TIP_SETTLE_S` 0.3 s). The cell is surely UP now, so this proves the camera CAN see its tags from there. It overlaps the shooter spin-up, so it costs almost no time. No tip check right after the shot any more (the HIVE needs ~3 s to tip).
3. **GARDEN pollen (since 2026-12-10h):** per the game manual (10.3.1) the 4 pollen of our GARDEN stand **in a row along the audience wall**, starting in the A1 corner (the red GARDEN tape, 58 cm). So the robot no longer goes into the corner at 45°:
   - turns to 180° (intake toward the red wall) at (100, 50), past the end of the row,
   - goes down next to the audience wall (100, `GARDEN_ROW_Y` 24: its side ~1 cm from the wall),
   - drives **slowly along the row** (power 0.3, `GARDEN_SWEEP_POWER`) into the corner, at most 3.5 s (`GARDEN_SWEEP_S`), the front gently touching the red wall at the end,
   - waits 1 s (`PICKUP_WAIT_S`), then **backs out** the same way through (80, 30).
   Only `m0` (the front intake stage) spins; the arm stays UP.
4. **Tip check (since 2026-12-11b, the team's plan):** after the garden it drives to the **check spot** (`TIP_CHECK_X/Y/HEADING` = the near shooting spot (65, 68) / 45°, on the way to both spots), stands still, **stops the intake** (`m0` shakes the camera), waits `TIP_SETTLE_S` 0.3 s, then looks up to `TIP_LOOK_S` 1 s:
   - near cell's tag group (RED AUDIENCE / BLUE SCORING) seen in `TIP_SEEN_FRAMES` 2 pictures → **not tipped → shoots right there** (stops looking at once);
   - not seen, the camera sent ≥ `TIP_MIN_FRAMES` 5 pictures and the baseline saw the tags → **TIPPED → far spot**;
   - camera not sending pictures, or never saw the tags even at the baseline (`TIP_NEED_BASELINE`) → **CAN'T TELL** → `TIP_CANT_TELL_SHOOTS_NEAR` (true = shoot near).
   `TIP_ANY_GROUP_COUNTS` false = only the near cell's group counts (true = any tag group; risky: from the near spot the far cell C4 / a blue cell may be in view). Every result goes to the robot log (tag `MainAuto`).
5. **Second shot:** **tipped** → up along the red wall (through X 52, Y 166 cm) to the far spot (`SPOT` 1: X 65, Y 297.8, aim −45°), shoots into C4. **Not tipped** → already at the near spot, same cell.
- **Calibrate** with [[Tip Check Test]] ("Billenés kamera teszt").

## "Auto kamera nélkül"
1. First shot (same as above), 2. GARDEN pollen (same as above), 3. **PARK:** through (52, 166) up along the red wall into our **LOADING ZONE**: stops at (35, 273), facing 180°. The red loading zone is 58.4 × 28 cm on the red wall, Y ~243-302 cm; the robot is 16 cm inside it, but its side stays 12 cm from the wall.
- **Why park:** game manual 10.5.4 / Table 10-2 (TU10): a robot at least partly in its LOADING ZONE at the end of AUTO = **5 points** (again 5 at the end of the match). **SWARM RP** = 1 ranking point when the alliance's LEAVE + PARK points reach 16 (both robots together; one robot can give 3 LEAVE + 5 AUTO PARK + 5 TELEOP PARK = 13). LEAVE (3 points) = not touching the perimeter wall at the end of AUTO, that is why the park spot is off the wall.
- **No second shot:** without the camera we can't know whether the HIVE has tipped.
- **Time guard:** if the auto is still busy at 22 s (`PARK_LATEST_START_S`), it skips what is left and goes to park.

## Blue
The field is **point-symmetric** (turned 180° around its middle; game manual Figure 10-2 and the Panels field view): the blue GARDEN is in the **F6** corner along the rear wall, the blue LOADING ZONE is on the blue wall near the audience (Y ~64-122), and the blue cell that starts UP is **D4** (far). So for a blue start the whole red path is **turned 180°** (X → 365.76 − X, Y → 365.76 − Y, heading + 180, `reflectForBlue`). Until 2026-12-10h it was only mirrored left ↔ right, which sent the blue robot to the F1 corner (no pollen there) and shot into D3 (down at the start). **Since 2026-12-12d KÉK 1 = PIROS 1 turned 180° (rear wall, E6, facing the audience)**; before it was the F1 corner at the audience wall, which is not PIROS 1's blue twin (a ~2.6 m first drive, the blue auto started wrong). KÉK n now always = PIROS n turned, so from the blue drivers' wall everything looks exactly like red from the red wall.

## Ball counter (2026-12-15g, new method 2026-12-18, untested)
The same [[Intake]] ball counter as Main (`teamcode/BallCounter`, from `m0`'s current):
- At START it **assumes the 4 preloaded balls**, no measuring (they sit deep in the robot, the current can't see them).
- Every shot = **0 balls** (no measuring while feeding).
- The pickup after a shot counts from 0 (0.6 s after `m0` starts). The tip check's `m0` pause = it counts again 0.6 s after `m0` restarts.
- When ball 2 is in, `m3` pulls once (1.0, 0.3 s), then two more (2026-12-18h). Several balls at once are counted from how much the current rises (2026-12-18d). **4 balls** = `m0` stops (FULL), and the garden **pickup steps that are left are skipped** (line up, down to the wall, along the row, wait), on to "back out". `m0` stays stopped until the next shot.
- While shooting `m3` pulses (0.3 s on, 0.1 s stop) and `m1` runs steadily; else `m1` holds its place with its encoder, same as Main (2026-12-18g).
- Switch: `BALL_COUNT_ON`. Telemetry "balls" (+ "FULL at .. s: skipped .. pickup steps"); robot log tag MainAuto.

## How it works
- Same INIT as [[Main TeleOp]]: Pinpoint reset + gyro calibration (**robot still**), **LB / RB** = start position (KÉK POZ 1, KÉK POZ 2, PIROS POZ 1, PIROS POZ 2), **TRIANGLE** = recalibrate. Nothing moves during INIT. The telemetry says which version runs.
- At START: [[Shooter]] soft start + Main's speed controller, ball arm UP, intake `m0` on; with the camera version also the camera UP (tags).
- Driving: the shared `GoToPose` controller with Main's `HOME_*` gains ([[Go Home Tuner]]) on the [[Pedro Pathing]] field position. Pedro's own follower is not tuned, so it is not used.
- Shooting: the [[Intake]] stages feed at `m0` **0.7**, `m3` + `m1` **1.0** (full power since 2026-12-11 against jams; `m1` was 0.5 until 12-10h, both 0.7 until 12-11), the robot holds the spot. A shot waits at most 3 s for AT SPEED (`SHOOTER_SPEED_WAIT_S`).
- **Safety:** each drive has a time limit; **RUNAWAY** (30 cm farther from the target than it has been) or lost odometry **stops the auto** and the robot stands still. The telemetry says where and why. Push steps (the garden row) just go on when their time is up.
- The path is a list of steps in `buildPath(camera)` (drive, shoot, tip check, wait, arm, intake): easy to change.
- Main's numbers (arm, camera, intake, shooter, start positions, shooting spots) are **copied** into the file: keep them equal when Main changes.

## Telemetry
version line + "AUTO KAMERÁVAL" / "AUTO KAMERA NÉLKÜL", time, step (n / all + name), "to go" (cm / deg), "fed", shooter rpm, field position; camera version also **tip check**, **tags seen**, **camera**. Panels shows the robot and the current target.

## Not checked yet
- `SHOOTER_DIRECTION_DEG` (0 = balls leave over the front; the CAD says the shooter is at the back → 180?).
- Whether the intake reaches the balls right next to the audience wall when the robot drives along the row (`GARDEN_ROW_Y`).
- The shooting spots and start positions are first guesses (same as Main's); the park spot is from the game manual's loading zone size.

Related: [[Main TeleOp]], [[Auto Shooting]], [[AprilTag Aim]], [[Go Home Tuner]], [[Robot Test Checklist]]

## 2026-12-12
- Every loop it saves its field position for [[Main TeleOp]] (`teamcode/AutoPoseHandoff`): the teleop then continues from where the auto left the robot ("FOLYTATÁS AZ AUTÓ UTÁN" at INIT) instead of resetting to the start position.
- Shooting aim 3° more to the right: `SHOOT_AIM_TRIM_DEG` (= Main's, −3; 5° was too much) is added to every spot heading and to `TIP_CHECK_HEADING`.
- **Flower after the second shot ("Auto kamerával", 2026-12-12b):** new step `DRIVE_TO_FLOWER`: picks our alliance's flower nearest to the robot (red: A2/A3 on the red wall from the near spot, B6/C6 on the rear wall from the far spot; blue = point images), drives straight out in front of it facing the wall, stops with the arm tip `FLOWER_GAP_CM` (30) short, then arm DOWN + intake on, and holds until the auto ends. Logged (tag MainAuto). Lower `FLOWER_GAP_CM` step by step on the field; never push hard (the flower can break). Numbers: [[Tuning Constants]]. "Auto kamera nélkül" unchanged (parks).
- **Shooter encoder check fixed (2026-12-12d):** the same as [[Main TeleOp]]'s since 2026-12-11: plain power only after the speed reads < 10 % for 1 s in a row, speed control back at 30 %; each switch in the robot log (tag MainAuto) and "[encoder dropped out / came back N x]" in the telemetry. Before, ONE low reading switched the rest of the auto to plain power (short shots).
- **Flower order changed (2026-12-12c, team):** right after the second shot: **arm DOWN + intake on**, then **line up** `FLOWER_LINEUP_EXTRA_CM` (25) in front of the final point facing the flower, then **slowly in** (`FLOWER_APPROACH_POWER` 0.25) to the final point; if that takes more than 3 s it just stops there (never keeps pushing). Before, it drove straight to the final point and only then lowered the arm. `ARM_REACH_CM` 20 → 10 (the team: with `FLOWER_GAP_CM` 5 it still stopped ~10 cm too far).
- **2026-12-12d (team):** flower 10 cm deeper (`FLOWER_GAP_CM` 0 → −10: it presses against the flower at 0.25 power for `FLOWER_APPROACH_TIMEOUT_S`, wheels may slip), then **PARK**: back straight out to the line-up point (arm still DOWN, `FLOWER_BACK_OUT_POWER` 0.4), arm UP, into the loading zone (same `PARK_*` as the no-camera auto; the wall via point only when coming from below it). Time guard `PARK_LATEST_START_CAMERA_S` 25 s jumps to the back-out + park. Arm DOWN 0.14 → 0.13. If the auto still ends with the arm DOWN, [[Main TeleOp]] starts with it DOWN (`AutoPoseHandoff.saveArm`; going UP at the flower caught its top). Far spot (after the tip): own trim `SHOOT_AIM_TRIM_FAR_DEG` +1 (4° more left). KÉK 1 = PIROS 1 turned 180°.

## 2026-12-16
- **Since 2026-12-16 (new 75° shooter; was 60°; the team drew the spot): red near = (102, 74) / 58° (moved by the team in 12-16f; first the tile corner B1/C1/B2/C2 (121.9, 61) / 72°), red far = its mirror image (102, 291.8) / −58°; blue = red turned 180° (worked out in code from `RED_NEAR_*`, so red and blue can not differ). `SHOOTER_RPM` 2450 (was 2550). The −3° trim is still from the old shooter. On the way to a spot the robot goes around the HIVE legs (`teamcode/HiveRoute.java`, lane at X 72 cm); it does not know other robots.**
- **AprilTag odometry correction (2026-12-16, `teamcode/TagPositionFix.java`, ON since 2026-12-16d with the team's first calibration, not yet checked in a shot):** at the shooting spot, before feeding, the robot stands still ~0.5 s (m0 paused), reads the tags of the cell it shoots into, moves the odometry X / Y there (weight 0.7, max 30 cm, median of 6 pictures; heading always from the gyro), drives the last few cm, then feeds. Main (RT) and "Auto kamerával" (baseline look + tip check). Calibrate with DS "Kamera kalibráció" (`experimental/CameraCalibration.java`).
- **Start positions since 2026-12-16:** only POZ 1 and POZ 2, the same for both alliances, each in the middle of its tile with its back to the wall: red B1 / A4, blue E6 / F3. Blue is worked out from red (`RED_POZ1_*`, `RED_POZ2_*` in Main; the autos use Main's list). The whole field incl. the flowers is the same when turned 180° (not mirrored), so the same POZ runs the same auto on both sides. Before, KÉK 1 was the F1 corner, which had no red twin. Picture: `Vault/Robot/images/start_positions.svg` / `.png`. Rules checked in manual TU13, G304.
