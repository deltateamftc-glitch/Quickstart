---
tags: [feature, main, shooting, odometry, apriltag]
updated: 2026-12-12
---
# Auto Shooting

In [[Main TeleOp]] since 2026-12-07j (untested on the robot). Code: `Final/MainTeleOp.java` (search "AUTOMATIC SHOOTING") and `teamcode/PedroOdometry.java` (the position, from Pedro Pathing, since 2026-12-08).

## What the driver does
1. **Before INIT:** put the robot on one of the four start positions, then press INIT. During INIT, **LB / RB** choose that position on the DS (KÉK 1, KÉK 2, PIROS 1, PIROS 2). The robot must not move until START. **In a match (since 2026-12-12):** after the auto, Main TeleOp picks "FOLYTATÁS AZ AUTÓ UTÁN" by itself (the position where the auto left the robot); do NOT move the robot and do NOT change it with LB / RB.
2. In the match, drive close to the shooting spot (the robot picks the **nearest** spot of our alliance).
3. **RIGHT TRIGGER** = everything else happens by itself (see below). **LEFT TRIGGER** = cancel at any time. The sticks do nothing while it runs.
4. After 2 s of feeding (5 s until 2026-12-11) it goes back to pickup by itself. Collect balls, RT again.

## What the robot does (steps, `ShotState`)
```mermaid
flowchart LR
  IDLE -->|RT| DRIVING
  DRIVING -->|30 cm farther than closest: RUNAWAY STOP| IDLE
  DRIVING -->|at the spot, still| SPINUP
  SPINUP -->|AT SPEED or 1 s| FEEDING
  FEEDING -->|pushed > 5 cm / 3 deg| RECOVERING
  RECOVERING -->|back at the spot| FEEDING
  FEEDING -->|2 s fed| IDLE
```
- **DRIVING:** the go-home controller ([[Go Home Tuner]], `HOME_*` gains) drives to the spot and turns to the shooting angle, field coordinates. Arrived = 2 cm / 1.5° and still. Gives up after 5 s.
- **SPINUP:** checks the shooter's AT SPEED (max 1 s). The shooter spins the whole match, so this only waits right after START (soft start) or right after the previous shot.
- **RUNAWAY STOP (since 2026-12-08):** while DRIVING or RECOVERING it remembers the closest it got to the spot; 30 cm (`RUNAWAY_CM`) farther than that = stop + long buzz. That only happens when the odometry disagrees with how the robot really moves (a pod direction or the heading reversed). Before this, the robot shot way off and drove on forever.
- (The AprilTag position fix during a shot was removed on 2026-12-08: nothing changes the position while the robot stands at the spot.)
- **FEEDING:** m0 + m3 + m1 at the shooting powers ([[Intake]]), the controller keeps holding the spot. Only feeding time counts toward the 2 s. The shooter is aggressive only in this step (and DPAD UP), calm HOLD otherwise (2026-12-11).
- **RECOVERING:** pushed away: m3 + m1 stop at once (no new ball leaves), it drives back, then feeds the rest. Gives up after 4 s.

## Field coordinates (ours)
Seen from the audience, like the tile letters in the game manual: (0, 0) = corner of tile **A1** (bottom left, red garden), **X → column F**, **Y → row 6**, heading 0 = facing the blue wall, + = counterclockwise. 1 tile = 60.96 cm, field = 365.76 cm. Red = columns A–C, drivers at the **left** wall; blue = D–F, drivers at the **right** wall (manual TU12, 9.5 / G304).

## Start positions (`START_*`)
![[start_positions.svg]]
(Picture: `Vault/Robot/images/start_positions.svg`, drawn from the code on 2026-12-08; redraw it when `START_*` or `SPOT_*` change.)

| Name on the DS | Tile | X, Y (cm) | Facing |
|---|---|---|---|
| KÉK 1: hátsó fal, E6 (= PIROS 1 turned 180°, since 2026-12-12d; was the F1 corner) | E6 | 274.4, 342.9 | −90° (toward the audience) |
| KÉK 2: kék oldalfal, F3 | F3 | 342.9, 152.4 | 180° (toward the field center) |
| PIROS 1: közönség felőli fal, B1 | B1 | 91.4, 22.9 | 90° |
| PIROS 2: piros oldalfal, A4 | A4 | 22.9, 213.4 | 0° |

Note: the power ramp (`PowerRamp`, +0.1 per loop) was removed on 2026-12-08 (driving felt laggy); only the shooter has a soft start.

Rules (G304): own side, touching the wall, not in the LOADING ZONE (red A5 / blue F2), not touching a FLOWER (walls at A2/A3, B6/C6, D1/E1, F4/F5 seams), fully still after INIT. The numbers assume an 18 in robot pushed against the wall: **measure our real center-to-wall distance and correct them.**

## Shooting spots (`SPOT_*`), first guesses
From the team's drawing (2026-12-07: red shoots from the A/B-1/2 tile corner diagonally into the cell at C3). The HIVE tips, so each alliance has one spot per cell: red C3 (audience) from (65, 68) at 45°, red C4 (far) from (65, 297.8) at −45°, blue D3 from (300.8, 68) at 135°, blue D4 from (300.8, 297.8) at −135°. History: (65, 68) / 45° from the 2026-12-07 drawing → (57, 81) / 38° on 2026-12-10 (hit the middle of the cell) → (37, 60) / 34° on 2026-12-11 (30 cm back, aimed at the right side) → on 2026-12-11 the team compared them on the robot and chose the **first one, (65, 68) / 45°**, again. `SHOOTER_DIRECTION_DEG` = which side the balls leave (0 = front / intake side, 180 = back): **check it**. **Aim trim (2026-12-12):** every spot heading gets `SHOOT_AIM_TRIM_DEG` (−3 = 3° more to the RIGHT, team; 5° was tried and was too much), in Main and both autos.

## Mixing odometry and camera (FieldLocalizer) — NOT USED since 2026-12-08
Removed from Main until the odometry alone is proven right (team decision 2026-12-08). The code (`teamcode/FieldLocalizer.java`) is kept for later; this is how it worked:
- **When:** a fix read during a shot is only saved; it is applied when the next RT / SQUARE starts (`saveCameraFix` / `applySavedFix`).
- Odometry: precise and fast, but wheels can slip (bumps, the robot lifts) → it gets **less sure with every cm driven** (`ODO_VARIANCE_PER_CM`).
- Camera fix: absolute, but noisy; **less sure far away (∝ distance²) and with fewer tags seen** (`VISION_SIGMA_CM_AT_1M`, min 2 of 4 tags).
- Mix: camera weight = odometry uncertainty / (odometry + camera uncertainty), a one-step Kalman filter. Fresh odometry → the camera changes little; long bumpy match → the camera mostly replaces it. A fix > 40 cm off is thrown away.
- **Only the position.** The heading always comes from the Pinpoint's gyro (it drifts ~0.1° a match).
- The correction is kept in code; the Pinpoint itself is never reset during the match.

## Calibration (two rounds, on the real field)
1. **Camera:** measure `CAMERA_PITCH_UP_DEG` (how far the camera looks up from level at `CAMERA_UP`), `CAMERA_FORWARD_CM` / `CAMERA_LEFT_CM` (lens from the turning center), `CAMERA_YAW_DEG` (0 = looks forward).
2. **Start positions:** measure the robot's center-to-wall distance, correct `START_X/Y_CM`.
3. **Shooting spots:** INIT at a start position, drive by hand to the best spot for each cell, read "field pos (Pedro)" X / Y / heading (or look at the Panels field view) → `SPOT_X/Y_CM`, `SPOT_AIM_DEG` (+ `SHOOTER_DIRECTION_DEG`).
4. **Tag field positions:** only needed when the camera position fix comes back (removed 2026-12-08).
5. Tune the drive ([[Go Home Tuner]]): it drives with the `HOME_*` gains.

Related: [[Odometry Pods]] · [[AprilTag Aim]] · [[Shooter]] · [[Tuning Constants]] · [[Gamepad - Main TeleOp]]
