---
tags: [opmode, main, competition]
file: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Final/MainTeleOp.java
ds-name: Main TeleOp
updated: 2026-12-18
---
# Main TeleOp

**The competition OpMode.** File: `Final/MainTeleOp.java`. On the DS: **"Main TeleOp"**, group "Final".

> [!important] Rule
> Main only gets what the robot needs in a match. **New ideas are tried in [[Test TeleOp]] first.** (Exception: changes the team asks for directly in Main, like a hardware change.)

> [!note] Slimmed down on 2026-12-07
> Main now only has driving, shooting, picking up balls, the arm (balls + pollen from the flower), odometry and AprilTags. The ball grab (made for auto, not tested there yet), ball color tools and the startup check were taken out. They are all still in [[Secondary TeleOp]], the full copy from before.

## What's in it
1. **Driving:** [[Field-Centric Drive]] (always on) + [[Heading Hold]] (always on) + [[Point Turning]] (TRIANGLE). The heading comes from the **Pinpoint's gyro** since 2026-12-07 (`HEADING_FROM_PINPOINT`; the REV [[IMU]] only if the Pinpoint is missing). Since 2026-12-07j: "away from the driver" from the chosen start position's alliance, and **speed modes** (RB = SPEED 2 full power, LB = precise, half).
2. **[[Intake]]:** stage 1 (`m0`) spins all the time from START. **Ball counter** (new method 2026-12-18): when ball 2 is in, `m3` pulls once (1.0, 0.3 s); a DPAD DOWN flush under 1 s keeps the count, several balls at once are counted too, at 4 balls `m0` stops; while shooting `m3` pulses (0.3 s on, 0.1 s stop); when not shooting `m1` holds its place with its encoder (DPAD RIGHT = counter on / off). Since 2026-12-15g it starts counting only after the first shot or DPAD DOWN flush (balls left from before can't be counted right). DPAD UP = shoot right here (all 3 stages) until DPAD UP again (since 2026-12-11; was 5 s). **DPAD DOWN held = flush** (all 3 stages backwards, since 2026-12-11). ([[Position Hold]] was tried on 2026-12-11 and removed.)
3. **[[Auto Shooting]] (2026-12-07j):** RIGHT TRIGGER = drive to the nearest shooting spot, turn, feed 5 s, back to pickup; pushed away = pause, drive back, finish; LEFT TRIGGER = cancel. Since 2026-12-08 it stops by itself ("RUNAWAY STOP") if it drives AWAY from the spot, and no camera fix changes the position.
4. **[[Shooter]]:** holds 2450 rpm the whole match from START (the bumper adjustment is commented out). Since 2026-12-07k with Main's own controller: soft start 3.5 s, then calm HOLD between shots and aggressive only while feeding (2026-12-11). (The +0.1-per-loop power ramp for the other motors was removed on 2026-12-08: driving felt laggy.)
5. **Ball arm ([[Arm Servos sL sR]]):** CROSS switches the arm UP ↔ DOWN, both servos together. (Arm DOWN no longer starts the intake since 2026-12-07j, it spins anyway.)
6. **Camera pitch ([[Camera Servos s2L s2R]]):** CIRCLE tilts the webcam DOWN ↔ UP (0.30), both servos together. **UP at START** since 2026-12-07j.
7. **[[AprilTag Aim]]:** with the camera UP, the telemetry shows each tag group's distance / bearing / tag yaw, and HOME turns the robot to face the tags (only turns, never drives to them). With the camera DOWN, HOME does nothing.
8. **[[Odometry Pods|Odometry]] (goBILDA Pinpoint) + start position:** LB / RB choose the start position during INIT; since 2026-12-08 the position comes from **[[Pedro Pathing]]**'s Pinpoint localizer (`teamcode/PedroOdometry.java`), told the start position at INIT; no AprilTag position fix any more. Live picture from above: **Panels**, http://192.168.43.1:8001 (see [[Pedro Pathing]]). **SQUARE** (temporary) = drive back to the start position, with a PD controller tuned in [[Go Home Tuner]]. **Since 2026-12-12: right after an auto** (both autos switch the DS to Main TeleOp; ended < 5 min before INIT) the start choice "FOLYTATÁS AZ AUTÓ UTÁN" is picked by itself and the Pinpoint is NOT reset: position + heading go on exactly where the auto left them (reset to the auto's last pose only if 30 cm / 20° off) (`teamcode/AutoPoseHandoff`).

Controls: [[Gamepad - Main TeleOp]]. All numbers: [[Tuning Constants]].

## Telemetry (since 2026-12-07: only what we need)
Since 2026-12-15f it is built and sent only **10x a second** (`TELEMETRY_PERIOD_S`), to keep the loop fast; the robot logic still runs every loop.
- **loop**: loops per second and the slowest loop in the last second (back since 2026-12-07)
- **loop map** (2026-12-15d): the 4 biggest parts of the loop in ms (full list every 2 s in the robot log, tag `LoopMap`, see [[Loop Map]])
- **shooter**: real rpm, target, AT SPEED
- **intake m0 current** (2026-12-15): the 1st intake wheel's current in amps, the peak since START, the battery volts and how long the read took (read 10x a second, `INTAKE_CURRENT_READ_S` 0.1 since 2026-12-18)
- **balls** (2026-12-15): the ball counter (see [[Intake]]): count + baseline + amps of the next ball, "ball or spike?", "m3 pulls it in", "FULL, intake stopped", or "counter OFF", or "not counting until the first shot"
- **AprilTag aim** + one line per tag group in view (camera UP): distance / bearing / tag yaw
- **start**: the chosen start position
- **stick forward** (2026-12-12): which way the left stick drives: away from the RED / BLUE wall (from the alliance), or "set by OPTIONS"
- **field pos (Pedro)**: field X / Y (cm), heading, status, firmware
- **pods since reset**: how far each pod wheel rolled (cm + counts), for the 100 cm push test
- **gyro calibration**: OK, or "the robot MOVED while the gyro calibrated" (then press TRIANGLE during INIT with the robot still)
- a **drift** warning if the heading creeps while standing still, **odometry bad reads** (only if there were any), **go home** state
- (since 2026-12-08 all of this also shows on Panels in the browser)

Everything else (version line, intake, heading, turning mode, ball arm, camera, help text) is **commented out**, marked `TELEMETRY_OFF`. To show a line again, find it with Ctrl+Shift+F `TELEMETRY_OFF` and remove the `//`.

## INIT
- **At INIT the odometry is fully reset** (since 2026-12-07, `PinpointReset`): settings written again, X / Y / heading to 0, gyro recalibrated, and it waits (about half a second, up to 3 s) until the Pinpoint really reads 0. **Since 2026-12-08 it only accepts a calibration during which the pods did not move** (a push while the gyro calibrates made the heading creep, and the robot then turned slowly by itself). **TRIANGLE during INIT = recalibrate.** **Keep the robot still while pressing INIT.** If it fails, the telemetry says "ODOMETRY RESET FAILED" and go home is blocked: STOP and INIT again.
- INIT is a live loop: the odometry updates while you wait, so you can push the robot by hand to check X / Y.
- Go home safety stops: it gives up after 8 s (`HOME_TIMEOUT_S`) and stops if the odometry gets 5 garbled reads in a row ("ODOMETRY STUCK").
- No startup check any more (removed completely on 2026-12-07, also from [[Secondary TeleOp]]). Nothing moves during INIT, so the Pinpoint gyro calibrates on a still robot.
- The shooter starts at START. The ball arm goes UP and the camera DOWN at START.

## Version line
`CODE_VERSION` in the code: **change it whenever you change the file** (date + a few words). It is not shown on the DS right now (`TELEMETRY_OFF`); remove the `//` in front of `telemetry.addLine(CODE_VERSION)` to see it again.

Current: `UPDATED VERSION 2026-12-18h: ball counter: m3 pulls once, when ball 2 is in; a short DPAD DOWN flush keeps the count`

## DS config needs
`mec0-3`, `m0`, `m1`, `m2`, `m3`, `sL`, `sR`, `s2L`, `s2R`, `imu`, `Webcam 1`. Missing any → INIT fails. `pinpoint` (goBILDA Pinpoint) is optional: without it the telemetry says "odometry NOT FOUND". See [[Robot Configuration]].

## 2026-12-16
- **AprilTag odometry correction (2026-12-16, `teamcode/TagPositionFix.java`, ON since 2026-12-16d with the team's first calibration, not yet checked in a shot):** at the shooting spot, before feeding, the robot stands still ~0.5 s (m0 paused), reads the tags of the cell it shoots into, moves the odometry X / Y there (weight 0.7, max 30 cm, median of 6 pictures; heading always from the gyro), drives the last few cm, then feeds. Main (RT) and "Auto kamerával" (baseline look + tip check). Calibrate with DS "Kamera kalibráció" (`experimental/CameraCalibration.java`).
- **New camera mount since 2026-12-16** (looks lower, camera the other way up): `CAMERA_DOWN` 0.06 (first guess, was 0), `CAMERA_UP` 0.41 (set at the shooting spot 2026-12-16, about 58.5° up; was 0.27), `PICTURE_ROTATE_180` false (was true).
- New shooting spots: [[Auto Shooting]].
