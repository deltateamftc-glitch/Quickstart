---
tags: [controls, main]
updated: 2026-12-18
---
# Gamepad - Main TeleOp

PlayStation-style controller, **gamepad1** only. This is the match OpMode, [[Main TeleOp]].

## During INIT
| Button | What it does |
|---|---|
| **LB / RB** | Choose the start position (KÉK POZ 1, KÉK POZ 2, PIROS POZ 1, PIROS POZ 2), see [[Auto Shooting]]. Put the robot there **before** INIT. Nothing moves. |
| **TRIANGLE** | Recalibrate the odometry gyro (since 2026-12-08). Use it when "gyro calibration" says the robot MOVED. **Keep the robot still** for half a second. |

## Laptop gamepad (practice, since 2026-12-08)
With `PC_GAMEPAD` = true (in `Final/MainTeleOp.java`), a gamepad plugged into the laptop works exactly like this one, through Panels:
1. Laptop on the robot's Wi-Fi, plug the gamepad into the laptop.
2. Open **http://192.168.43.1:8001** in Edge or Chrome and keep that tab IN FRONT (a hidden tab doesn't read the gamepad, the robot then stops).
3. Press any button on the laptop gamepad once (browsers only see a gamepad after a press). If Panels has a Gamepad panel, it shows the presses.
4. INIT / START on the Driver Station as usual. Both gamepads work; buzzes only on the DS gamepad. DS STOP still stops everything.
- If the tab closes or the Wi-Fi drops, the laptop gamepad counts as released within 60 ms.
- **Before a competition: `PC_GAMEPAD` = false** (match driving must come from the Driver Station).

## After START
| Button | What it does | Notes |
|---|---|---|
| **Left stick** | Drive / strafe | Always "away from the driver" = forward ([[Field-Centric Drive]]). Since 2026-12-07j "away from the driver" comes from the alliance of the chosen start position (red: toward column F, blue: toward column A) |
| **Right stick** | NORMAL: left/right = turn. POINT: robot faces where the stick points | [[Point Turning]] |
| **RIGHT BUMPER** | SPEED 2: the sticks give up to full power | Short buzz. The match starts in SPEED 2 |
| **LEFT BUMPER** | Precise: the sticks give at most half power (0 .. 0.5) | Long buzz |
| **RIGHT TRIGGER** | **Automatic shooting**: drive to the nearest shooting spot, turn, feed 5 s, back to pickup. Stops by itself ("RUNAWAY STOP", long buzz) if it drives 30 cm AWAY from the spot (since 2026-12-08) | [[Auto Shooting]]. Sticks do nothing while it runs. Pushed away = pauses, drives back, finishes |
| **LEFT TRIGGER** | Cancel the shooting (automatic or DPAD UP) | Any time |
| **OPTIONS** | Heading reset: point the robot straight **away from you** (the way you look onto the field), press OPTIONS: that is the new "forward" for the left stick and POINT turning | Short buzz. You don't need to know how the robot started. Only the driving's "forward" changes; the field position / automatic shooting are not touched. **Fixed 2026-12-11**: it did nothing since 12-08 while `PC_GAMEPAD` was on (Panels dropped the button) |
| **TRIANGLE** | Switch right stick NORMAL ↔ POINT | Short buzz = POINT, long buzz = NORMAL |
| **CROSS ✕** | Ball arm UP ↔ DOWN ([[Arm Servos sL sR]]) | UP at START. Since 2026-12-07j the arm no longer starts the intake (it spins all the time anyway, `ARM_DOWN_RUNS_INTAKE` false) |
| **CIRCLE ○** | Camera DOWN ↔ UP (`CAMERA_UP` 0.38 since 2026-12-16, new mount) ([[Camera Servos s2L s2R]]) | **UP at START** since 2026-12-07j (AprilTags) |
| **HOME (PS)**, camera DOWN | Nothing (the [[Ball Grab]] moved to [[Secondary TeleOp]] on 2026-12-07) | |
| **HOME (PS)**, camera UP | [[AprilTag Aim]] on / off: turns to face the tags, never drives to them | Left stick still drives; right stick or CIRCLE stops it. Ignored during auto shooting |
| **DPAD DOWN** (hold) | **FLUSH**: all 3 [[Intake]] stages spin **backwards at full power** (unjam). Let go = back to normal | Since 2026-12-11. The [[Shooter]] is not touched. Wins over shooting while held. (The pickup can no longer be switched off: stage 1 `m0` spins from START all match) |
| **DPAD UP** | Shoot right here: all 3 intake stages feed the [[Shooter]], **ON until DPAD UP is pressed again** (or LT), then back to pickup | Since 2026-12-11 (was: stopped by itself after 5 s). No driving (backup if the odometry is broken) |
| **DPAD RIGHT** | **Ball counter** on / off (see [[Intake]]). Off = `m0` always picks up, like before | Since 2026-12-15. Short buzz = on, long = off. Use it if the count is wrong in a match. On = it counts from 0, so only with an empty robot. The counter itself buzzes short at 4 balls (intake stopped) |
| *(nothing)* | [[Shooter]] spins at 2450 rpm (`SHOOTER_RPM`) from START | Automatic |
| **SQUARE** | **Temporary:** drive back to the start position by [[Odometry Pods\|odometry]] | SQUARE again or a stick stops it. Buzz: long = odometry not ready, short = arrived. Tune it with [[Go Home Tuner]]. Ignored during auto shooting |

## Free buttons
DPAD LEFT, touchpad, SHARE. (The bumpers' old rpm adjustment `RPM_ADJUST` is commented out; the bumpers are now the speed modes.)

## Telemetry (DS screen)
**loop** speed, **shooter** rpm / target / AT SPEED, **auto shoot** (step, spot, cm / deg off, seconds fed), **speed** mode, **intake** (only while flushing), **AprilTag aim** + one line per tag group in view (camera UP: distance / bearing / tag yaw, see [[AprilTag Aim]]), **start** position, **field pos (Pedro)** (field X / Y / heading, since 2026-12-08), **pods since reset** (each pod in cm + counts), **gyro calibration** (OK, or "the robot MOVED": press TRIANGLE during INIT with the robot still), **go home** state. During INIT: the start position choice and the odometry. All other lines are commented out (`TELEMETRY_OFF` in the code).

Other OpModes: [[Gamepad - Other OpModes]]
