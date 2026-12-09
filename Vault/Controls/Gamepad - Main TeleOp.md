---
tags: [controls, main]
updated: 2026-12-08
---
# Gamepad - Main TeleOp

PlayStation-style controller, **gamepad1** only. This is the match OpMode, [[Main TeleOp]].

## During INIT
| Button | What it does |
|---|---|
| **LB / RB** | Choose the start position (KÉK 1, KÉK 2, PIROS 1, PIROS 2), see [[Auto Shooting]]. Put the robot there **before** INIT. Nothing moves. |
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
| **OPTIONS** (hold) | Heading reset: current direction = new "forward" | Point the robot away from you first. Only changes the driving's "forward"; the field position is not touched |
| **TRIANGLE** | Switch right stick NORMAL ↔ POINT | Short buzz = POINT, long buzz = NORMAL |
| **CROSS ✕** | Ball arm UP ↔ DOWN ([[Arm Servos sL sR]]) | UP at START. Since 2026-12-07j the arm no longer starts the intake (it spins all the time anyway, `ARM_DOWN_RUNS_INTAKE` false) |
| **CIRCLE ○** | Camera DOWN ↔ UP (`CAMERA_UP` 0.30) ([[Camera Servos s2L s2R]]) | **UP at START** since 2026-12-07j (AprilTags) |
| **HOME (PS)**, camera DOWN | Nothing (the [[Ball Grab]] moved to [[Secondary TeleOp]] on 2026-12-07) | |
| **HOME (PS)**, camera UP | [[AprilTag Aim]] on / off: turns to face the tags, never drives to them | Left stick still drives; right stick or CIRCLE stops it. Ignored during auto shooting |
| **DPAD DOWN** | Pickup off / on: [[Intake]] stage 1 only (`m0`) | **On from START** since 2026-12-07j. Does nothing while shooting |
| **DPAD UP** | Shoot right here: all 3 intake stages feed the [[Shooter]] for 5 s, then back to pickup | No driving (backup if the odometry is broken). DPAD UP again or LT = stop early |
| *(nothing)* | [[Shooter]] spins at 2550 rpm (`SHOOTER_RPM`) from START | Automatic |
| **SQUARE** | **Temporary:** drive back to the start position by [[Odometry Pods\|odometry]] | SQUARE again or a stick stops it. Buzz: long = odometry not ready, short = arrived. Tune it with [[Go Home Tuner]]. Ignored during auto shooting |

## Free buttons
DPAD LEFT, DPAD RIGHT, touchpad, SHARE. (The bumpers' old rpm adjustment `RPM_ADJUST` is commented out; the bumpers are now the speed modes.)

## Telemetry (DS screen)
**loop** speed, **shooter** rpm / target / AT SPEED, **auto shoot** (step, spot, cm / deg off, seconds fed), **speed** mode, **AprilTag aim** + one line per tag group in view (camera UP: distance / bearing / tag yaw, see [[AprilTag Aim]]), **start** position, **field pos (Pedro)** (field X / Y / heading, since 2026-12-08), **pods since reset** (each pod in cm + counts), **gyro calibration** (OK, or "the robot MOVED": press TRIANGLE during INIT with the robot still), **go home** state. During INIT: the start position choice and the odometry. All other lines are commented out (`TELEMETRY_OFF` in the code).

Other OpModes: [[Gamepad - Other OpModes]]
