---
tags: [robot, hardware, config]
updated: 2026-12-18
---
# Robot Configuration

The **Driver Station (DS) config** connects a *name* (like `m0`) to a *hub port*. The code only knows the names, so if a cable moves to another port, you fix the DS config, not the code.

> [!warning] Source of truth
> The DS config itself (on the robot) is the real truth. This table is copied from what the team said on **2026-11-19**, plus the new intake stage on **2026-11-23**. Names were spelled from memory. If something doesn't move, check the DS config first.

## Control Hub

| Port | Name | Motor | What it does |
|---|---|---|---|
| motor 0 | `m1` | REV UltraPlanetary | [[Intake]], **3rd stage** (last before the shooter) |
| motor 1 | `mec1` | goBILDA Yellow Jacket | [[Drivetrain]], front-right (port 1 assumed, the team said "port 2" twice) |
| motor 2 | `m2` | REV UltraPlanetary | [[Shooter]] |
| motor 3 | `mec3` | goBILDA Yellow Jacket | [[Drivetrain]], rear-right |
| encoder 0 | (belongs to `m1`) | free | (the forward pod moved to the Pinpoint 2026-12-07) |
| servo 0 | `sR` | servo, type "Servo" (new 2026-11-27) | [[Arm Servos sL sR]], right side |
| USB 3.0 | `Webcam 1` | USB webcam | [[Webcam]] |

## Expansion Hub

| Port | Name | Motor | What it does |
|---|---|---|---|
| motor 0 | `mec0` | goBILDA Yellow Jacket | [[Drivetrain]], front-left |
| motor 1 | `m3` | REV UltraPlanetary | [[Intake]], **2nd stage** (new since 2026-11-23) |
| motor 2 | `mec2` | goBILDA Yellow Jacket | [[Drivetrain]], rear-left |
| motor 3 | `m0` | REV UltraPlanetary | [[Intake]], **1st stage** (main intake) |
| encoder 1 | (belongs to `m3`) | free | (the sideways pod moved to the Pinpoint 2026-12-07) |
| servo 0 | `sL` | servo, type "Servo" (was `s0` until 2026-11-27) | [[Arm Servos sL sR]], left side (reversed in software) |
| I2C bus 1 | `pinpoint` | goBILDA® Pinpoint Odometry Computer (new 2026-12-07) | [[Odometry Pods]]: position X / Y / heading |

## Not placed yet
| Port | Name | Device | What it does |
|---|---|---|---|
| servo ? | `s2L` | servo, type "Servo" (new 2026-12-01) | [[Camera Servos s2L s2R]], left |
| servo ? | `s2R` | servo, type "Servo" (new 2026-12-01) | [[Camera Servos s2L s2R]], right |

## I2C
- Bus 0: `imu`, type **"REV 9-Axis IMU"**. See [[IMU]].
- Expansion Hub, bus 1: `pinpoint`, type **"goBILDA® Pinpoint Odometry Computer"** (since 2026-12-07). Both [[Odometry Pods]] plug into it. If it is missing from the config, Main TeleOp still runs, but the telemetry says "odometry NOT FOUND".

## Important rules
- Until 2026-12-07 `m1` and `m3` shared their encoder ports with the odometry pods. Since then the pods plug into the Pinpoint, so those encoder ports are free again (`m3` runs on plain power; since 2026-12-18 `m1`'s own encoder is plugged in, Control Hub encoder port 0 assumed, and holds the wheel in place, see [[Intake]]).
- Don't confuse `m0…m3` (mechanisms) with `mec0…mec3` (drive wheels).
- If a name in the code is missing from the DS config, **INIT fails** with an error.
- After any rewiring, run **Motor ID Test** (see [[Small Test OpModes]]) to check which wheel is which.

Related: [[Gamepad - Main TeleOp]], [[Main TeleOp]], [[Tuning Constants]]
