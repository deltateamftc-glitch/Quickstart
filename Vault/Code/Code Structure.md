---
tags: [code]
updated: 2026-12-18
---
# Code Structure

All our code lives in:
`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`

```
teamcode/
├── Final/                    ← competition OpModes (no @Disabled)
│   └── MainTeleOp.java
├── experimental/             ← everything else (mostly @Disabled)
│   ├── TestTeleOp.java
│   ├── SecondaryTeleOp.java  ← full copy of Main from before 2026-12-07 (ball grab etc.)
│   ├── PinpointCalibration.java ← measures the odometry settings
│   ├── GoHomeTuner.java      ← tunes the go-home PD numbers
│   ├── BallDetectTeleOp.java
│   ├── OdometryTest.java
│   └── ... small tests
├── pedro/                    ← Pedro Pathing (installed, not set up)
├── PIDController.java        ← shared helpers
├── GoToPose.java             ← drive-to-a-spot controller (Main go home + Go Home Tuner)
├── BallCounter.java          ← counts the balls from m0's current (Main + autos)
├── WheelHold.java            ← holds the 3rd intake stage (m1) in place with its encoder (Main + autos, 2026-12-18)
├── LoopProfiler.java         ← loop map: ms per part of Main's loop, robot log tag LoopMap (2026-12-15)
├── WhiteBalanceProcessor.java
└── ColorSampler.java
```

## Rules
- **`Final/`** = what we take to a match. No `@Disabled`. The folder has a capital F because `final` is a Java keyword.
- **`experimental/`** = tests and ideas. They get `@Disabled`, except the one being tested right now.
- **New ideas go into [[Test TeleOp]] first**, never straight into [[Main TeleOp]].
- The DS **ignores folders**. Only `@Disabled` hides an OpMode. DS names must be unique.
- Shared helpers ([[PIDController]], `GoToPose`, [[WhiteBalanceProcessor]], [[ColorSampler]]) stay in the root folder. `GoToPose` is shared on purpose: Main and [[Go Home Tuner]] must drive exactly the same.
- Style: `LinearOpMode`. Every number you might want to change is a `static final` constant at the **top** of the file (see [[Tuning Constants]]).

> [!warning] Copies, not shared code
> Main, Secondary, Test, Ball Detect and the Sin/Cos drive each have their **own copy** of the drive code. A fix in one does **not** carry over to the others.

## Other files in the repo root
| File | What it is |
|---|---|
| `CLAUDE.md` | Rules and robot config that Claude Code reads automatically |
| `FEATURE_LIST.md` | One line per feature |
| `FTC_HANDOFF.md` | Full history, for Claude |
| `connect_robot.cmd` | Wi-Fi connect script ([[Deploy to the Robot]]) |
| `disconnect_robot.cmd` | Run before leaving the robot Wi-Fi ([[Deploy to the Robot]]) |
| `robot_autoconnect.cmd`, `robot_leave_wifi.cmd` | Laptop: automatic adb connect on the robot Wi-Fi, and the "Robot Wi-Fi elhagyasa" shortcut ([[Deploy to the Robot]]) |
| `robot_diag.cmd`, `robot_diag_probe.ps1` | Robot connection check when adb is "offline" ([[Deploy to the Robot]]) |
| `Vault/` | These notes ([[Use This Vault]]) |

Versions (don't change by hand): FTC SDK **12.0.0**, Pedro Pathing **3.0.1**, Android Gradle Plugin **8.13.2**, Gradle **9.1.0**. See [[Upgrade SDK and Pedro]].
