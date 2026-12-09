---
tags: [code, autonomous, odometry]
updated: 2026-12-08
---
# Pedro Pathing

A library that knows **where the robot is** (localizer) and can make it **follow planned paths** (follower). Version **3.0.1** (revhub / core 3.0.1, tuning 1.0.1).

## What we use (since 2026-12-08)
- **The localizer:** Pedro's `PinpointLocalizer` reads the goBILDA Pinpoint ([[Odometry Pods]]) and gives X / Y / heading. [[Main TeleOp]] uses it through `teamcode/PedroOdometry.java`, which turns Pedro's inches into our cm.
- **All Pinpoint settings** are in `pedro/Constants.java` (`localizerConfig`: name `pinpoint`, offsets −56.95 / −80.8 mm, counts per mm, directions, `resetMode NONE` because `PinpointReset` already resets at INIT). The drive motors are in `driveConfig` (mec0-3).
- **Not yet:** the **follower** (Foresight). `Constants.create()` still returns `null` until it is tuned; using the Follower now would crash.

## Panels: the live field view on the PC
Panels (by Lazar, `com.bylazar:fullpanels:1.0.20`) is a web dashboard that runs on the robot.
1. Join the robot's Wi-Fi on the laptop.
2. Open **http://192.168.43.1:8001** in a browser.
3. On the DS choose **Main TeleOp** and press **INIT**.
4. In Panels open the **Field** tab: our robot is the blue circle, the line points to its front (intake). Red = the target (shooting spot / home). Push the robot by hand and the circle should move the same way.
- Telemetry shows in Panels too.
- If the picture looks turned compared to the real field, change `PedroOdometry.FIELD_VIEW_ROTATED_180` (only the picture changes).
- If 8001 doesn't open: the robot app may be crashing (see [[Robot Disconnects]]).

## Tuning (web page)
Pedro's tuners run from a web page, not as DS OpModes: **http://192.168.43.1:10158** (robot Wi-Fi). Registered in `pedro/Tuning.java`: **Pinpoint tuner** (checks the localizer; our REV pods count as "Custom", push distances in inches) and **Mecanum tuner**.

## Driving from the laptop
A gamepad plugged into the laptop can drive [[Main TeleOp]] through Panels (`PC_GAMEPAD`, 2026-12-08c), see [[Gamepad - Main TeleOp]]. Practice only.

## Next steps
1. Check the localizer: directions, 100 cm push, spin test ([[Pinpoint Calibration]] or the Pinpoint tuner).
2. Tune the follower, then fill in `Constants.create()`.
3. Write `@Autonomous` OpModes in `Final/` (they show in the DS's **left** dropdown).
4. Maybe merge upstream Pedro (revhub 3.0.2 / tuning 1.0.3, "fix localizer offsets") the normal way: [[Upgrade SDK and Pedro]].

Our repo is a fork of Pedro's Quickstart.
