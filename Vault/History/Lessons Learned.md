---
tags: [history, lessons]
updated: 2026-12-07
---
# Lessons Learned

Things we tried that **didn't work**. Don't repeat them.

## Android Studio / build
- **There's no "FtcRobotController" run configuration this season.** It's a library now. The right one is **TeamCode**. (A grey Run button just meant Gradle sync was still running.)
- **Don't accept the AGP Upgrade Assistant** or other automatic version bumps. Stay on Pedro's versions ([[Upgrade SDK and Pedro]]).
- **Folders don't hide OpModes** on the DS. Only `@Disabled` does.
- **A package can't be called `final`** (Java keyword), so it's `Final`.

## Driving
- **Reversing the right-side motors** (the usual advice) was wrong for our robot: the **left** side is reversed ([[Drivetrain]]).
- **Forward/back on the right stick** was reverted: it's `-left_stick_y`.
- **Auto-turn v1 stopped as soon as it was within 2°** and momentum carried it ~7° past. Fix: also wait until it's turning slower than 10 °/s. ([[Point Turning]] does the same.)

## Sensors
- **IMU acceleration can't give position**: the error grows too fast. Use [[Odometry Pods]].
- **The SDK's IMU classes have no acceleration methods**: we read the chip's registers directly.
- **Odometry read 0 (11-18)**: a loose encoder cable. The "raw counts of every port" telemetry found it. Keep it in [[Odometry Test]].
- **Odometry still didn't move (11-19)**: the code used old motor names after the ports changed. Now it reads by **hub + port**, not by name.
- **The Pinpoint kept an old position between OpModes (12-07):** the robot drove off "like crazy" at the start of a new OpMode. The Pinpoint stays powered and keeps its position, and the SDK's Pinpoint driver throws away any reading that jumps more than 5 m (or ~20 turns) from the last one, keeping the OLD number, so a reset to 0 could be ignored. Fix: `PinpointReset` switches that check off while resetting and waits until it really reads 0 ([[Odometry Pods]]).

## Camera
- **320×240 in the default YUY2 format crashes at INIT.** Use **MJPEG** ([[Webcam]]).
- **The SDK's `ColorRange.YELLOW` matched the gray floor** and missed our lime ball. We use our own YCrCb range ([[Ball Detection]]).
- **Full-strength white balance turned the yellow room blue** and no balls were found. Main uses a gentle version ([[WhiteBalanceProcessor]]).
- **With YELLOW, HOME drove straight forward**: a big false blob went straight to PUSH. Fixed with a max blob size, a 0.2 s lock check and groups ([[Ball Grab]]).
- **Push of 1 s drove ~40 cm too far**, now 0.45 s.
- **A purple sofa** fooled FOLLOW/HIT, so those are green-only in [[Ball Detect TeleOp]].

## Workflow
- **Testing in Main by mistake (11-11)**: the intake experiments ended up in the match OpMode. Now new ideas go in [[Test TeleOp]] first.
- **Docs drifted from the code** a few times (wrong rpm, wrong ports). Re-read the code and the DS config when in doubt.

## Camera (2026-12-10)
- **"Restart Robot" is not a power cycle.** The Control Hub's USB 3.0 port can lock up when the camera stops; only the main switch (off 10 s, on) fixes it. See [[Webcam]].
- **Never put the webcam in USB 2.0**: it shares an internal hub with the Wi-Fi chip, the Wi-Fi freezes.
- **Don't fix the camera picture with hand-set numbers** (exposure, kelvin): they only work in one room. Our own auto exposure / white balance (`CameraAutoExposure`) measures every picture instead.
