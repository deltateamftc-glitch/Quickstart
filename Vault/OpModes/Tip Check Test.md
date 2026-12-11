---
tags: [opmode, experimental, camera, apriltag, untested]
file: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/experimental/TipCheckTest.java
ds-name: Billenés kamera teszt
updated: 2026-12-11
---
# Tip Check Test

DS "Billenés kamera teszt" (TeleOp list, group Test), made 2026-12-11b to calibrate the camera tip check of [[Main Auto]]. It uses the **same** camera setup ([[Webcam]], exposure, 180° picture), camera angle (`MainAuto.CAMERA_UP`), check spot (`TIP_CHECK_*`) and look timing (`TIP_SETTLE_S`, `TIP_LOOK_S`, `TIP_SEEN_FRAMES`) as the auto, so what it shows is what the auto will see.

## Controls
- **INIT:** Pinpoint reset + gyro calibration (robot still), **LB / RB** = start position (only needed for SQUARE). Nothing moves.
- **LEFT STICK** = drive (robot frame, half power), **RIGHT STICK** left / right = turn.
- **SQUARE** = drives by itself to the auto's tip check spot (any stick stops it).
- **CIRCLE** = one tip check like the auto (intake paused, 0.3 s settle, 1 s look; always the full second here). The result goes to the "result 1..6" lines and the robot log (tag `TipCheckTest`): SEEN / NOT SEEN, pictures with the near cell's tags / all pictures, how soon it was seen, every group seen, camera angle, intake / shooter on or off.
- **CROSS** = intake `m0` on / off (does its shaking hide the tags?).
- **TRIANGLE** = shooter on / off (plain power ≈ the auto's speed).
- **DPAD UP / DOWN** = camera angle ± 0.01.

## Screen
"pictures" per second, camera angle, intake / shooter, which group the auto watches, then **every tag group in the last 1 s**: % of the pictures that showed it, distance, bearing (+ = left), elevation, % of the group's tags found. Then the check results, field position (+ the check spot), camera status.

## What to write down for Claude
See [[Robot Test Checklist]] → "Tip check calibration".

Related: [[Main Auto]], [[Webcam]], [[AprilTag Aim]]
