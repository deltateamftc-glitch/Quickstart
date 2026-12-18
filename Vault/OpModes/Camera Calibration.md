---
tags: [opmode, experimental, camera, apriltag, untested]
file: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/experimental/CameraCalibration.java
ds-name: Kamera kalibráció
updated: 2026-12-16
---
# Camera Calibration

DS "Kamera kalibráció" (TeleOp list, group Test), made 2026-12-16 for the new camera mount. Measures the numbers `teamcode/TagPositionFix.java` needs to correct the odometry's drift from the AprilTags ([[Auto Shooting]]). **Filled in on 2026-12-16, the correction is ON** (`RED_NEAR_TAG_X_CM = Double.NaN` switches it off). Repeat it whenever the camera, its mount or `CAMERA_UP` changes.

## Before
- Nothing to measure with a ruler any more. **Lens position (team's CAD, mount v21 = v22, 2026-12-16):** level, 23.37 cm in front of the turning center, 0.86 cm to the RIGHT, 30.9 cm above the floor; tilt axis 3.0 cm behind the lens, so `TagPositionFix` works out forward = 20.37 + 3.0 × cos(tilt) (`CAMERA_AXIS_FORWARD_CM`, `LENS_FROM_AXIS_CM`, `CAMERA_LEFT_CM` −0.86). If the camera ever sits upside down again (`PICTURE_ROTATE_180` true), the lens is ~1.2 cm to the LEFT instead.
- The near cell (red C3 / blue D4) is tipped **UP**.

## Steps
1. Robot exactly on **PIROS POZ 1**, pushed to the wall. INIT, don't touch it. DS **⋮ → Camera Stream**: the picture must not be upside down (if it is: `CameraAutoExposure.PICTURE_ROTATE_180` the other way round). START.
2. **SQUARE**: it drives to the shooting spot. **"ellenőrzés"** now checks the numbers in the code: under 3 cm = fine, nothing more to do. Only if it is worse, or the camera / mount / `CAMERA_UP` changed, go on:
3. **DPAD UP / DOWN**: until the tags are about in the middle of the picture ("a tagek 0 fokkal"). If DPAD UP tilts the camera DOWN, stop and tell Claude.
4. **CROSS**: measurement 1 (2-3 s). Refused if the robot is not at the shooting spot (10 cm, 8°).
5. Left stick (or push by hand): 20-25 cm **straight forward**, a turn of 1-2° does no harm. **Do not touch the camera angle**; the tags move up in the picture and only 50-75 % of them may be seen, that is fine. **CIRCLE**: measurement 2.
6. The "EREDMÉNY" lines go into the code: three numbers into `TagPositionFix.java`, `CAMERA_UP` into `MainTeleOp.java`. Also in the robot log (tag `CameraCalibration`).
7. Drive around a little and stop: "ellenőrzés" should stay under 3 cm.

## How it works, and the first result
- The camera's tilt comes from measurement 1 and the known height of the tags (`TAG_HEIGHT_CM` 134.6). Measurement 2 is only the check.
- The first version worked the tilt out from the difference of the two measurements. With the camera this steep, 1 cm of error made 10° of error: the team's measurement (16:52, `CAMERA_UP` 0.41) gave tag 139.6 / 110.9, 67.8°, FX 283, but there is no cell there. Worked out again with the HIVE's size: **tag 149.4 / 136.4, tilt 58.5°, FX 380**, which explains both pictures within 1 cm. In a simulation the correction stays within 2 cm even if these are a bit off.
- The 16:47 measurement was started away from POZ 1 (restarted OpMode), its tag place is worthless.

Related: [[Auto Shooting]], [[Webcam]], [[Camera Servos s2L s2R]], [[Tip Check Test]]
