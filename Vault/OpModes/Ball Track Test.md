---
tags: [opmode, experimental, camera, ball, untested]
file: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/experimental/BallTrackTest.java
ds-name: Labdakövetés teszt
updated: 2026-12-11
---
# Ball Track Test

DS "Labdakövetés teszt" (TeleOp list, group Test), made 2026-12-11 as an example: hold a yellow ball (pollen) up in front of the robot and move it around.
- The **robot turns on the spot** so the ball stays in the middle of the picture, left / right.
- The **camera tilts** ([[Camera Servos s2L s2R]]) so the ball stays in the middle, up / down.
- It never drives forward / back. Intake, shooter and arm do not move. Nothing moves during INIT; the camera gets its first tilt (0.15) at START.

## Controls
- **CROSS** = following ON / OFF (starts ON).
- Following OFF: **right stick** left / right = turn by hand, **DPAD UP / DOWN** = tilt ± 0.01.
- **CIRCLE** = camera back to the start tilt (`TILT_START` 0.15).

## Numbers to tune (top of the file)
- Turning: `TURN_KP` 0.0015 per pixel, `TURN_MIN_POWER` 0.08, `TURN_MAX_POWER` 0.35, `TURN_TOLERANCE_PX` 12.
- Tilting: `TILT_SPEED` 0.25 (servo position per second with the ball at the picture's edge), `TILT_MIN` 0 / `TILT_MAX` 0.40, `TILT_TOLERANCE_PX` 12.
- Turns or tilts the **wrong way** → flip `TURN_SIGN` / `TILT_SIGN` (+1 ↔ −1). Swings back and forth → lower `TURN_KP` / `TILT_SPEED`.
- Ball not found → put it in the white box in the middle of the camera stream and compare "color in box" with `BALL_*` (the YCrCb range is the old camera's, from [[Secondary TeleOp]] / [[Ball Detect TeleOp]]).

Same camera setup as [[Main TeleOp]] ([[Webcam]]: exposure + 180° picture turn). See also [[Ball Detection]].
