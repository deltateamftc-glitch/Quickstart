---
tags: [robot, hardware, servo, camera, untested]
updated: 2026-12-16
---
# Camera Servos s2L s2R

Two servos that **pitch the [[Webcam]] up and down** (new on 2026-12-01). The camera searches for balls ([[Ball Detection]]), and later we want it for **AprilTags** too, so it must be able to look at different heights.

| Name | Port | Side |
|---|---|---|
| `s2L` | _not written down yet_ | left |
| `s2R` | _not written down yet_ | right |

DS config type: **"Servo"**. Names start with a **small s**.

## Same situation as the ball arm
Like the [[Arm Servos sL sR]], the two servos hold the **same** camera mount and **face each other**, so one of them must be reversed in software. They may also be a little out of phase (an offset between them). Don't leave them fighting (buzzing, getting hot).

## How we find the numbers: Camera Servo Test
`experimental/CameraServoTest.java`, DS name **Camera Servo Test**. Controls: [[Gamepad - Other OpModes]].
1. At START both go to the in-sync **0** (s2R 0.00, s2L 0.03).
2. Press **LB** a few times (s2L), then **RB** a few times (s2R). Do they turn the camera the same way?
   If not, swap `S2L_REVERSED` / `S2R_REVERSED` (first guess: s2L reversed).
3. With the bumpers / triggers, line them up so the mount sits straight with no buzzing. Write down both numbers.
4. With the **DPAD** move both together to the camera angles we want (e.g. "balls" and "AprilTags"), fixing the sync with the bumpers if needed.

## Results
- Direction (2026-12-01): **`s2L` reversed**, `s2R` normal (checked on the robot).
- Positions in sync (2026-12-01): **s2R 0.10 = s2L 0.13**, so s2L always gets s2R + 0.03 (`CAMERA_S2L_OFFSET`).

## In Main TeleOp (since 2026-12-01, untested)
- **CIRCLE** switches the camera: **DOWN** = `CAMERA_DOWN` 0 (rest position, at START) ↔ **UP** = `CAMERA_UP` **0.27** (since 2026-12-11 with the BRIO camera, 0.30 looked too far up; history: 0.4 tilted too far up, then 0.24 not far enough, 0.30 is in between, a bit closer to 0.24).
- Both servos always move together (s2R = the number, s2L = the number + 0.03).
- Nothing moves it during INIT (the startup check that tilted it a little was removed on 2026-12-07). It goes DOWN at START.
- With the camera UP, HOME = [[AprilTag Aim]] (with it DOWN, HOME = [[Ball Grab]]). Moving the camera stops either one.
- The [[Ball Grab]] was tuned with the camera at its old fixed angle. If the grab misses balls with the camera DOWN, the angle may differ: check it.

Related: [[Robot Configuration]], [[Webcam]], [[Robot Test Checklist]]

## New mount (2026-12-16)
**New camera mount since 2026-12-16** (looks lower, camera the other way up): `CAMERA_DOWN` 0.06 (first guess, was 0), `CAMERA_UP` 0.41 (set at the shooting spot 2026-12-16, about 58.5° up; was 0.27), `PICTURE_ROTATE_180` false (was true). Find the right UP angle with [[Camera Calibration]] (DPAD).
