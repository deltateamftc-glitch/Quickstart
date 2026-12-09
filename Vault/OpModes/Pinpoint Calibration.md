---
tags: [opmode, experimental, odometry, untested]
file: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/experimental/PinpointCalibration.java
ds-name: Pinpoint Calibration
updated: 2026-12-08
---
# Pinpoint Calibration

File: `experimental/PinpointCalibration.java`. On the DS: **"Pinpoint Calibration"**, group "Test". Not `@Disabled` (being tested).

Checks and measures the goBILDA Pinpoint settings that [[Main TeleOp]] uses ([[Odometry Pods]]). It reads Main's own numbers (`MainTeleOp.PINPOINT_*`), so it tests exactly what Main runs. It **only shows** the numbers to type into Main; it changes nothing in Main by itself. After changing a number in Main, deploy again and re-check.

> [!important] Do the steps in order
> Each step needs the one before it to be right.

| Step | What you do | What it should show / what to change |
|---|---|---|
| 1. Directions | Push the robot forward (intake first), then left (Control Hub side), then turn it left (counterclockwise) | X goes **up**, Y goes **up**, heading goes **up**. Wrong X / Y → flip `PINPOINT_X/Y_DIRECTION` in Main. Wrong heading → the Pinpoint is upside down (label must face up) |
| 2. Distance | Tape on the floor. **CROSS** = zero here. Push **exactly 100 cm** straight forward (or sideways) | It shows the counts per mm (now 19.89, goBILDA 4-Bar pods; change `TICKS_PER_MM` in `pedro/Constants.java` only if it is clearly off) |
| 3. Offsets | Open floor, 60 cm free all around. **SQUARE** = spins 180° left by itself, **CIRCLE** = 180° right | After each spin: `X_POD_OFFSET` / `Y_POD_OFFSET` in mm; after both: the **AVERAGE** to put in Main (now −56.95 / −80.8 from the CAD). Do it 2–3 times, the numbers should agree within a few mm |
| 4. Gyro (optional) | **CROSS**, then turn the robot **exactly 10 full turns**, stop facing the same way | "total turned" should be 3600. If not, it shows a yaw scalar. goBILDA: needing less than 0.95 or more than 1.05 = bad device. Usually not needed |

- **TRIANGLE** = recalibrate the Pinpoint's gyro and zero everything. **The robot must stand still.**
- Any stick or button stops a spin.
- The pod offsets are set to **0** in this OpMode on purpose (the spin test measures them), so X / Y drift while turning here is normal.

## How the offset math works
With offsets 0, the Pinpoint tracks the point where the two pods' lines cross. When the robot spins in place, that point moves on a circle around the turning center. From how far it moved and how much the robot turned, the code works out where that point sits on the robot = the two offsets.

Related: [[Odometry Pods]], [[Tuning Constants]], [[Robot Test Checklist]]
