---
tags: [opmode, experimental, odometry, untested]
file: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/experimental/OdometryTest.java
ds-name: Odometry Test
---
# Odometry Test

> [!warning] Out of date since 2026-12-07
> The pods now plug into the goBILDA Pinpoint, not into the hubs, so this OpMode no longer sees them. Main TeleOp shows the Pinpoint position instead (see [[Odometry Pods]]).

File: `experimental/OdometryTest.java`. On the DS: **"Odometry Test"**, group "Test". Not `@Disabled`.

Shows the robot's **position** from the [[Odometry Pods]] + [[IMU]]:
- **X** = forward, **Y** = left, in cm, measured from where the robot was at INIT.
- Heading in degrees.

## How it works
- Reads the pods **by hub + port**, not by motor name.
- Resets both pod encoders to 0 at INIT (through whichever motor is configured on that port; telemetry says if it worked).
- Tracking already runs during INIT while the wheels are loose, so you can **push the robot by hand**.
- Turning makes the pods roll too; the code removes that part using where each pod sits on the robot.
- The bottom of the telemetry shows the raw count of **every** encoder port on both hubs (that's how a loose cable was found on 2026-11-19).

## First steps (to do)
- [ ] **Sign check:** push forward → X goes up. Push left → Y goes up. If not, flip `FORWARD_POD_REVERSED` / `SIDEWAYS_POD_REVERSED`.
- [ ] **Calibrate:** push exactly 100 cm forward, put "ticks / 100" into `FORWARD_TICKS_PER_CM`. Same sideways for `SIDEWAYS_TICKS_PER_CM`. (Start value 513 is only an estimate.)
- [ ] **Spin test:** spin 5 turns on the spot. X and Y should stay near 0. If not, the pod positions (`FORWARD_POD_LEFT_CM`, `SIDEWAYS_POD_FORWARD_CM`) need adjusting.

This is our own math. Later, [[Pedro Pathing]]'s two-wheel localizer can use the same pods.
