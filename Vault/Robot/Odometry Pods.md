---
tags: [robot, hardware, sensor, odometry, untested]
updated: 2026-12-08
---
# Odometry Pods

Two unpowered "dead wheels" that roll on the floor and count how far the robot moved. Added **2026-11-18**. Since **2026-12-07** they plug into a **goBILDA Pinpoint odometry computer**, which works out the position by itself.

- Each pod: a **goBILDA 4-Bar Odometry Pod** (32 mm wheel), from the same goBILDA kit as the Pinpoint → **19.89436789 counts per mm** (goBILDA's own number, `TICKS_PER_MM` in `pedro/Constants.java`, since 2026-12-08). Until 2026-12-08 the code assumed REV Through Bore pods (51.33 counts per mm), so every distance read about 2.6× too short. Check it: push the robot exactly 100 cm forward, "pods since reset" X must say ~100 cm / ~19,900 counts.
- The Pinpoint's raw encoder counters count from when the robot is switched on; a reset does not zero them and the direction setting does not flip them (goBILDA: they are "unmodified counters"). Only the position uses the direction. So "pods since reset" subtracts the count at INIT and applies the direction itself.

## goBILDA Pinpoint (since 2026-12-07)
- On the **Expansion Hub, I2C bus 1**. DS config: Expansion Hub → I2C Bus 1 → **"goBILDA® Pinpoint Odometry Computer"**, name **`pinpoint`**.
- Lies **flat** (its own gyro gives the heading).
- **X pod** (measures forward) → Pinpoint **X** port. **Y pod** (measures sideways) → Pinpoint **Y** port.
- Reports **X** (forward) and **Y** (left) in cm from where the robot was at **INIT**, plus its heading (+ = counterclockwise). At INIT every OpMode does a **full reset** (`PinpointReset`, since 2026-12-07): settings again, X / Y / heading to 0, gyro recalibrated, and it waits until it really reads 0. **The robot must stand still at INIT.** (Why: the Pinpoint and the SDK driver keep old numbers between OpModes, and the driver ignored the jump back to 0 after long drives, see [[Lessons Learned]].)
- **Since 2026-12-08 read through [[Pedro Pathing]]** (its `PinpointLocalizer`, `teamcode/PedroOdometry.java`). ALL Pinpoint settings (name, offsets, counts per mm, directions) are in `pedro/Constants.java`; Main's `PINPOINT_*` are copies. Pedro counts in inches, `PedroOdometry` turns it into cm (no inch / cm mix-up found).
- **Gyro calibration needs a STILL robot (2026-12-08):** the reset now checks the pod counts during the ~0.3 s calibration and redoes it if the robot moved. A robot pushed during calibration got a creeping heading and turned slowly by itself.
- Used in [[Main TeleOp]]: telemetry "field pos (Pedro)" / "pods since reset" / "gyro calibration", the Panels field view + SQUARE = drive home ([[Gamepad - Main TeleOp]]).
- **Its gyro is Main's heading since 2026-12-07** (field-centric, heading hold, POINT turning; `HEADING_FROM_PINPOINT`), instead of the REV [[IMU]]. OPTIONS only moves the driving's "forward"; the odometry X / Y / heading stay as they were since INIT (so go home still works).

## Where the pods are (CAD top view v10)
![[odometria_felulnezet_v10.png]]

Turning center in the drawing: X 348.95 mm, Y −13.7 mm (in the drawing, bigger X = robot's LEFT).

| Pod | Measures | Wheel position | Offset from the turning center | Pinpoint number |
|---|---|---|---|---|
| X pod (blue) | forward / back | X 292 mm | **56.95 mm to the RIGHT** | `PINPOINT_X_POD_OFFSET_MM` = **−56.95** (left = +) |
| Y pod (green) | left / right | Y −94.5 mm | **80.8 mm BEHIND** | `PINPOINT_Y_POD_OFFSET_MM` = **−80.8** (forward = +) |

## First checks on the robot
1. Telemetry "odometry" says READY (not "NOT FOUND"). If NOT FOUND: the DS config name or bus is wrong.
2. During INIT, push the robot **forward** (intake first): X goes **up**. Push it **left** (toward the Control Hub side): Y goes **up**. Otherwise flip `X_POD_DIRECTION` / `Y_POD_DIRECTION` in `pedro/Constants.java`. **Done for Y on 2026-12-07:** it read backwards, so `PINPOINT_Y_DIRECTION` = REVERSED.
3. Push exactly 100 cm: X says ~100. Otherwise fix `TICKS_PER_MM` (pedro/Constants).
4. Spin on the spot a few turns: X and Y stay near 0 (if not, the offsets are off).

**To measure instead of guess:** [[Pinpoint Calibration]] does checks 2–4 step by step and shows the numbers to type into Main (counts per mm from a 100 cm push, both offsets from a 180° spin, the gyro yaw scalar from 10 turns).

## History
- 2026-11-18: pods added, read straight from the hubs (Control Hub encoder port 0 = forward pod, Expansion Hub encoder port 1 = sideways pod; old positions 8.5 cm left / 13 cm behind and 3.5 cm right / 16 cm behind). Read by [[Odometry Test]].
- 2026-11-19: loose encoder cable on the Control Hub found with the raw-port readout and fixed.
- 2026-12-07: new pod frame (CAD v10), pods now plugged into the goBILDA Pinpoint. [[Odometry Test]] (hub ports) no longer reads them. `m1` / `m3` may use their own encoder ports again.
- 2026-12-07 (later): Main's heading comes from the Pinpoint's gyro; [[Pinpoint Calibration]] OpMode added.
- 2026-12-08: the team said the pods are goBILDA 4-Bar pods: counts per mm 51.33 → 19.89; "pods since reset" counts now start at 0 and follow the direction setting.
- 2026-12-08: read through Pedro's Pinpoint localizer; settings moved to `pedro/Constants.java`; reset only accepts a still gyro calibration; Panels field view.

Next: tune Pedro's follower so it can drive paths with this localizer ([[Pedro Pathing]]).
