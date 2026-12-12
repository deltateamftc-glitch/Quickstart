---
tags: [feature, driving, verified]
updated: 2026-12-12
---
# Field-Centric Drive

In: [[Main TeleOp]] (always on), [[Test TeleOp]], [[Ball Detect TeleOp]]. ✅ verified on the robot.

**"Forward" on the left stick always means away from the driver**, no matter which way the robot is facing. Also called "headless". It uses the robot's heading: in [[Main TeleOp]] from the Pinpoint's gyro since 2026-12-07 ([[Odometry Pods]]), elsewhere from the [[IMU]].

- **OPTIONS** (hold) = heading reset. Point the robot away from you first.
- In Test and Ball Detect, **SHARE** switches it (and [[Heading Hold]]) off for plain robot-centric driving.

## The math (sin/cos or "polar" mecanum)
```
theta = atan2(y, x) - heading     ← the "- heading" is what makes it field-centric
power = hypot(x, y)
s = sin(theta - π/4),  c = cos(theta - π/4),  max = max(|s|, |c|)

frontLeft  = power * c / max + turn
frontRight = power * s / max - turn
rearLeft   = power * s / max + turn
rearRight  = power * c / max - turn
```
If `power + |turn| > 1`, all four are divided by it so none goes over 1.

- Forward = `-left_stick_y` (the stick's Y is negative when pushed up).
- Turn: +turn = clockwise, but +yaw = counter-clockwise, so heading PIDs flip the sign.

Related: [[Drivetrain]], [[Heading Hold]], [[Point Turning]]

## Which way is "forward" (2026-12-12)
- [[Main TeleOp]] sets "away from the driver" from the alliance: red drivers stand at the **left (red) wall**, so forward = toward the blue wall (field +X); blue = the opposite (game manual: the LOADING ZONE is next to its alliance's ALLIANCE AREA). The robot's start direction doesn't matter, as long as the odometry knows it.
- **After an auto** Main now continues from the auto's end position ("FOLYTATÁS AZ AUTÓ UTÁN" at INIT). Before 2026-12-12 it reset to the start position, so the driving was turned by (real heading − start heading), e.g. 90° after the park facing 180°.
- **OPTIONS** makes the robot's CURRENT front the new forward. Pressed while the robot faces somewhere else (e.g. at PIROS 1, facing away from the audience), forward then drives along the robot's own front = "robot-centric", turned 90°. The "stick forward" telemetry line shows whether OPTIONS set it.
