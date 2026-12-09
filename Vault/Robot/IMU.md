---
tags: [robot, hardware, sensor]
updated: 2026-12-07
---
# IMU

The IMU tells the robot **which way it is facing** (heading / yaw).

> [!important] Main uses the Pinpoint's gyro since 2026-12-07
> [[Main TeleOp]] now takes its heading from the goBILDA Pinpoint's own gyro ([[Odometry Pods]]), not from this REV IMU (`HEADING_FROM_PINPOINT = true`). The REV IMU is only used if the Pinpoint is missing from the DS config, or if `HEADING_FROM_PINPOINT` is set to false. It must still be in the DS config (Main asks for it at INIT). The other OpModes still use this IMU.

- Config name `imu`, type **"REV 9-Axis IMU"** (an external BNO055 board, I2C address 0x29, on I2C bus 0).
- Mounted **logo UP**, **I2C port FORWARD**. In code: `LOGO_DIRECTION` and `I2C_PORT_DIRECTION`. If it is ever mounted differently, only those two constants change.
- Yaw is counter-clockwise positive. Verified on the robot.
- **OPTIONS** (held) resets the heading to 0 = "away from the driver". It also resets at INIT.

Used by: [[Field-Centric Drive]], [[Heading Hold]], [[Point Turning]], [[Ball Grab]] (push heading), [[Odometry Pods]].

> [!note] Acceleration
> The IMU's acceleration can be read (see **IMU Acceleration Test** in [[Small Test OpModes]]), but it **can't** be used for position: the error grows too fast. That's why we have [[Odometry Pods]].
