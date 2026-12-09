---
tags: [opmode, experimental]
---
# Small Test OpModes

All in `experimental/`. Most are `@Disabled`: to run one, delete its `@Disabled` line and deploy again ([[Deploy to the Robot]]).

| OpMode (DS name) | File | On DS? | What it's for |
|---|---|---|---|
| **Motor ID Test** | `MotorIdTest.java` | no | Spins one drive motor at a time to find which port drives which wheel. Right bumper = all four at 25/50/75/100 %. CROSS / SQUARE / TRIANGLE / CIRCLE = one motor at 50 %. ✅ verified |
| **IMU Acceleration Test** | `ImuAccelerationTest.java` | no | Reads acceleration straight from the IMU chip. Just for learning, can't give position. ✅ verified |
| **Mecanum TeleOp** | `MecanumTeleOp.java` | no | Simple robot-centric drive without the IMU. ✅ verified |
| **Mecanum Field-Centric (Sin/Cos)** | `MecanumTeleOpSinCos.java` | no | The original field-centric drive that Main grew out of |
| **Circle Button Test** | `CircleButtonTest.java` | no | Our first hello-world |
| **Square Button Test** | `SquareButtonTest.java` | **yes** | Hold SQUARE → "Square is pressed" |
| **Servo Test** | `ServoTest.java` | **yes** | Moves the two arm servos `sL` / `sR` one at a time in 0.01 steps, to find their direction and sync positions. See [[Arm Servos sL sR]]. (untested) |
| **Camera Servo Test** | `CameraServoTest.java` | **yes** | Same as Servo Test for the camera pitch servos `s2L` / `s2R` (START = s2R 0 / s2L 0.03). See [[Camera Servos s2L s2R]]. (untested) |

Bigger ones have their own notes: [[Test TeleOp]], [[Ball Detect TeleOp]], [[Odometry Test]].

Related: [[Code Structure]]
