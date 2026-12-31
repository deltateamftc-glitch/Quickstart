---
tags: [home]
updated: 2026-12-10
---
# deltateamftc Robot Vault

Rookie FTC team, **2026–27 season**. Everything about our robot and its code, in one place.
New here? Read [[Use This Vault]] first.

## The robot
- [[Robot Configuration]]: every port and name (**start here when something doesn't move**)
- [[Drivetrain]] · [[Intake]] · [[Shooter]] · [[Arm Servos sL sR]] · [[Camera Servos s2L s2R]] (old: [[Servo s0]])
- Sensors: [[IMU]] · [[Odometry Pods]] · [[Webcam]]

## Driving it
- [[Gamepad - Main TeleOp]]: the match controls
- [[Gamepad - Other OpModes]]

## OpModes (programs on the Driver Station)
- [[Main TeleOp]]: **the competition OpMode**
- [[Secondary TeleOp]]: full copy of Main from 2026-12-07 (with the ball grab, full telemetry)
- [[Shoot Anywhere TeleOp]]: "Main TeleOp 2 (lövés bárhonnan)", copy of Main that shoots from where it is, with the rpm for that place
- [[Test TeleOp]]: the test bench, new ideas go here first
- [[Main Auto]]: **our autonomous** (30 s, untested), two versions: "Auto kamerával" (shoot, garden pollen, tip check at the near spot, shoot near or far) and "Auto kamera nélkül" (shoot, garden pollen, park)
- [[Tip Check Test]]: "Billenés kamera teszt", calibrates the auto's camera tip check (what the camera sees, with / without the intake shaking)
- [[Camera Calibration]]: "Kamera kalibráció", for the AprilTag odometry correction (2026-12-16)
- [[Ball Track Test]]: "Labdakövetés teszt", the robot turns and the camera tilts to keep a held-up yellow ball in the middle (example)
- [[Ball Detect TeleOp]] · [[Odometry Test]] · [[Pinpoint Calibration]] · [[Go Home Tuner]] · [[Small Test OpModes]]

## Features
- Driving: [[Field-Centric Drive]] · [[Heading Hold]] · [[Point Turning]]
- Shooting: [[Auto Shooting]] (RIGHT TRIGGER, start positions, runaway stop)
- Live field view on the PC (Panels, http://192.168.43.1:8001) and Pedro's localizer: [[Pedro Pathing]]
- Camera: [[Ball Grab]] · [[Ball Detection]] · [[AprilTag Aim]]

## Code
- [[Code Structure]]: where things are and the rules
- [[Tuning Constants]]: the numbers you'll want to change
- Helpers: [[PIDController]] · [[WhiteBalanceProcessor]] · [[ColorSampler]]
- [[Pedro Pathing]]: its localizer is our odometry; its path follower is not set up yet ([[Main Auto]] drives with `GoToPose`)

## How to…
- [[Deploy to the Robot]]
- [[Branches and GitHub]]
- [[Robot Disconnects]] (troubleshooting)
- [[Loop Map]] (what eats the loop speed)
- [[Set Up a New Computer]] · [[Sync the Other Computer]]
- [[Upgrade SDK and Pedro]]

## Status
- [[Robot Test Checklist]]: what still needs a robot test
- [[Timeline]]: what we did when
- [[Lessons Learned]]: what didn't work (don't repeat it)
