---
tags: [opmode, experimental, untested]
file: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/experimental/SecondaryTeleOp.java
ds-name: Secondary TeleOp
updated: 2026-12-07
---
# Secondary TeleOp

File: `experimental/SecondaryTeleOp.java`. On the DS: **"Secondary TeleOp"**, group "Test". Not `@Disabled`.

**A full copy of [[Main TeleOp]] as it was on 2026-12-07, before Main was slimmed down.** Kept so nothing is lost. It has everything:
- [[Ball Grab]] (camera DOWN + HOME: search, drive at the balls, push) with [[Ball Detection]], the white balance ([[WhiteBalanceProcessor]]) and the color probe ([[ColorSampler]])
- ~~the startup check at INIT~~ removed on 2026-12-07 (nothing may move in INIT): nothing moves during INIT here either
- the full telemetry (version, intake, heading, arm, camera, ball grab, colors...)
- plus everything Main has: driving, intake / shooting, shooter 2550 rpm, ball arm, camera, [[AprilTag Aim]] + readout, [[Odometry Pods|odometry]] + SQUARE go home

Only change from that Main: the odometry Y direction is flipped (REVERSED), because Y read backwards.

> [!note] Not updated with Main
> Changes made to Main after 2026-12-07 are **not** in here (for example: arm DOWN = intake, camera UP 0.30). If the ball grab is needed again (e.g. for autonomous), take it from here.

Related: [[Main TeleOp]], [[Gamepad - Main TeleOp]], [[Tuning Constants]]
