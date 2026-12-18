---
tags: [history]
updated: 2026-12-16
---
# Timeline

What happened when, 2026–27 season. The full detail is in `FTC_HANDOFF.md`.

## September
- **09-30** Upgraded to **FTC SDK 12.0 / Pedro 3.0.1** by merging Pedro's Quickstart. First team code: field-centric drive, CROSS auto-turn, [[PIDController]], test OpModes. ✅ all on the robot.
- **09-30** [[Ball Detect TeleOp]]: purple balls found and aimed at. ✅

## October
- **10-01** Ball Detect: green balls, closest ball, FOLLOW and HIT modes. ✅ Main auto-turn retuned (`KP` 0.005, 1°).
- **10-07** Lost-ball chase (FOLLOW), [[WhiteBalanceProcessor]] for yellow room light.
- **10-08** Loop speed display.
- **10-09** [[Heading Hold]].
- **10-12** SHARE stabilization switch. `FEATURE_LIST.md` started.

## November
- **11-11** **Main TeleOp rewritten** as the match-only OpMode; the old one became [[Test TeleOp]]. New season → **yellow balls**. [[Ball Grab]] built; the SDK's YELLOW matched the floor, so we made our own color range + [[ColorSampler]]. ✅ **Ball grab worked on the robot.** Shooter changed many times (rpm, gear ratio, direction).
- **11-12** Everything committed and pushed (`023f598`). `CLAUDE.md`, handoff and the Wi-Fi script moved into the repo.
- **11-16** [[Point Turning]] (TRIANGLE), [[Servo s0]] (CROSS), **one-motor [[Shooter]]**, version line in telemetry. Started the [[Branches and GitHub|branch workflow]].
- **11-18** Two [[Odometry Pods]] + [[Odometry Test]]. Both read 0.
- **11-19** Loose encoder cable found and fixed. **Real DS config** written down ([[Robot Configuration]]); pods now read by hub + port.
- **11-23** Shooting "hiccups" removed (steady 0.7). Servo position 1 = 0.5. **Third [[Intake]] stage** (`m3`) added in the middle. This vault created.
- **11-27** Front ball arm with two servos ([[Arm Servos sL sR]]). **Servo Test** OpMode to find their directions and sync positions.
- **11-27** (later) sync found (sR 0 = sL 0.09). **Main TeleOp:** the ball arm replaces [[Servo s0]]; CROSS = UP (0) ↔ DOWN (0.5).
- **11-30** New ball arm UP position: **sR 0.07 = sL 0.10** (offset 0.03). `ARM_DOWN` 0.557 (set by the team).
- **11-30** (later) On CROSS the arm went the **wrong way**. Servo Test now starts at the synced UP and DPAD moves both servos together, to find DOWN.
- **11-30** (later) Team set the arm to UP 0.4 / DOWN 0. **Pickup = only the 1st stage** (`m0`); `m3` spins only while shooting.
- **11-30** (later) Shooting: middle stage `m3` at **full power**.
- **12-01** Two camera pitch servos `s2L` / `s2R` ([[Camera Servos s2L s2R]]) + **Camera Servo Test**.
- **12-01** (later) Camera sync s2R 0.10 = s2L 0.13. **Main:** CIRCLE = camera DOWN (0) ↔ UP (0.4); **startup check** at INIT (shooter → m1 → m3 → m0 → arm → camera).
- **12-02** **Main:** [[AprilTag Aim]]: camera UP + HOME turns the robot to face the BioBuzz AprilTags (only turns, never drives). HOME with the camera DOWN is still the [[Ball Grab]].
- **12-07** **Main:** pickup now spins stages 1 + 2 (`m0` + `m3`, 0.7 each). Shooting powers per stage: `m0` 0.5, `m3` 0.7, `m1` 0.3.
- **12-07** (later) Back to pickup = only `m0` (m3 during pickup was not good). Shooting: `m0` 0.5, `m3` 0.5, `m1` 0.3. [[Shooter]] 2500 → **2400 rpm**.
- **12-07** (later) Team set [[Shooter]] to 2000 rpm. **Temporary:** RIGHT / LEFT BUMPER = shooter + / − 50 rpm, to find the right speed.
- **12-07** (later) [[Shooter]] **2550 rpm** found with the bumpers; bumper adjustment commented out. **Odometry:** goBILDA Pinpoint on Expansion Hub I2C bus 1, pods plugged into it (CAD v10 offsets), position in Main telemetry; SQUARE = drive home (temporary). Camera UP 0.4 → **0.24**. [[AprilTag Aim]] fixed (tags only come as groups) + distance / bearing / tag yaw readout.
- **12-07** (later) **Main slimmed down:** only driving, intake / shooting, arm, camera, AprilTags, odometry. Ball grab, color tools and startup check moved to the new [[Secondary TeleOp]] (full copy). Telemetry only shooter / AprilTags / odometry (rest commented out). **Arm DOWN = intake spins.** Odometry Y flipped (REVERSED). Camera UP 0.24 → **0.30**.
- **12-07** (even later) **Heading from the Pinpoint:** Main's driving (field-centric, heading hold, POINT turning) now uses the Pinpoint's gyro instead of the REV IMU (`HEADING_FROM_PINPOINT`, REV IMU if no Pinpoint). OPTIONS no longer resets the gyro, it just remembers a new "forward". New [[Pinpoint Calibration]] OpMode: directions, counts per mm, pod offsets (180° spin), yaw scalar.
- **12-07** (last) **Startup check removed completely** (also from [[Secondary TeleOp]]): nothing may move during INIT in a match, it took long, and the robot must stand still while the Pinpoint gyro calibrates at INIT.
- **12-07** (night) **Go home = PD controller** (shared `GoToPose`, also used by the new [[Go Home Tuner]] OpMode). Main: **loop speed counter** back, MANUAL bulk reads, camera live view off, a single bad Pinpoint read no longer cancels go home, "odometry bad reads" counter. Robot disconnects since the Pinpoint: see [[Robot Disconnects]].
- **12-07** (night, later) **Full odometry reset at INIT** in every Pinpoint OpMode (`PinpointReset`): a new OpMode drove off "like crazy" because old odometry numbers survived (see [[Lessons Learned]]). Main go home: 8 s timeout, stops if the odometry is stuck.
- **12-07** (night, last) **Competition prep in Main:** [[Auto Shooting]] (RIGHT TRIGGER: drive to the nearest shooting spot, turn, AprilTag position fix, feed 5 s, back to pickup; pushed = pause + drive back; LEFT TRIGGER = cancel), **start positions** chosen with LB / RB at INIT (KÉK 1/2, PIROS 1/2) + our field coordinates (`FieldLocalizer`), **speed modes** (RB = SPEED 2, LB = precise half), intake on from START, camera UP at START, DPAD UP = 5 s feeding right here. Shooting spots, start positions, camera angle and tag field positions still have to be measured.
- **12-07** (night, very last) **Shooter soft start + aggressive control** (own controller: 0 → 2550 rpm in 3.5 s, then full power when 100 rpm too slow, big P + I otherwise), **power ramp for every other motor** (`PowerRamp`, +0.1 per loop, stopping at once), **AprilTag fix only saved during a shot**, applied at the next RT / SQUARE (the robot never moves away from its shooting spot).
- **12-08** **Pedro odometry + Panels:** Main's position comes from [[Pedro Pathing]]'s Pinpoint localizer (settings in `pedro/Constants.java`), live field view at http://192.168.43.1:8001. **Power ramp removed** (laggy driving; shooter soft start kept). **AprilTag position fix removed** (nothing moves the position at the shooting spot). **Slow self-turning found:** the gyro calibrated while the robot was pushed; the reset now only accepts a still calibration (TRIANGLE in INIT = recalibrate). **RUNAWAY STOP** for auto shooting / go home. **Robot crash loop every minute fixed** (old OnBot Java jars, see [[Robot Disconnects]]). Later: the pods are **goBILDA 4-Bar pods**, counts per mm 51.33 → 19.89 (distances had read ~2.6× too short). Then: **laptop gamepad** drives Main through Panels (`PC_GAMEPAD`, practice only).
- **12-10** **First autonomous: [[Main Auto]]** (experimental, untested), from the team's drawing: nearest shooting spot → shoot into the cell that starts UP → camera tip check (cell's tags gone = HIVE tipped) → pick up the pollen in the A1 corner → shoot again (far spot if tipped, else the same spot). Blue = mirrored. Drives with `GoToPose` + Main's `HOME_*` gains.
- **12-10** (later) **Camera fix:** our own **auto exposure + white balance** (`CameraAutoExposure`, in Main and [[Main Auto]], see [[Webcam]]): the webcam's own auto made the picture very dark and blue, so the tip check never saw the tags. Tip check: tags never seen = "CAN'T TELL" (same cell again), not "tipped". Corner pickup: only `m0`, arm stays UP.
- **12-10** (even later) **Camera not found:** the hub's log showed the USB 3.0 controller locks up when the camera stops (only a full power cycle helps); USB 2.0 shares a hub with the Wi-Fi chip (Wi-Fi freezes). Main / [[Main Auto]] now show "!! CAMERA NOT WORKING" with the fix. See [[Webcam]].
- **12-10** (evening) **Webcam can't set its exposure** (robot log: no exposure mode supported), so a lamp / window still darkened the picture. Added a **software brightness curve** (gamma to median 115 on every picture, before the AprilTag finder). See [[Webcam]].
- **12-10** (evening, later) The brightness curve made the picture **red** (only noise in the dark parts): **switched off**. The webcam's USB descriptor shows it has **no exposure control at all**; firmware rewriting ruled out. Real fix: a webcam with exposure control (e.g. Logitech C270). See [[Webcam]].
- **12-10** (night) **Two autos + fixes** (team): "Auto kamerával" ([[Main Auto]], camera tip check) and **"Auto kamera nélkül"** (no camera at all: shoot, garden pollen, **park in the loading zone**: 5 points, counts toward the SWARM RP). Garden pollen now picked up **along the row** at the audience wall (game manual), not into the corner at 45°. Blue = the red path **turned 180°** (point-symmetric field: blue garden F6, blue D4 starts up), not mirrored. New red shooting spot **(57, 81) / 38°** from the team's drawing (Main + autos). All three [[Intake]] wheels feed at **0.7** (`m1` was 0.5).
- **12-11** **New webcam: Logitech BRIO 105** ([[Webcam]]). Its exposure can be set (SDK: Manual + AperturePriority, 0.5-250 ms, gain 0-255); needed a DS config rescan ("Webcam 1" was tied to the old camera's id). `CameraAutoExposure` now ignores blown-out pixels (window, lamp) when measuring, so they can't darken the AprilTags; team: "exposure correction is good". Picture was upside down → turned 180° in software (`PICTURE_ROTATE_180`). Shooting spot moved **30 cm back and aimed at the right side of the cell**: red audience **(37, 60) / 34°** (was (57, 81) / 38°, which hit the middle).
- **12-11** (later) Team compared the three shooting spots on the robot and chose the **first one again: (65, 68) / 45°** (Main + autos). Two balls side by side jammed the [[Intake]] → `m3` and `m1` feed at **full power (1.0)** while shooting (`m0` stays 0.7).
- **12-11** (evening) [[Main TeleOp]] controls: **DPAD UP** feeds until pressed again (no 5 s limit); **DPAD DOWN held = flush** (all [[Intake]] stages backwards, full power; the pickup toggle is gone); **OPTIONS heading reset fixed** (Panels' combined gamepad never set `start`, so `copy()` lost OPTIONS since 12-08); **shooter "random plain power" fixed** (one low speed reading latched it for the whole match; now 1 s in a row, and it comes back); `CAMERA_UP` 0.30 → 0.27; new experimental [[Position Hold]].
- **12-11** (night) Team tested: DPAD UP toggle, flush, OPTIONS reset and the lower camera all **work**. [[Position Hold]] removed (not needed). Pushed to GitHub.
- **12-11** (late) [[Main Auto]] tip check moved: shot → garden → **tip check at the near spot, intake paused** → shoot near (C3 seen) or far (tipped). New [[Tip Check Test]] to calibrate the camera at the competition.
- **12-11** (laptop) [[Shooter]]: calm **HOLD** between shots (no jerking / knocking), **aggressive only while feeding** ([[Main TeleOp]] and [[Main Auto]]); `SHOOT_SECONDS` 2 s (was 5 / 4). Untested.
- **12-11** (laptop) New [[Ball Track Test]] ("Labdakövetés teszt"): robot turns + camera tilts to follow a held-up yellow ball. Untested.
- **12-12** Team: field-centric turned 90° in the teleop after starting at PIROS 1; shooting should face ~3° more right. Found: Main reset its odometry to the start position at INIT even right after an auto, so in a match it believed the robot still faced the start direction. Now the autos hand their position to [[Main TeleOp]] ("FOLYTATÁS AZ AUTÓ UTÁN", `AutoPoseHandoff`), a "stick forward" telemetry line, and `SHOOT_AIM_TRIM_DEG` −3 in Main + [[Main Auto]]. Untested.
- **12-12** (later) Aim trim 3° → **5°** right. After an auto, [[Main TeleOp]] no longer resets the Pinpoint at all: it keeps the live position + heading (5 min window, reset only if it doesn't match the auto's last pose). Untested.
- **12-12** (later) Aim trim back to **3°** (5° was too much). [[Main Auto]] "Auto kamerával": after the second shot, to our **nearest flower**, facing it, 30 cm gap (`FLOWER_GAP_CM`), arm DOWN + intake. Untested.
- **12-12** (later) [[Shooter]] spin-up about twice as fast: ramp 1.75 s (was 3.5), soft P 0.0015 (was 0.0005), in [[Main TeleOp]] and both autos; telemetry "at speed after X s". Untested.
- **12-12** (later) [[Main Auto]]: the old shooter encoder check (one low reading = plain power for the rest of the auto) replaced with Main's fixed one. Untested.
- **12-15** [[Main TeleOp]] telemetry: new line **"intake m0 current"** (amps of the 1st [[Intake]] wheel + peak since START, read 10x a second).
- **12-15** (later) **Ball counter** without a sensor: `teamcode/BallCounter.java` counts the balls from `m0`'s current (team-measured ranges); 4 = `m0` stops, 5 = `m0` backwards 2 s (one out). DPAD RIGHT = on / off. Current read 5x a second (loop dropped to ~30 / s, cause not clear yet: the read time is now on the DS).
- **12-15** (evening) Team tested the ball counter: **counting and the 5-ball push-out work**. Fixes (15b): after pushing one out the pickup starts again (it stayed stopped); push-out 2 s → **0.1 s** (2 s pushed out too much); at 4 balls **`m3` pushes the balls up for 0.2 s at 0.7** while `m0` still spins, then stop (the outermost ball could roll back out of the [[Intake]]).
- **12-15** (late, 15c) Ball counter nudge at 4 balls: `m3` now **1.0 for 0.7 s** (0.7 for 0.2 s was not enough); `m0` stays 0.7.
- **12-15** (late, 15d) Loop speed had dropped to ~30 / s already before the m0 current read. New **[[Loop Map]]** (`LoopProfiler`): Main logs every 2 s how many ms each part of the loop takes (tag LoopMap). Current read back to 0.2 s (the 0.4 on disk was meant for the nudge time).
- **12-15** (15e) Ball counter nudge at 4 balls: `m3` 1.0 for **0.3 s** (0.7 s was too much).
- **12-15** (15e) First [[Loop Map]]: 25.5 ms / loop = 39 loops / s; 83 % is hub / Pinpoint traffic: drive motor powers 8.1 ms, Pinpoint 6.1 ms, shooter 5.7 ms. The m0 current read is only 0.3 ms.
- **12-15** (15f) **Faster loop** from the [[Loop Map]]: drive / shooter power sent only on a real change (0.01 / 0.005), telemetry only 10x a second. Expected ~15 ms / loop, not measured yet.
- **12-15** (15g) **Ball counter in the autos** (4 preloaded assumed, 0 after a shot, the garden pickup stops at 4 and goes on; no push-out in the auto) and **Main counts only after the first shot / flush**. Untested.
- **12-16** The ball counter work (desktop) and the competition changes (laptop) brought together. **New shooter (75°)** and **new camera mount**: new shooting spots ([[Auto Shooting]]), camera angles 0.06 / 0.38, picture no longer turned. **AprilTags correct the odometry's drift** at the shooting spot, after calibrating with [[Camera Calibration]]. Untested.
- **12-16** (later) The team drew the real shooting spot: the tile corner B1/C1/B2/C2, **2450 rpm**. Start positions are now **POZ 1 / POZ 2**, blue = red turned 180° ([[Auto Shooting]], new picture). RT and the autos go around the HIVE's legs (`HiveRoute`).
- **12-16** (later) Lens position from the CAD put into `TagPositionFix` ([[Webcam]]).
- **12-16** (evening) First [[Camera Calibration]] on the robot. Its formula was too sensitive, worked out again by hand: tags at (149.4, 136.4), camera 58.5° up, lens 380, `CAMERA_UP` 0.41. **The AprilTag odometry correction is ON.** The calibration OpMode now checks itself.
- **12-16** (evening) [[Shooter]] 2450 → **2350 rpm** (`SHOOTER_RPM`, Main and both autos).
- **12-16** (evening, later) The team moved the shooting spot to **(102, 74) / 58°** (light blue circle on their drawing; the other three follow from it) and went back to **2450 rpm** ([[Auto Shooting]]).
