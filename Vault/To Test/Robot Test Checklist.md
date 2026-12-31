---
tags: [todo, untested]
updated: 2026-12-31
---
# Robot Test Checklist

Everything that compiles but hasn't been tried on the robot yet. Tick the box when it works (click it in reading view), then drop "(untested)" in `FEATURE_LIST.md` and the feature's note.

## Shooting from anywhere ([[Shoot Anywhere TeleOp]], 2026-12-31)
- [ ] FIRST: slip measurement (Main, 2450 rpm, DPAD UP, open floor, 5 balls): distance to the first touch of the floor → `ShotMap.RPM_SCALE`
- [ ] Balls really leave over the front (intake side): `SHOOTER_DIRECTION_DEG` 0
- [ ] DS line "from here": drive around, % / rpm / deg change with the place; the wheel follows the rpm
- [ ] RT at (102, 74), then at (90, 110), then ~2.5 m away: turns, waits for the rpm, balls go in. All short / all long → `RPM_SCALE`; all left / right → `AIM_TRIM_DEG`
- [ ] RT outside the zone (beside the HIVE): drives to the nearest zone point, stops, shoots
- [ ] Push while feeding: feeding pauses, no driving back, turns to the HIVE again, finishes. Push out of the zone: drives back in
- [ ] AprilTag correction from other places than (102, 74): "AprilTag correction" line stays small and sensible
- [ ] After an RT shot with an AprilTag correction, measure the robot's center from the red wall (X) and the audience wall (Y) with a tape and compare with "field pos". The Springphy simulator says the correction is about 1 cm (X) and 3-4 cm (Y) off (`RED_NEAR_TAG_X/Y_CM` 149.4 / 136.4). Change it only if the tape says so too (Main and "Auto kamerával" use the same numbers)
- [ ] RT from far, about (91, 39): does the camera see the tags? In the simulator it saw none and waited 0.7 s for nothing. If the same on the robot: a distance limit in `tagsInPicture`
- [ ] Battery / motor sound OK while the rpm changes during driving
- [ ] Two + two (first DPAD DOWN 1 s with an EMPTY robot): 1 ball = `m0` spins on; 2nd ball = `m3` pulls 0.3 s, `m0` spins on; 3rd = spins on; 4th = `m0` stops
- [ ] Two + two, 4 balls at once: two pulled in, two stay at `m0`, it stops. Does the pull bring only two, and none into the shooter?

## Auto shooting, start positions, speed modes ([[Auto Shooting]], 2026-12-07j)
- [ ] INIT: LB / RB go through KÉK POZ 1, KÉK POZ 2, PIROS POZ 1, PIROS POZ 2 on the DS; nothing moves
- [ ] After START at each start position: left stick forward = away from the driver (red: toward column F, blue: toward column A)
- [ ] "field pos" matches the real place on the field (tape measure) after a drive
- [ ] RB = SPEED 2 (short buzz), LB = precise half power (long buzz)
- [ ] Intake `m0` spins from START; DPAD DOWN off / on; camera is UP at START
- [ ] Measure `CAMERA_PITCH_UP_DEG`, `CAMERA_FORWARD_CM / LEFT_CM / YAW_DEG`, our center-to-wall distance (`START_X/Y_CM`)
- [ ] Check `SHOOTER_DIRECTION_DEG` (0 = balls leave over the front / intake side)
- [ ] Find the best shooting spot for each cell, copy "field pos" → `SPOT_X/Y_CM`, `SPOT_AIM_DEG`
- [ ] RT: drives to the spot, turns, feeds 5 s, back to pickup by itself
- [ ] Push the robot > 5 cm while feeding: feeding stops at once, it drives back, then finishes the 5 s
- [ ] LT cancels in every step (driving, feeding); DPAD UP feeds 5 s right here and stops by itself
- [ ] At the spot nothing moves the robot's position (no camera fix since 2026-12-08): the Panels dot stays put while it shoots
- [ ] RUNAWAY STOP: if RT drives AWAY from the spot it stops after 30 cm with a long buzz (if it happens: a pod direction or `SHOOTER_DIRECTION_DEG` is wrong, tell Claude)
- [ ] Shooter soft start: about 3.5 s to 2550 rpm after START, then "aggressive"; rpm drop during a 5 s burst stays small (tune `SHOOTER_HARD_KP/KI`, `SHOOTER_KF`)
- [ ] Driving feels direct again (power ramp removed 2026-12-08), no lag on the sticks

## Pedro odometry + Panels field view (2026-12-08, [[Pedro Pathing]])
- [ ] Robot app stays up (no crash every minute; fixed 2026-12-08 by moving old OnBot Java jars, see [[Robot Disconnects]])
- [ ] Laptop on the robot Wi-Fi: http://192.168.43.1:8001 opens Panels; Field tab shows the robot after INIT of Main
- [ ] INIT with the robot still: "gyro calibration" says OK. Push it during INIT's first second: it says "the robot MOVED"; TRIANGLE (still) fixes it
- [ ] Stand still 30 s after INIT: heading stays put (no drift warning), the robot does not turn by itself after START
- [ ] goBILDA 4-Bar pods (19.89 counts/mm, 2026-12-08b): after INIT "pods since reset" counts start at 0; push left: Y pod goes UP (+)
- [ ] Push forward 100 cm: "pods since reset" X ≈ 100 (about 19,900 counts) and the Panels dot moves the same way as the real robot (else directions / `FIELD_VIEW_ROTATED_180`)
- [ ] Push left: field pos moves left as seen from the robot; spin 5 turns: X / Y stay within a few cm
- [ ] Check `SHOOTER_DIRECTION_DEG` (the CAD shows the shooter at the BACK, so probably 180)

## Laptop gamepad (2026-12-08c, [[Gamepad - Main TeleOp]])
- [ ] Laptop gamepad: left stick up = robot drives away from the driver (same as the DS gamepad); buttons work (CROSS arm, RT shooting, LT cancel)
- [ ] Holding the stick steady keeps the robot moving smoothly (no stutter); note the delay
- [ ] Switch to another browser tab while driving: the robot stops within a moment
- [ ] `PC_GAMEPAD` false before the competition

## Intake and shooting ([[Intake]], [[Shooter]])
- [ ] Shooter on the other side (2026-12-08e): spins the right way (`M2_DIRECTION` FORWARD), the telemetry rpm reaches 2550 and says AT SPEED (speed read through the Expansion Hub encoder port 0 = mec0), no "NO ENCODER"; the front-left wheel still drives normally
- [ ] DPAD DOWN: only stage 1 (`m0`) pulls balls in, stages 2 + 3 (`m3`, `m1`) stay still
- [ ] **New `m3` spins the right way** (else flip `M3_DIRECTION`)
- [ ] DPAD UP: all three feed the balls into the shooter
- [ ] Shooter direction right (`M2_DIRECTION`)
- [ ] Shooter reaches 2550 rpm and shows **AT SPEED**
- [x] RIGHT / LEFT BUMPER: best shooter speed found: 2550 rpm (2026-12-07), adjustment commented out
- [ ] Shooter gets back to speed fast after each ball (tune `SHOOTER_HARD_KP/KI`, since 2026-12-07k)

## Driving ([[Heading Hold]], [[Point Turning]], [[Drivetrain]])
- [ ] Heading hold twist test: twist by hand, robot pushes back
- [ ] POINT mode: robot faces where the right stick points, no overshoot
- [ ] Wheel map still right after the 11-19 port change (`mec1` on Control Hub port 1?)

## Ball arm in Main ([[Arm Servos sL sR]])
- [ ] Servo Test: find the in-sync DOWN numbers (sR / sL), starting from UP with DPAD
- [ ] CROSS: arm goes DOWN to about the right angle (`ARM_UP` 0.4 → `ARM_DOWN` 0) and back UP, no buzzing at either end
- [ ] Arm DOWN: the intake (`m0`) spins by itself; arm UP: it stops (unless DPAD DOWN had turned it on); DPAD UP still shoots

## Arm servos ([[Arm Servos sL sR]])
- [x] Servo Test: find which servo needs REVERSE (sL, 2026-11-27)
- [x] Servo Test: find the sL / sR positions where the arm is in sync (now sR 0.07 = sL 0.10, 2026-11-30)

## Camera pitch ([[Camera Servos s2L s2R]])
- [x] Camera Servo Test: which servo needs REVERSE (s2L, 2026-12-01)
- [x] Camera Servo Test: in-sync positions (s2R 0.10 = s2L 0.13, 2026-12-01)
- [ ] Main: CIRCLE tilts the camera DOWN (0) ↔ UP (0.30 since 12-07), no buzzing; ball grab still finds balls with the camera DOWN
- [ ] Main + Secondary: **nothing moves during INIT** (no startup check any more since 2026-12-07); shooter, arm and camera only start at START
- [ ] Main: camera UP: a line "RED SCORING (..% of its tags): distance / bearing / tag yaw" appears when the red basket is in view; camera UP + HOME = [[AprilTag Aim]]: the robot turns to face them and stops turning when centered, never drives; HOME / right stick / CIRCLE stop it
- [ ] Write down the s2L / s2R ports in [[Robot Configuration]]

## Ball grab ([[Ball Grab]], [[Ball Detection]])
- [ ] Full-circle search finds balls
- [ ] 0.45 s push stops in the right place
- [ ] Lost-ball chase in Main
- [ ] Gentle white balance doesn't make the picture blue
- [ ] Color probe: measure the real ball Y / Cr / Cb and tighten the range
- [ ] Measure `CALIBRATION_RADIUS_PX` (ball radius at 30 cm)

## Odometry ([[Odometry Test]])
- [ ] Sign check (forward → X up, left → Y up)
- [ ] 100 cm calibration of both pods
- [ ] 5-turn spin test

## Before a competition
- [ ] `@Disabled` on [[Ball Detect TeleOp]] (and other test OpModes)
- [ ] Deploy `master`, check `CODE_VERSION` on the DS

## Odometry: goBILDA Pinpoint ([[Odometry Pods]], since 2026-12-07)
- [ ] DS config: Expansion Hub → I2C Bus 1 → "goBILDA® Pinpoint Odometry Computer", name `pinpoint`; telemetry "odometry" says READY
- [ ] Drive around in an OpMode, then start a NEW OpMode (robot still at INIT): odometry shows X 0 / Y 0 / heading 0, no "RESET FAILED", and nothing drives off by itself
- [ ] During INIT push the robot forward (intake first): X goes up; push it left: Y goes up (Y was backwards, flipped to REVERSED 2026-12-07: check again)
- [ ] Push exactly 100 cm forward: X ≈ 100 (else fix `TICKS_PER_MM` in `pedro/Constants.java`)
- [ ] Spin on the spot a few turns: X / Y stay near 0 (else the pod offsets are off)
- [ ] **[[Pinpoint Calibration]]** (DS "Pinpoint Calibration"): step 1 directions (turn left = heading goes UP), step 2 push 100 cm → `PINPOINT_TICKS_PER_MM`, step 3 SQUARE + CIRCLE spins → put the AVERAGE offsets into Main, step 4 (optional) 10 turns = 3600
- [ ] Main with the **Pinpoint heading** (since 12-07f): field-centric, heading hold and POINT turning feel the same as with the REV IMU; telemetry does NOT say "heading from REV IMU"
- [ ] Turn the robot, press OPTIONS: the left stick's "forward" is the new direction; then SQUARE still drives back to the INIT spot correctly
- [ ] SQUARE: drives back to the INIT spot and turns back to the INIT direction, stops there (short buzz); SQUARE / a stick stops it on the way
- [ ] Main telemetry "loop": write down the loops per second with the camera DOWN and UP (for comparing later)
- [ ] **[[Go Home Tuner]]**: CIRCLE / SQUARE a few times, tune DRIVE KS → KP → KD, then TURN (test heading 90); copy the good numbers into Main's `HOME_*`
- [ ] Find the best shooting spot: note the RED SCORING distance / bearing / tag yaw there and give them to Claude

## Autonomous: [[Main Auto]] (since 2026-12-10)
- [ ] (12-10h) Both on the DS Autonomous list: "Auto kamerával" and "Auto kamera nélkül"; the INIT telemetry says which one runs
- [ ] (12-10h) Shooting: all three intake wheels feed at 0.7 (`m1` too, was 0.5), in Main (DPAD UP / RT) and in both autos
- [x] (12-10h) First shooting spot (57, 81) / 38°: landed in the MIDDLE of C3 (team, 12-11)
- [x] (12-11) Spot (37, 60) / 34° tried; team chose the first spot (65, 68) / 45° again (Main RT + both autos)
- [ ] (12-11) m3 + m1 at full power (1.0) while shooting: do two balls side by side still jam? Are balls fed too fast for the shooter (rpm drops a lot)?
- [ ] (12-10h) Garden row: the robot turns to 180° past the row, goes down next to the audience wall, drives slowly along the 4 balls into the corner and backs out. Does m0 pull all 4 in, also the ones right at the wall? (else lower `GARDEN_ROW_Y`)
- [ ] (12-10h) "Auto kamera nélkül": after the garden it parks in the red loading zone (robot partly inside, NOT touching the wall), before 30 s
- [ ] (12-10h) Blue start: the path is turned 180° (garden at F6, shoots into D4 first, parks in the blue loading zone near the audience)
- [ ] DS: Autonomous list → "Auto kamerával" (was "Main Auto"), INIT, LB / RB = PIROS 1, robot at B1 facing away from the audience; telemetry shows the start, field pos and gyro OK
- [ ] First on a free floor, robot can roll: watch it drive to the first spot, shoot, go to the corner, then the second spot. Any "STOPPED at step ..." line: write it down
- [ ] At the first spot: does "tags seen" show RED AUDIENCE? If not, the camera can't see the cell from there (check `SHOOTER_DIRECTION_DEG` / camera angle)
- [ ] **Tip check calibration (12-11b, [[Tip Check Test]])**: robot at the check spot (SQUARE), HIVE as at the start (C3 up): CIRCLE 3x with intake OFF, 3x with intake ON (CROSS), 1x with the shooter ON too → write down the result lines. Then tip the HIVE by hand (C4 up): CIRCLE 3x → must be NOT SEEN; write down which groups it still sees (C4 / blue?). If C3 is not seen at all: DPAD UP / DOWN until it is, write down the angle
- [ ] Tip check in the auto (12-11b): HIVE left alone → "NOT tipped -> shoot here"; tipped by hand during the garden pickup → "TIPPED -> far spot"; never "CAN'T TELL"
- [ ] Garden: does the intake (m0 only, arm UP) really pick up the pollen? Enough time (`PICKUP_WAIT_S`)?
- [ ] Time: everything done within 30 s? (time line on the telemetry)
- [ ] Blue (KÉK 1): the turned (point-symmetric) path
- [ ] **Camera auto exposure** (Main + Main Auto, 2026-12-10): in INIT watch the DS Camera Stream: within 1-2 s the picture gets bright and not blue; telemetry "camera" brightness near 115. Point the camera at the lamps / window and away: it stays usable. Write down the "camera" line if it looks wrong
- [ ] Main Auto at the first spot: "tip check" line says "baseline OK" (RED AUDIENCE seen with the intake paused)
- [ ] Camera warning: start Main with the camera unplugged → after ~6 s the top line says "!! CAMERA NOT WORKING ..."; with the camera working the line is not there
- [ ] (curve OFF since 12-10d) Camera stream colors normal again (not red); WB still OK. With a new webcam (C270): "camera" line shows exposure ms + gain, brightness near 115 even with a lamp in view
- [x] (12-11) BRIO 105: exposure control works (team: "the exposure correction is good"; log: exposure 8.3 → 25 ms by itself)
- [ ] (12-11) Camera Stream right side up after `PICTURE_ROTATE_180` (not mirrored: text reads normally); AprilTag lines still appear
- [ ] (12-11) Window / lamp in view: "camera" line shows "xx% white (ignored)" and the tags stay bright enough to be found
- [ ] (12-11) AprilTag distance with the BRIO: put a tag group at a measured distance, compare with the telemetry (`TAG_LENS_FX/FY` probably need a new value)

## 2026-12-11 (later): buttons, flush, OPTIONS, position hold, shooter check
- [x] DPAD UP: feeding stays ON (no 5 s stop); DPAD UP again stops it (short buzz); LT also stops it
- [x] DPAD DOWN held: all three intake wheels spin BACKWARDS at full power, shooter unchanged; let go = back to normal (pickup on again, a DPAD UP feeding goes on)
- [x] OPTIONS (with `PC_GAMEPAD` true): short buzz; point the robot away from you, press OPTIONS, then left stick up = drives away from you
- [x] Camera UP (0.27) looks right for the AprilTags
- [x] [[Position Hold]]: worked, but the team removed it (not needed)
- [ ] Shooter: whole match without "NO SPEED READING"; if "[encoder dropped out / came back N x]" shows, pull the robot log (tag MainTeleOp) for Claude

## 2026-12-12: field-centric after the auto, aim 3° right
- [ ] Run "Auto kamera nélkül" from PIROS 1, then INIT Main TeleOp without moving the robot: INIT shows ">> FOLYTATÁS AZ AUTÓ UTÁN (PIROS ...)" and the field pos matches where the robot really is (Panels)
- [ ] Then left stick up = drives away from the RED wall, whatever way the robot faces; "stick forward" says "away from the RED wall"
- [ ] Main TeleOp alone from PIROS 1 (no auto before, don't press OPTIONS): left stick up = robot strafes to its right, toward the blue wall
- [ ] RT at the near spot: robot faces ~3° more right than on 12-11; hits better?
- [ ] Autos: the shot also faces ~3° more right
- [ ] After the auto, INIT Main shows "Odometry NOT reset: it goes on exactly where the auto left it" (not the "!! didn't match" line); Panels shows the robot where it really stands

## 2026-12-12b: auto to the flower
- [ ] "Auto kamerával": after the 2nd shot it drives to the right flower (near spot → red wall A2/A3, far spot → rear wall B6/C6), facing it straight, and stops with the arm tip ~30 cm away; arm goes DOWN, intake spins
- [ ] Measure the real gap, then lower `FLOWER_GAP_CM` in small steps (e.g. 30 → 20 → 10 → 5) until the arm just goes into the flower's bottom opening. Never push hard
- [ ] Time: does it reach the flower before 30 s?

## 2026-12-12c: faster shooter spin-up
- [ ] Auto: the shooter telemetry says "at speed after X s" ≈ 2 s or less, and the first shot no longer waits at the spot
- [ ] Main TeleOp: the same line at the start of the teleop
- [ ] No big overshoot / knocking right after the spin-up (if it overshoots, lower `SHOOTER_SOFT_KP`; if still slow, raise it a little)
- [ ] Autos: whole auto without "NO SPEED READING"; if "[encoder dropped out / came back N x]" shows, pull the robot log (tag MainAuto)
- [ ] (12-12c) Flower: the arm goes DOWN right after the 2nd shot, the robot lines up in front of the flower, then creeps in slowly; it now stops ~10 cm closer than before (arm reach 10 cm, gap 5 cm). If it still stops short / pushes too hard, tell Claude how many cm
- [ ] (12-12d) Flower: presses ~10 cm deeper (wheels may slip a little), then backs out, arm UP, parks in the loading zone (at least partly inside, not touching the wall) before 30 s. If it is late, lower `PARK_LATEST_START_CAMERA_S` (25)
- [ ] (12-12d) If the auto ends with the arm DOWN at the flower: Main TeleOp starts with the arm still DOWN (no jump into the flower top); CROSS raises it
- [ ] (12-12d) Arm DOWN 0.13 (1-2° lower) reaches the flower opening
- [ ] (12-12d) Far spot (after the tip): now 4° more left (`SHOOT_AIM_TRIM_FAR_DEG` +1). Still right of the cell → +2 / +3; too far left → 0
- [ ] (12-12d) Blue: KÉK 1 = rear wall E6, front toward the audience (PIROS 1 turned 180°); the auto should look exactly like red, seen from the blue wall
- [ ] Main telemetry "intake m0 current" (2026-12-15): what is "[read .. ms]"? Did "loop" per second drop compared to before 12-15?
- [x] Ball counter: pick up 1, 2, 3 balls one by one, "balls" must follow (works, 2026-12-15)
- [x] 4th ball: after about 1 s short buzz, "FULL", `m0` stops (works, but the outermost ball could roll out: m3 nudge added 15b)
- [x] 15b: 4th ball: `m3` spins 0.2 s at 0.7: not enough (team)
- [x] 15c: 4th ball: `m3` 0.7 s at 1.0: too much (team)
- [x] 3 in, then 2 at once: long buzz, one ball pushed out (works, 2026-12-15; 2 s was too long, `m0` did not restart)
- [ ] Weak battery (~12 V): note the 4-ball amps, compare with a full battery
- [ ] DPAD RIGHT: counter OFF (long buzz), `m0` picks up again; ON (short buzz)
- [x] [[Loop Map]] (15d): measured 2026-12-15 (25.5 ms / loop, see the note)
- [ ] 15f faster loop: "loop" per second up (goal ~60)? Driving, heading hold, point turning and go home feel the same? Shooter still AT SPEED? Then a new [[Loop Map]] (pull the log for Claude)
- [ ] 15g autos: telemetry "balls" = "4 (assumed)" at START, 0 after the shot, counts during the garden pickup; with 4 picked up: m3 nudge, m0 stops, it skips to "back out" (log tag MainAuto). Roll a 5th ball into the corner: it must not come in.
- [ ] 15g Main with balls already inside: "not counting until the first shot"; after the first shot it counts normally

## 2026-12-16: new shooter, camera mount, spots, AprilTag correction (in this order)
- [ ] Camera Stream during INIT: picture right side up, text not mirrored (`PICTURE_ROTATE_180`)
- [ ] CIRCLE in Main: UP really is higher than DOWN, no buzzing / end stop at 0.38
- [ ] RT at low risk first (hand on LEFT TRIGGER): near spot (102, 74) = 20 cm left of and 13 cm beyond the tile corner B1/C1/B2/C2, facing the cell; far spot = its mirror image (102, 291.8)
- [ ] `SHOOTER_RPM` 2450 and `SHOOT_AIM_TRIM_DEG` from the new spot
- [x] [[Camera Calibration]]: measured 2026-12-16, numbers in `TagPositionFix.java`
- [ ] New "Kamera kalibráció" from PIROS POZ 1, SQUARE, stand still: "ellenőrzés" under 3 cm
- [ ] Main: RT at the shooting spot, the AprilTag line shows a small correction and the shot still goes in
- [ ] After calibrating: push the robot 10 cm by hand with the wheels lifted, RT: "AprilTag correction" shows ~10 cm and it shoots from the right place
- [ ] Same on BLUE: the correction must not be bigger than on red
- [ ] Tip check still works from the new spot ([[Tip Check Test]])
- [ ] From the near spot to the far one (auto after a tip, RT): it goes out beside the HIVE and back in, ~6 cm or more from the legs. Finger on STOP
- [ ] POZ 2 → 1st spot: passes the flower on the side wall without touching
- [ ] KÉK POZ 1 (E6, rear wall): the auto does exactly what it does from PIROS POZ 1
- [ ] After INIT on POZ 1 the Panels circle is fully inside the field (on 12-16 it was half outside the audience wall)

## 2026-12-18: laptop + PC merged (the combination is new)
- [ ] "Auto kamerával" from PIROS POZ 1, finger on STOP: both shots, flower, back out, PARK all fit in 30 s (AprilTag stops + flower are together for the first time). Too late → lower `PARK_LATEST_START_CAMERA_S` (25)
- [ ] From the new spot (102, 74) to the red wall flower, and from the far spot (102, 291.8) to the rear wall flower: nothing touched on the way
- [ ] Aim at the near spot (`SHOOT_AIM_TRIM_DEG` −3) and at the far spot (`SHOOT_AIM_TRIM_FAR_DEG` +1) with the 75° shooter
- [ ] At the flower the [[Intake]] stops at 4 balls (ball counter), then it still backs out and parks

## 2026-12-18b: new ball counter (robot standing still first, watch the "balls" line)
- [ ] DPAD DOWN briefly with an empty robot: "0 (baseline ..)" after about 1.5 s. Write down the baseline
- [ ] Ball 1: about 0.6 s later `m3` pulls it in, count 1. Ball 2: the same. Ball 1 must NOT reach the shooter after the two pulls (else shorten `PULL_S`)
- [ ] Ball 3: count 3, no pull. Ball 4: short buzz, FULL, `m0` stops, and the outermost ball doesn't roll out
- [ ] Write down the baseline and the amps at every ball (or pull the robot log for Claude): is 0.15 A (`RISE_AMPS`) right?
- [ ] Hit the wall without a ball: still 0 ("spikes ignored"). Drive around fast: still 0
- [ ] Balls quickly after each other: how close can they come before one is missed?
- [ ] 12-18c: current read 10x a second: the "loop" rate did not drop noticeably

## 2026-12-18d: several balls at once, m1 pulses
- [x] 12-18c: balls 2-3 s apart are counted right (team)
- [x] 12-18d: pulling in ball 1 and 2 separately: sometimes stops at 3 (team), replaced by 12-18h
- [ ] 12-18h FIRST: single balls 3 s apart: ball 1 no pull, ball 2 one pull, ball 3 and 4 no pull, stop at 4
- [ ] 12-18h: never stops at 3 (if it does: note what "balls" shows and pull the log)
- [ ] 12-18h: 3 balls in, tap DPAD DOWN shortly (under 1 s): "balls" says 3, no pull, stops after one more. Held 1 s or more = 0
- [ ] 2 at once, 3 at once, 4 at once: right count; at 4 `m0` stops after about 1 s. Then about 0.5 s and 1 s apart
- [ ] Pull the robot log for Claude (baseline + amps of every ball)
- [ ] `m1` doesn't turn any more when a ball pushes on it
- [ ] 12-18f shooting: `m3` (2nd) pulses 0.3 s on / 0.1 s stop, `m1` (3rd) runs steadily toward the shooter; stuck balls come loose
- [x] 12-18f: `m1` turning slowly backwards: the ball rolls out (team), replaced by 12-18g
- [ ] 12-18g FIRST: telemetry "3rd intake (m1)": turn the wheel by hand after START: the degrees change and it pushes back (degrees don't change = encoder cable / port; "LET GO" = wrong direction)
- [ ] 12-18g: one full wheel turn by hand in INIT of a test OpMode = about 146 steps? (checks the 5:1 gearbox)
- [ ] 12-18g: it doesn't swing back and forth / buzz, also right after a shot
- [ ] 12-18g: balls coming in turn it less than 20 deg ("most" in the telemetry / log)
- [ ] 12-18g: `m1` doesn't get hot with 4 balls pushing for a minute
- [ ] RT with 4 balls: do all 4 leave in 2 s?
