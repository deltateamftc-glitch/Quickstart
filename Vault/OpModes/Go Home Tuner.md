---
tags: [opmode, experimental, odometry, tuning, untested]
file: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/experimental/GoHomeTuner.java
ds-name: Go Home Tuner
updated: 2026-12-07
---
# Go Home Tuner

File: `experimental/GoHomeTuner.java`. On the DS: **"Go Home Tuner"**, group "Test". Not `@Disabled` (being tested).

Tunes the **go-home controller** (the numbers that decide how the robot drives back to a spot), **not** the odometry itself (for that: [[Pinpoint Calibration]]). It uses the **same controller** (`GoToPose.java`) and the **same mecanum mix** as [[Main TeleOp]]'s SQUARE, and starts with Main's `HOME_*` numbers, so numbers that work here work the same in Main.

## Buttons
| Button | What it does |
|---|---|
| **SQUARE** | Drive to HOME (where the robot was at INIT, or where CROSS set it) |
| **CIRCLE** | Drive to the TEST SPOT (test X / Y / heading in the list, measured from home) |
| **TRIANGLE** | Back and forth: test spot, wait 1 s, home, wait, ... until any stick or button |
| **CROSS** | HOME = here (robot standing still) |
| Sticks | Drive by hand (robot-centric). A stick stops any automatic drive |
| **DPAD UP / DOWN** | Choose a number (`>>` marks it) |
| **DPAD LEFT / RIGHT** | Smaller / bigger by one step; **LB / RB** = 10 steps |
| **OPTIONS** | All numbers back to Main's |

After each drive, **LAST DRIVE** shows: arrived or not, the time, how far it went **past** the target (overshoot) and what was left over.

## How the controller works
`power = KP × distance still to go − KD × speed (+ KS while not there yet)`, never more than MAX. Turning works the same in degrees. Arrived = closer than DONE CM, straighter than DONE DEG, and (almost) standing still.

## Tuning order
1. **DRIVE KS**: the least power that moves the robot. Too low = it stops short and crawls the last cm.
2. **DRIVE KP**: raise it for a faster drive, until it starts to overshoot more than 1–2 cm.
3. **DRIVE KD**: raise it to brake earlier (less overshoot). Too high = slow and jerky.
4. The same for **TURN** (set "test heading deg" to e.g. 90).
5. **DRIVE MAX / TURN MAX** = top speed; **DONE CM / DEG** = how close counts as "arrived".

Then copy the numbers into Main's `HOME_*` constants ([[Tuning Constants]]) or give them to Claude.

Related: [[Main TeleOp]], [[Odometry Pods]], [[Gamepad - Main TeleOp]]
