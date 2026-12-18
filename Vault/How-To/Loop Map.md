---
tags: [how-to, loop-speed, debugging]
updated: 2026-12-15
---
# Loop Map

**What eats the loop speed?** Since 2026-12-15 [[Main TeleOp]] measures every part of its loop with `teamcode/LoopProfiler.java`.

## On the Driver Station
Telemetry line **"loop map"**: milliseconds per loop in total, and the 4 biggest parts, e.g. `33.0 ms/loop: odometry (Pinpoint) 9.1  telemetry send (DS + Panels) 6.2 ...`. 33 ms per loop = about 30 loops per second.

## In the robot log (the full list)
Every 2 s Main writes one line, tag `LoopMap`:

`LOOPMAP loops=58 seconds=2.00 avg_ms=34.5 | gamepad=0.30/1.10 | odometry (Pinpoint)=8.12/11.30 | ...`

- `loops` / `seconds`: how many loops in those 2 s
- `avg_ms`: one loop on average (1000 / avg_ms = loops per second)
- each part: **average ms per loop / the slowest single time** in those 2 s
- `rest`: everything outside the marks (`opModeIsActive()`, loop top)

## Getting the log to Claude
1. Run Main for a while (camera UP and DOWN, drive, shoot, so every part shows up). Write down what you did and when.
2. Join the robot's Wi-Fi, run `connect_robot.cmd`.
3. Ask Claude: "pull the robot log and make the loop map". Claude runs `adb pull /sdcard/robotControllerLog.txt` and draws a chart from the `LOOPMAP` lines.

The parts follow the loop's sections (see the `// LOOP MAP` lines in the code): gamepad (incl. Panels gamepad), odometry (Pinpoint I2C read), buttons / servos / heading, shooter (battery voltage + encoder + power), AprilTags, go home + auto shoot, intake logic, m0 current read, ball counter + intake motors, drive (turning, hold, motor powers), telemetry text, camera exposure, telemetry send (DS + Panels), Panels field.

## First measurement (2026-12-15, two Main runs, 59 samples)
Chart (private Claude artifact): https://claude.ai/artifact/UvgvPQ4nYxjgau2XiuNPCr

- **25.5 ms per loop = 39 loops / s**, of which **21.3 ms (83 %) is talking to the hubs / Pinpoint**.
- drive (turning / hold / motors) **8.1 ms**: up to 4 motor power commands per loop (~2 ms each). The SDK sends a power whenever it changed at all, and heading hold / the sticks change it a little every loop.
- odometry (Pinpoint) **6.1 ms**: the I2C read.
- shooter **5.7 ms**: the Expansion Hub bulk read (first read of that hub in the loop) + the shooter power, which the speed controller changes every loop.
- telemetry text 1.9 + send 1.4 ms; ball counter + intake motors 1.1 ms; m0 current read only **0.3 ms** (not the cause).
- camera exposure: once 326 ms in a single loop, at the start of a run (camera setup).

## First fix (2026-12-15f, not measured yet)
- Drive motors and the shooter get a new power only when it moved by `DRIVE_POWER_SEND_STEP` 0.01 / `SHOOTER_POWER_SEND_STEP` 0.005 (exact 0 and ±1 always).
- Telemetry (text, DS + Panels send, field view) only every `TELEMETRY_PERIOD_S` 0.1 s.
- Expected about 15 ms per loop (≈ 60 / s). Measure again the same way and compare.
