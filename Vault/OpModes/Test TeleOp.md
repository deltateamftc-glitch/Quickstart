---
tags: [opmode, experimental, test-bench]
file: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/experimental/TestTeleOp.java
ds-name: Test TeleOp
---
# Test TeleOp

**The test bench.** File: `experimental/TestTeleOp.java`. On the DS: **"Test TeleOp"**, group "Test". Not `@Disabled` on purpose, so it is always on the DS.

New ideas are tried here before they go into [[Main TeleOp]].

## What's in it
- The old Main TeleOp (before the 2026-11-11 rewrite): [[Field-Centric Drive]], [[Heading Hold]], **CROSS auto-turn to 0°** (PID, stops only when really still), **SHARE stabilization switch**.
- **Intake tests:** separate toggles for `m0` and `m1`, an unjam move, and a live current (amps) readout of `m0` with the peak since INIT.

> [!note]
> It still knows only `m0` and `m1`, not the new `m3` stage.

Controls: [[Gamepad - Other OpModes]]. Auto-turn values (`HEADING_KP` 0.005, `KI` 0.02, `KD` 0.002, tolerance 1°) are the verified ones that [[Point Turning]] copies.
