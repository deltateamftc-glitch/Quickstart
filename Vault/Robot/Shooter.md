---
tags: [robot, hardware, shooter, untested]
updated: 2026-12-16
---
# Shooter

**One motor:** `m2` (REV UltraPlanetary with encoder, Control Hub port 2). One-shooter design since **2026-11-16** (there used to be two, `m2` and `m3`).

## What it does
- From **START** to the end of the match it holds a constant **2450 rpm** since 2026-12-16 (`SHOOTER_RPM`; new 75° shooter and new spot; 2550 before, found with the bumpers on 2026-12-07). The bumper adjustment (`RPM_ADJUST`, + / − 50 rpm) is **commented out**, not deleted: remove the `//` on the lines marked RPM_ADJUST to use it again. Nothing moves during INIT (FTC rule).
- **Our own speed controller since 2026-12-07k** (before: the hub's PIDF, P 150 / I 5 / D 0). It spins the whole match at the same speed. **Soft start:** the target grows 0 → 2550 rpm in **1.75 s** (`SHOOTER_SPINUP_S`; 3.5 s until 2026-12-12, team: it waited too long at the start of the auto) with `SHOOTER_SOFT_KP` **0.0015** (was 0.0005, 3x so the wheel keeps up with the faster ramp) / `KI` 0.0005, no full-power jump. The autos take these from Main. Telemetry + robot log show "at speed after X s": still slow = raise `SOFT_KP` a little, big overshoot = lower it. **Then HOLD between shots** (since 2026-12-11): `SHOOTER_HOLD_KP` 0.0015 / `KI` 0.001, no full-power jumps, aim ±50 rpm around 2550 (the big P jerked the motor, knocking sound). **Aggressive ONLY while the balls are fed** (RT feeding, DPAD UP, the autos' shots; until 2026-12-11 the whole match): more than 100 rpm too slow (`SHOOTER_FULL_POWER_BELOW_RPM`) = full power, closer = `SHOOTER_HARD_KP` 0.003 + `KI` 0.002; feedforward `SHOOTER_KF` (1/6000 per rpm) × 12 V / battery voltage; I part limited to ±0.3; never brakes. **Not tuned yet.**
- `F` (feedforward) is calculated from the motor's free speed (6000 rpm, 28 ticks/rev), so the controller only fixes the small difference.
- Gear ratio 1:1 (`SHOOTER_GEAR_RATIO 1.0`). 2550 rpm = 1190 ticks/s.
- Telemetry shows the real rpm and **AT SPEED** (within 3 %, `SHOOTER_READY_TOLERANCE`).

## Safety nets
- If the shooter reports almost no speed 1 s after START (`SHOOTER_ENCODER_CHECK_SECONDS`), the encoder is probably not plugged in. It then runs on plain power and telemetry warns **NO ENCODER**.
- **Fixed 2026-12-11:** the team saw the shooter "randomly" drop to plain power mid-match (shot short, OK again after restarting the OpMode). Cause: that check ran every loop and switched **for good** on ONE low speed reading (one failed hub read returns 0, or a ball jammed in the flywheel for a moment). Now the speed must read under 10 % of the goal for **1 s in a row** (`SHOOTER_NO_SPEED_SECONDS`), and when it reads a real speed again (30 %, `SHOOTER_ENCODER_BACK_SHARE`) the speed control **comes back by itself**. Telemetry: "NO SPEED READING! plain power, comes back by itself" while it lasts, and "[encoder dropped out / came back N x]" afterwards. Each switch is written to the robot log (tag `MainTeleOp`, with the battery voltage): pull it with adb after a match where it happened, to see why (encoder cable on the Expansion Hub port 0 / hub connection / jam).
- `SHOOTER_FULL_POWER = true` skips speed control and runs full power (1.0).

## To check
- `M2_DIRECTION` = **FORWARD since 2026-12-08**: the team moved the shooter to the other side, so it spins the other way (was REVERSE).
- **Encoder (2026-12-08):** the encoder cable is in the **Expansion Hub encoder port 0** (it didn't reach m2's own port), so the SDK reports it as `mec0`'s encoder. Main reads the shooter speed with `mec0.getVelocity()` (`SHOOTER_ENCODER_MOTOR`, size only, `Math.abs`). mec0 (front-left wheel) runs RUN_WITHOUT_ENCODER, so it never uses that encoder. [[Secondary TeleOp]] still reads m2's own port: don't shoot with it until it is updated.
- PID tuning with real balls.

## History
1000 rpm (11-11) → 3:1 cartridge, full power (11-11) → back to 1:1, 1500 rpm (11-11) → 3000 rpm (committed 11-12) → one motor (11-16) → 2500 rpm (team, early Dec.) → 2400 rpm (12-07) → 2000 rpm (team, 12-07) + bumper adjustment (12-07) → **2550 rpm** found with the bumpers, adjustment commented out (12-07).

Related: [[Intake]], [[Tuning Constants]], [[Robot Test Checklist]]
- **Encoder check in the autos (2026-12-12d):** now the same fixed check as in Main (1 s in a row, comes back at 30 %); the numbers come from Main (`SHOOTER_ENCODER_CHECK_SECONDS`, `SHOOTER_NO_SPEED_SECONDS`, `SHOOTER_ENCODER_BACK_SHARE`).
