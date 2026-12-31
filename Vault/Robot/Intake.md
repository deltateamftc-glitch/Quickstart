---
tags: [robot, hardware, intake, untested]
updated: 2026-12-31
---
# Intake

Since **2026-11-23** a ball passes **three** spinning wheel stages on its way to the [[Shooter]]. All three are REV UltraPlanetary motors.

```mermaid
flowchart LR
    F[Floor] --> S1["1st stage<br/>m0<br/>Exp. Hub p3"]
    S1 --> S2["2nd stage<br/>m3<br/>Exp. Hub p1<br/>(new)"]
    S2 --> S3["3rd stage<br/>m1<br/>Control Hub p0"]
    S3 --> SH["Shooter<br/>m2"]
```

| Stage | Name | Direction constant | Pickup (all match) | Shooting (DPAD UP / RT) |
|---|---|---|---|---|
| 1st | `m0` | `M0_DIRECTION` = REVERSE | 0.7 (`INTAKE_POWER`) | 0.7 (`M0_SHOOT_POWER`) |
| 2nd | `m3` | `M3_DIRECTION` = REVERSE (**a guess, check it**) | still | **1.0** (`M3_SHOOT_POWER`, 0.7 until 2026-12-11) |
| 3rd | `m1` | `M1_DIRECTION` = REVERSE | still | **1.0** (`M1_SHOOT_POWER`, 0.5 until 12-10, 0.7 until 12-11) |

- **Pickup**: **only stage 1** (`m0`) pulls balls in (since 2026-11-30). Stages 2 and 3 stay still, so balls don't go further yet.
- **Shooting**: all three feed the balls into the shooter, steadily, until DPAD UP again. Each stage has its own power (table above).
- **Arm DOWN = pickup** (since 2026-12-07): while the [[Arm Servos sL sR|ball arm]] is DOWN, `m0` spins at 0.7 by itself (`ARM_DOWN_INTAKE_POWER`). Shooting always wins. (The [[Ball Grab]], which also ran the pickup, is only in [[Secondary TeleOp]] now.)
- **Shooting: the 2nd stage pulses** (2026-12-18f, untested): `m3` 0.3 s at 1.0, 0.1 s stop, and again (`FEED_PULSE_ON_S` / `FEED_PULSE_OFF_S`), so balls stuck next to each other come loose; `m1` (1.0) and `m0` run steadily. (12-18d: only `m1` pulsed, 12-18e: `m1` and `m3` in turns.)
- **3rd stage (`m1`) outside shooting** (2026-12-18g, untested): **holds its place** with its own encoder (`teamcode/WheelHold.java`), so a ball can't turn it toward the [[Shooter]] or back out. The motor has 28 encoder steps per turn, with the 5.23:1 gearbox about 146 per wheel turn: 20 deg = 8 steps. Only braking let it turn, turning slowly backwards (12-18f) made the ball roll out.
- **Current readout + BALL COUNTER** (new method 2026-12-18, untested): [[Main TeleOp]] shows "intake m0 current" and "balls". `teamcode/BallCounter.java` measures a **baseline** of `m0`'s current (so a cold / warm bearing doesn't matter); the current goes up by 0.15 A or more and is **still up 0.5 s later** (`CHECK_S`) = ball(s), else only a spike (hit the wall). **How much it went up = how many balls came in together** (`BALL_RISE_AMPS` 0.15 / 0.45 / 0.70 / 1.15, since 2026-12-18d). **Ball 1 stays where it is; when ball 2 is in, `m3` pulls ONCE** (1.0 for 0.3 s, 2026-12-18h), then two more may come, without a pull. Balls that still lean on `m0` after the pull are not counted again (that made it stop at 3); only a rise after the pull is a new ball. **4 balls: FULL, `m0` stops** (short buzz); 4 at once = one pull, then stop. Safety net: the 4-ball current for 1 s with 2+ counted = FULL. **Short DPAD DOWN flush (under 1 s, `FLUSH_EMPTIES_S`) keeps the count**: if it had stopped, it goes on from 3, so one more may come in, and no second pull (before: it counted from 0 and pulled balls into the shooter). Limits (simulated): balls about 0.5-1 s apart can be missed (the 3rd comes in during the pull), pushing the wall longer than ~0.6 s counts as a ball. The 5-ball push-out was removed for now (team), to come back later. Every step goes to the robot log with the baseline, amps and battery volts. Main counts only after the first shot / flush; the autos assume the 4 preloaded balls (see [[Main Auto]]). Why it changed: the fixed amps ranges of 2026-12-15 (0 balls 0.6-0.7 A, 1: 0.9-1.0, 2: 1.15-1.25, 3: 1.4-1.5, 4: 2.1-2.3, 5: above 2.5) stopped at 3 or went on at 4 when balls got stuck behind each other or the bearing was cold / warm.
- **Two + two** (2026-12-31b, only [[Shoot Anywhere TeleOp]]): after the pull the counter looks at `m0` again; 2 balls there = stop.
- **Battery voltage and the current:** a DC motor's current is set by its load (torque), not by the voltage: with a weaker battery `m0` spins slower at the same power but draws about the same current for the same balls (the team's guess "weaker battery = more amps" fits things like phone chargers, not motors). So the limits are not voltage-corrected. To check: note the 4-ball amps on a full and on a weak battery.
- If a wheel pushes the wrong way, flip its `..._DIRECTION` constant (FORWARD ↔ REVERSE). Nothing else changes.

> [!note] Encoder ports
> Until 2026-12-07 `m3` and `m1` shared their encoder ports with the [[Odometry Pods]]. Since then the pods plug into the goBILDA Pinpoint, so those ports are free. Since 2026-12-18 `m1`'s own encoder is plugged in again (holding its place); `m3` runs on plain power.

## History
- 2026-11-11: two stages (`m0` main intake, `m1` "second wheel"). Shooting had "hiccups" (m0 back and forth).
- 2026-11-23: hiccups removed, steady 0.7. Later the same day: new middle stage `m3`, old `m1` became the 3rd stage.
- 2026-11-30: pickup = only stage 1 (`m0`); `m3` now spins only while shooting.
- 2026-11-30 (later): `m3` runs at full power (`M3_SHOOT_POWER` 1.0) while shooting; `m0` and `m1` stay at 0.7.
- Between 2026-12-02 and 12-07: the team lowered all three shooting powers to 0.3 in Android Studio.
- 2026-12-07: pickup = stages 1 + 2 (`m0` + `m3`, both 0.7). Shooting: `m0` 0.5, `m3` 0.7, `m1` 0.3.
- 2026-12-07 (later): m3 during pickup was not good → back to pickup = only `m0`. Shooting: `m0` 0.5, `m3` 0.5, `m1` 0.3.
- 2026-12-07 (later): the team set the shooting powers in Android Studio to `m0` 0.7, `m3` 0.7, `m1` 0.5.
- 2026-12-07 (later): arm DOWN runs the pickup (`m0` 0.7).
- 2026-12-11: the team found that two balls side by side can jam the stages and 0.7 can't push them through, so `m3` and `m1` feed at **full power (1.0)** while shooting (`m0` stays 0.7). Main + both autos.
- 2026-12-11 (later): **DPAD UP** feeds until DPAD UP is pressed again (no 5 s limit). **DPAD DOWN held = FLUSH**: all three stages backwards at full power (`FLUSH_POWER` -1.0), let go = normal; the pickup off / on toggle on DPAD DOWN is gone (`m0` spins all match).

Related: [[Gamepad - Main TeleOp]], [[Main TeleOp]], [[Robot Test Checklist]]
