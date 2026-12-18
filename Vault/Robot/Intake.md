---
tags: [robot, hardware, intake, untested]
updated: 2026-12-15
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
- **Current readout + BALL COUNTER** (2026-12-15, works; 15b changes untested): [[Main TeleOp]] shows "intake m0 current" (amps, peak, battery volts, how long the read took) and "balls". `teamcode/BallCounter.java` counts the balls from `m0`'s current while it picks up (the 2nd / 3rd stages stand still, so the balls queue up against `m0`). Team-measured at 0.7 power: 0 balls 0.6-0.7 A, 1: 0.9-1.0, 2: 1.15-1.25, 3: 1.4-1.5, 4: 2.1-2.3, 5: above 2.5. Limits halfway between them (`BALL_MIN_AMPS` 0.80 / 1.08 / 1.33 / 1.80 / 2.40). One reading of 1.80+ = a ball came in: `m0` keeps spinning 1 s (`CHECK_S`), then the median of that second decides: **4 = `m3` (2nd stage) pushes the balls up at 1.0 for 0.3 s while `m0` still spins at 0.7** (15e; 0.2 s at 0.7 was not enough, 0.7 s too much) (else the outermost ball could roll back out), **then FULL, `m0` stops** (short buzz); **5 = `m0` backwards 0.1 s** (`FLUSH_ONE_S`, -0.7; 2 s was too much) to push one out (long buzz), **then it picks up and counts again** (2026-12-15b; it used to stay stopped). Team-tested 2026-12-15: counting and the push-out work; less = a spike, keeps counting. Shooting or a DPAD DOWN flush starts the count over. DPAD RIGHT = counter on / off. Every decision goes to the robot log (tag MainTeleOp) with the amps and battery volts. **Since 2026-12-15g (untested):** Main starts counting only after the first shot / DPAD DOWN flush (balls left from before can't be counted right), and both autos use it too, without the push-out: 4 preloaded assumed, 0 after a shot, the garden pickup ends at 4 (see [[Main Auto]]).
- **Battery voltage and the current:** a DC motor's current is set by its load (torque), not by the voltage: with a weaker battery `m0` spins slower at the same power but draws about the same current for the same balls (the team's guess "weaker battery = more amps" fits things like phone chargers, not motors). So the limits are not voltage-corrected. To check: note the 4-ball amps on a full and on a weak battery.
- If a wheel pushes the wrong way, flip its `..._DIRECTION` constant (FORWARD ↔ REVERSE). Nothing else changes.

> [!note] Encoder ports
> Until 2026-12-07 `m3` and `m1` shared their encoder ports with the [[Odometry Pods]]. Since then the pods plug into the goBILDA Pinpoint, so those ports are free; the code still runs `m3` / `m1` on plain power (`RUN_WITHOUT_ENCODER`).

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
