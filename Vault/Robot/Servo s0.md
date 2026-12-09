---
tags: [robot, hardware, servo, removed]
---
# Servo s0

> [!note] Removed on 2026-11-27
> `s0` is gone. Its port (Expansion Hub servo 0) is now `sL`, one of the two [[Arm Servos sL sR]]. CROSS now moves the ball arm. This note is only history.

**goBILDA Torque servo** on Expansion Hub **servo port 0**, config name `s0`, DS config type **"Servo"**.

- **CROSS (✕)** switches it between two positions:
  - `SERVO_POSITION_1` = **0.5** (the team set this on 2026-11-23, still tuning)
  - `SERVO_POSITION_2` = **1.0**
- It goes to position 1 when **START** is pressed. It never moves during INIT (servos must not move before START).
- 0 and 1 are the two ends of the servo's travel. With the "Servo" type the hub sends 600–2400 µs, which is most of this servo's range.

Related: [[Gamepad - Main TeleOp]], [[Robot Configuration]], [[Tuning Constants]]
