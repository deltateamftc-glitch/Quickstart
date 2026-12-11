---
tags: [robot, hardware, servo, untested]
updated: 2026-12-11
---
# Arm Servos sL sR

The **front arm (lever)** that rolls the balls out. Two servos hold the **same arm**, one on each side, facing each other.

| Name | Port | Side |
|---|---|---|
| `sL` | Expansion Hub **servo port 0** | left |
| `sR` | Control Hub **servo port 0** | right |

DS config type: **"Servo"**.

## The problem
- Because they face each other, they turn **opposite ways** (inverted): one of them needs `Servo.Direction.REVERSE`.
- They were not mounted at exactly the same angle, so the **same number gives a different arm angle** (out of phase). We need an offset between them.
- If the two servos want different angles, they **fight** each other through the arm (buzzing, getting hot). Don't leave them fighting for long.

## How we find the numbers: [[Small Test OpModes|Servo Test]]
1. Start **Servo Test**. At START both go to **0**.
2. Press **LB** a few times (sL goes up) and **RB** a few times (sR goes up). See which way each one turns.
3. If they turn opposite ways, flip `SL_REVERSED` or `SR_REVERSED` in `ServoTest.java`.
4. Move each one with **LB / LT** and **RB / RT** (0.01 per press) until the arm sits straight with no buzzing. Write down both numbers.
5. If they fight, **SQUARE** / **CIRCLE** makes sL / sR limp (no power), so you can line up the other one by hand.

## Results
- Direction (2026-11-27): **`sL` is reversed** (`SL_REVERSED = true`), `sR` normal. Now the same number change moves both sides the same way.
- Positions in sync: first (2026-11-27) sR 0 = sL 0.09; **new (2026-11-30): sR 0.07 = sL 0.10**, so sL always gets sR + 0.03 (`ARM_SL_OFFSET`).

## In Main TeleOp (since 2026-11-27, untested)
- **CROSS** switches the arm: **UP** = `ARM_UP` 0.4 (rest position, at START) ↔ **DOWN** = `ARM_DOWN` 0.08 (leaned down; team-set, first 0 on 2026-11-30). **Found on disk 2026-12-11 (team-set in Android Studio): `ARM_UP` 0.59, `ARM_DOWN` 0.14, `ARM_SL_OFFSET` 0.14.**
- **Arm DOWN = intake (2026-12-07):** while the arm is DOWN, the [[Intake]] (`m0`) spins by itself at 0.7 (`ARM_DOWN_INTAKE_POWER`). Arm UP = back to what DPAD DOWN had set. Shooting always wins. The arm is used for balls and for collecting pollen from the flower. **From the floor it is not needed** (team, 2026-12-10): there only `m0`, the outermost intake stage at the front, spins inward and the arm stays UP (see [[Main Auto]]'s corner pickup).
- Both servos always move together (sR = the number, sL = the number + 0.03). Tune `ARM_DOWN` if DOWN is too far or not far enough.
- **2026-11-30:** first UP was 0.07 and DOWN 0.557, but DOWN went the wrong way. After measuring in Servo Test the team set UP 0.4, DOWN 0 (DOWN = lower numbers).


Related: [[Robot Configuration]], [[Gamepad - Other OpModes]], [[Robot Test Checklist]]
