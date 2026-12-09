---
tags: [controls]
---
# Gamepad - Other OpModes

For the match OpMode see [[Gamepad - Main TeleOp]].

## [[Test TeleOp]]
| Button | What it does |
|---|---|
| Left stick / right stick | Drive / turn (field-centric, heading hold) |
| OPTIONS (hold) | Heading reset |
| CROSS ✕ | Auto-turn back to 0° (right stick cancels) |
| SHARE | Stabilization (field-centric + heading hold) on / off |
| DPAD DOWN / UP | `m0` one way / the other (tap = keeps spinning, again = stop) |
| DPAD RIGHT / LEFT | the same for `m1` |
| TRIANGLE | `m0` unjam move (0.08 s one way, 0.5 s the other) |

## [[Ball Detect TeleOp]]
| Button | What it does |
|---|---|
| Sticks, OPTIONS, CROSS, SHARE | Same as Test TeleOp (CROSS only in NORMAL mode) |
| CIRCLE (hold) | Turn to face the closest ball (NORMAL mode) |
| HOME (PS) | Next mode: NORMAL → FOLLOW → HIT (1 / 2 / 3 buzzes) |
| TRIANGLE | HIT mode: start / stop searching |
| SQUARE | Color fix (software white balance) on / off |
| DPAD UP / DOWN / LEFT | Camera white balance: warmer / colder / auto |

## [[Odometry Test]]
| Button | What it does |
|---|---|
| Left stick / right stick | Plain robot-centric drive at 60 % |
| OPTIONS | Reset position and heading to 0 |

## Servo Test
For [[Arm Servos sL sR]]. Nothing moves during INIT.

| Button | What it does |
|---|---|
| START | Both go to the in-sync UP position (sR 0.07, sL 0.10) |
| DPAD UP / DOWN | BOTH + 0.01 / − 0.01 (stay in sync) |
| DPAD RIGHT / LEFT | BOTH + 0.05 / − 0.05 (a buzz = one servo is at the end) |
| LEFT BUMPER / LEFT TRIGGER | `sL` + 0.01 / − 0.01 |
| RIGHT BUMPER / RIGHT TRIGGER | `sR` + 0.01 / − 0.01 |
| SQUARE | `sL` limp (no power) / on again |
| CIRCLE | `sR` limp (no power) / on again |

## Camera Servo Test
For [[Camera Servos s2L s2R]]. Nothing moves during INIT.

| Button | What it does |
|---|---|
| START | Both go to the in-sync 0 (s2R 0.00, s2L 0.03) |
| DPAD UP / DOWN | BOTH + 0.01 / − 0.01 (stay in sync) |
| DPAD RIGHT / LEFT | BOTH + 0.05 / − 0.05 (a buzz = one servo is at the end) |
| LEFT BUMPER / LEFT TRIGGER | `s2L` + 0.01 / − 0.01 |
| RIGHT BUMPER / RIGHT TRIGGER | `s2R` + 0.01 / − 0.01 |
| SQUARE | `s2L` limp (no power) / on again |
| CIRCLE | `s2R` limp (no power) / on again |
