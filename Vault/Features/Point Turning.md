---
tags: [feature, driving, untested]
---
# Point Turning

In: [[Main TeleOp]]. Added 2026-11-16. **Untested.**

**TRIANGLE** switches the right stick between two modes:
- **NORMAL:** right stick left / right = turn. (Long buzz.)
- **POINT:** the robot turns to **face the way the right stick points**, seen from the driver: up = away from you, right = to your right, down = toward you, any angle in between. (Short buzz.)

## Details
- Push the stick **at least halfway** (`POINT_STICK_MIN` 0.5). Near the middle the stick's angle jumps around, and this also stops the stick's spring-back from choosing a new direction.
- Let go and the robot **finishes the turn**, then [[Heading Hold]] keeps that direction.
- "Arrived" = closer than 1° **and** turning slower than 10 °/s, so it doesn't overshoot.
- Own PID `pointPid`: `POINT_KP` 0.005, `KI` 0.02, `KD` 0.002, max power 0.6. These are the verified auto-turn values from [[Test TeleOp]].
- Starts in NORMAL (`POINT_TURN_AT_START = false`).
- OPTIONS, TRIANGLE and the [[Ball Grab]] cancel an unfinished point turn.

## Tuning
- Turns too slowly → raise `POINT_KP` a little.
- Swings past and back → lower `POINT_KP` or raise `POINT_KD`.

Related: [[Gamepad - Main TeleOp]], [[PIDController]]
