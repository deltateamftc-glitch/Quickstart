---
tags: [feature, driving, untested]
---
# Heading Hold

In: [[Main TeleOp]] (always on), [[Test TeleOp]], [[Ball Detect TeleOp]]. Added 2026-10-09. **Untested.**

When nobody is turning the robot, it **keeps pointing the same way**, so uneven wheel drag or a bump can't rotate it.

## How
1. You let go of the turn stick.
2. The robot waits until it turns slower than 20 °/s (`HOLD_CAPTURE_DEG_PER_SEC`), then remembers that heading.
3. Every loop: `turn = -sign(err) · HOLD_KP · max(0, |err| − 1°) + HOLD_KD · turnRate`, limited to ±0.3.
   - The **KD** part resists any drift right away.
   - The **KP** part only starts past 1° (`HOLD_DEADBAND_DEG`) and grows smoothly from 0, so nothing jerks.

OPTIONS, the right stick, or an automatic turn cancels it. `HEADING_HOLD_ENABLED = false` switches it off.

## Test
- [ ] **Twist test:** twist the robot by hand while it stands still. It must **push back**. If it helps the twist, the sign is wrong.

Related: [[Field-Centric Drive]], [[Point Turning]], [[Tuning Constants]]
