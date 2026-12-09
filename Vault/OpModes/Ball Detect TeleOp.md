---
tags: [opmode, experimental, vision]
file: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/experimental/BallDetectTeleOp.java
ds-name: Ball Detect TeleOp
---
# Ball Detect TeleOp

The webcam playground. File: `experimental/BallDetectTeleOp.java`. On the DS: **"Ball Detect TeleOp"**, group "Experimental". Not `@Disabled` while it is being tested.

> [!warning] Before a competition
> Add `@Disabled` so it doesn't show up next to [[Main TeleOp]].

It finds **purple and green** balls (last season's DECODE game pieces, the SDK's `ARTIFACT_PURPLE` / `ARTIFACT_GREEN`). This season's yellow balls are only in Main (see [[Ball Detection]]).

## Modes (HOME switches)
- **NORMAL:** drive yourself. Hold CIRCLE = turn to the closest ball. ✅ verified 2026-09-30 / 10-01
- **FOLLOW:** stays about 10 cm from a green ball. ✅ verified 2026-10-01. Lost-ball chase added 2026-10-07 (untested).
- **HIT:** TRIANGLE searches (sweeps ±90°), then drives at the green ball and pushes through it. ✅ verified 2026-10-01, before the push got stronger (0.6 power, 1 s).

FOLLOW and HIT are **green only** because the team's purple sofa fooled them.

## Extras
- Telemetry says where each ball is in a 3×3 grid ("bottom left").
- Loop speed and camera frames per second.
- Color fix ([[WhiteBalanceProcessor]], full strength) on SQUARE, and the webcam's own white balance on the D-pad.

It's an **independent copy** of the drive code: its auto-turn is still `HEADING_KP 0.02` / 2° tolerance, unlike [[Test TeleOp]].

Controls: [[Gamepad - Other OpModes]]
