---
tags: [feature, vision, autonomous-ish]
---
# Ball Grab

In: [[Secondary TeleOp]] (**taken out of [[Main TeleOp]] on 2026-12-07**: it was made for auto and is not tested there yet). With the camera DOWN, press **HOME (PS)** and the robot collects yellow balls by itself, over and over. HOME again, touching a stick, or moving the camera (CIRCLE) stops it. (With the camera UP, HOME is [[AprilTag Aim]] instead.)

✅ **Worked on the robot on 2026-11-11** with the custom color range. The changes after that (full-circle search, shorter push) are untested.

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> SEARCH: HOME
    SEARCH --> APPROACH: ball group seen for 0.2 s
    APPROACH --> PUSH: closer than 20 cm,<br/>or ball touches top/bottom edge,<br/>or lost when it was closer than 40 cm
    APPROACH --> LOST: lost (after 0.3 s grace)<br/>while it was far away
    LOST --> APPROACH: seen again
    LOST --> SEARCH: gave up (1.5 s or 120°)
    PUSH --> SEARCH: after 0.45 s
    SEARCH --> IDLE: HOME or stick
    APPROACH --> IDLE: HOME or stick
    LOST --> IDLE: HOME or stick
    PUSH --> IDLE: HOME or stick
```

| State | What the robot does | Main constants |
|---|---|---|
| **SEARCH** | Spins in full circles (clockwise) at 0.25. When it sees balls, stands still 0.2 s to make sure | `SEARCH_TURN_POWER`, `SEARCH_DIRECTION`, `LOCK_CONFIRM_SECONDS` |
| **APPROACH** | Steers toward the biggest **group** of balls, drives at 0.35 | `AIM_KP` 0.001, `HIT_APPROACH_POWER`, `CLUSTER_DISTANCE_PX` 100 |
| **PUSH** | Drives straight at 0.6 for 0.45 s, holding its heading, so the ball goes into the intake | `HIT_PUSH_POWER`, `HIT_PUSH_SECONDS` (1 s drove ~40 cm too far) |
| **LOST** | Ball left the picture while far (overshoot): turns the way it left | `LOST_SECONDS`, `LOST_MAX_TURN_DEG`, `LOST_TURN_POWER` |

- The **pickup** ([[Intake]] stage 1 only) runs by itself during the whole grab (`AUTO_INTAKE_DURING_GRAB`), unless you are shooting. Afterwards it goes back to what DPAD DOWN had set.
- **Groups:** each ball gets a score = total size of the balls within 100 px of it. The robot aims at the best group's middle.
- Telemetry **"camera sees"** = how many yellow blobs the camera finds, so you can tell a real ball from a false lock.

How balls are found: [[Ball Detection]]. Older version with FOLLOW mode: [[Ball Detect TeleOp]].
