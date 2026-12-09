---
tags: [robot, hardware, driving]
---
# Drivetrain

Four **goBILDA Yellow Jacket** motors with **mecanum wheels**, so the robot can drive in any direction and turn at the same time.

| Wheel | Name | Hub / port | Software direction |
|---|---|---|---|
| front-left | `mec0` | Expansion Hub 0 | **REVERSE** | (its ENCODER port carries the shooter's encoder since 2026-12-08: mec0 must stay RUN_WITHOUT_ENCODER)
| front-right | `mec1` | Control Hub 1 | forward |
| rear-left | `mec2` | Expansion Hub 2 | **REVERSE** |
| rear-right | `mec3` | Control Hub 3 | forward |

- The **left** side is reversed. (The usual advice "reverse the right side" was wrong for this robot, see [[Lessons Learned]].)
- All four use `BRAKE`, so the robot stops quickly when the stick is let go.
- The wheel-to-name map was found with **Motor ID Test** *before* the ports changed on 2026-11-19. If driving looks wrong, run it again ([[Small Test OpModes]]).

How the driving works: [[Field-Centric Drive]], [[Heading Hold]], [[Point Turning]].

Related: [[Robot Configuration]], [[IMU]]
