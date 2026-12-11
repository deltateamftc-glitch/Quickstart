---
tags: [feature, driving, removed]
updated: 2026-12-11
---
# Position Hold (REMOVED)

Was in [[Main TeleOp]] for one test on 2026-12-11, **removed the same day** (team: not needed).

What it did: when the left stick was let go, the robot remembered where it was (odometry) and drove back there with the go-home controller (`GoToPose`, `HOME_*` drive gains, top power 0.4), so it wouldn't roll on a few cm after stopping. Translation only ([[Heading Hold]] did the turning); pushed more than 40 cm = hold the new place instead; off during RT / SQUARE drives.

The code is gone from Main and was never committed to git (it was added and removed before the commit). FTC_HANDOFF 2026-12-11 (evening) describes how it worked, if it is ever wanted again.

Related: [[Heading Hold]], [[Field-Centric Drive]]
