---
tags: [feature, driving, removed]
updated: 2026-12-11
---
# Position Hold (REMOVED)

Was in [[Main TeleOp]] for one test on 2026-12-11, **removed the same day** (team: not needed).

What it did: when the left stick was let go, the robot remembered where it was (odometry) and drove back there with the go-home controller (`GoToPose`, `HOME_*` drive gains, top power 0.4), so it wouldn't roll on a few cm after stopping. Translation only ([[Heading Hold]] did the turning); pushed more than 40 cm = hold the new place instead; off during RT / SQUARE drives.

The code is gone from Main; it is in git history (branch `claude/friendly-pasteur-3fdk7o`, the commit before "remove position hold") if it is ever wanted again.

Related: [[Heading Hold]], [[Field-Centric Drive]]
