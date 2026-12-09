---
tags: [code, helper]
file: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PIDController.java
---
# PIDController

File: `PIDController.java`. Our shared PID helper.

A **PID controller** turns "how far off am I?" (the error) into "how hard should I push?" (the power):
- **P** (proportional): push harder the farther off you are.
- **I** (integral): if you're stuck a little bit off for a while, push a bit more.
- **D** (derivative): if you're closing in fast, brake so you don't overshoot.

## Use
```java
PIDController pid = new PIDController(kP, kI, kD, integralZone);
double power = pid.update(error);   // call once per loop
pid.reset();                         // when starting a new move
```

## Details
- Measures the time between calls itself.
- The first call after `reset()` uses only P, so there's no jump from an old time step.
- **Anti-windup:** the I part only builds up while `|error| < integralZone`. Outside that, it's zeroed, so it can't pile up during a big move.

## Used by
[[Point Turning]] (`pointPid`), [[Ball Grab]] (aiming `aimPid`, push heading `pushPid`), auto-turn in [[Test TeleOp]] and [[Ball Detect TeleOp]].
