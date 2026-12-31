---
tags: [opmode, experimental, shooting, odometry, untested]
file: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/experimental/ShootAnywhereTeleOp.java
ds-name: Main TeleOp 2 (lövés bárhonnan)
updated: 2026-12-31
---
# Shoot Anywhere TeleOp

DS "Main TeleOp 2 (lövés bárhonnan)", group Final. A full copy of [[Main TeleOp]] (2026-12-18h) where the automatic shooting and the ball counter's last step are different. Main is untouched: if this doesn't work out, start "Main TeleOp" instead. The autos preselect "Main TeleOp", so after an auto **choose this one by hand** (it continues from the auto's position just like Main).

## What RIGHT TRIGGER does here
1. **In the shooting zone** (at least 85 % of the balls go in): the robot stops where it is, turns to the HIVE, and shoots with the rpm for that place.
2. **Outside the zone**, or too close to a wall / leg / flower to turn: it first drives to the nearest good point (90 %).
3. If the cell's AprilTags should be in the picture from there, it stands still ~0.5 s and corrects the odometry first ([[Auto Shooting]]).
4. **Pushed while feeding:** no driving back. Feeding pauses until the robot is still, aimed and at the right rpm for the NEW place, then it feeds the rest of the 2 s. Only if pushed out of the zone (< 82 %) does it drive back in.
5. **LEFT TRIGGER** = cancel. All other buttons = Main.

The shooter wheel follows the robot's place all match long (at most 800 rpm per second), so it is usually right already when you press RT. DPAD UP (shoot right here, no aiming) also gets this place's rpm. No position = 2450 rpm like Main.

It can't see which cell is up: like in Main, shoot from the side whose cell is up.

![[shooting_zone_rpm.png]]

## Pickup: two + two (2026-12-31b)
1. Ball 1 comes in: `m0` (1st stage) spins on.
2. Ball 2, or more at once: `m3` (2nd stage) pulls once for 0.3 s, two balls go in.
3. `m0` is looked at again, compared with its empty current: nothing or 1 ball there = it spins on; **2 balls there = `m0` stops** (short buzz). 4 balls in all.

Counting starts only after the first shot or a DPAD DOWN flush of 1 s, like in Main ([[Intake]]). If it stops with 3 balls, a pulled ball still leans on `m0`: raise `BallCounter.PULL_S` 0.3 → 0.4 (0.2 was not enough, 0.7 too much on 2026-12-15; Main and the autos use the same number).

## Where the numbers come from
`teamcode/ShotMapData.java` (generated) = the HIVE Shot Planner simulator's map, every 10 cm: rpm, heading, chance. `teamcode/ShotMap.java` works out the places in between, the other three cells (mirror images) and the nearest zone point. Simulator inputs: 75° backspin, Ø96 mm wheel, inertia 1.9 lb·in² (two goBILDA flywheels + the Rhino wheel), exit 24.2 cm high and 16.4 cm behind the center (CAD). **Not measured yet:** wheel slip (assumed none), bounce, grip, drag, spin lift, our real errors.

## Tuning
| Constant | Value | What it does |
|---|---|---|
| `ShotMap.RPM_SCALE` | 1.00 | ALL rpm × this. Balls short everywhere → up (0.02 ≈ 50 rpm), too far → down |
| `ShotMap.AIM_TRIM_DEG` / `AIM_TRIM_FAR_DEG` | 0 / 0 | aim correction, + = more left (C3 + D4 / C4 + D3) |
| `ShotMap.ZONE_CHANCE` | 0.85 | the zone's edge (0.90 = smaller, safer zone; then also raise `TARGET_CHANCE`) |
| `AIM_DEG`, `AIM_RPM` | 1.5, 50 | how exact before feeding starts |
| `PAUSE_DEG`, `PAUSE_SPEED_CM_PER_S`, `PAUSE_RPM_CHANGE` | 3, 20, 60 | what counts as pushed |

**Slip measurement:** robot still, open floor, 2450 rpm (Main, DPAD UP), 5 balls. Distance from the shooter's exit to the FIRST touch of the floor: ~140 cm → 1.00, 129 → 1.05, 118 → 1.107, 99 → 1.234.

Tests: [[Robot Test Checklist]]. Related: [[Auto Shooting]], [[Shooter]], [[Odometry Pods]]
