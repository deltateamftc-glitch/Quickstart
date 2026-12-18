---
tags: [code, tuning]
updated: 2026-12-18
---
# Tuning Constants

The numbers you're most likely to change, all at the **top of `Final/MainTeleOp.java`** unless noted. After changing one: deploy ([[Deploy to the Robot]]) and update `CODE_VERSION`.

## Intake ([[Intake]])
| Constant | Value | What it does |
|---|---|---|
| `INTAKE_POWER` | 0.7 | Pickup power (only `m0`, the 1st stage) |
| `INTAKE_CURRENT_READ_S` | 0.1 | (0.2 until 2026-12-18; a read takes 0.3 ms) How often (s) Main and the autos read `m0`'s current for the ball counter + telemetry (2026-12-15); each read is an extra hub trip, not part of the bulk read |
| `DRIVE_POWER_SEND_STEP` / `SHOOTER_POWER_SEND_STEP` | 0.01 / 0.005 | Main sends a new drive / shooter motor power only when it moved this much (exact 0 and ±1 always); each send is ~2 ms of hub time (2026-12-15f) |
| `TELEMETRY_PERIOD_S` | 0.1 | Main builds and sends the telemetry (DS + Panels) only this often (2026-12-15f) |
| `BALL_COUNT_AT_START` | true | Main: the ball counter is on from START (DPAD RIGHT switches it) |
| `BALL_COUNT_WAITS_FOR_FIRST_SHOT` | true | Main: the counter starts only after the first shot / DPAD DOWN flush (balls left from before; 2026-12-15g) |
| `BALL_COUNT_ON` (MainAuto) | true | the autos' ball counter (4 preloaded assumed, 0 after a shot, pickup ends at 4; 2026-12-15g) |
| `BallCounter.BALL_RISE_AMPS` | 0.15, 0.45, 0.70, 1.15 | (2026-12-18d) `m0`'s current this much above the baseline = 1, 2, 3, 4 balls came in together. Halfway between the 2026-12-15 measurements. Misses balls → smaller, stops at 3 → bigger |
| `BallCounter.PULL_AT_COUNT` / `PULL_S` / `PULL_M3_POWER` | 2 / 0.3 / 1.0 | (2026-12-18h) when this many balls are in, `m3` pulls once, this long, at this power |
| `BallCounter.AFTER_PULL_S` | 0.1 | (2026-12-18h) the balls need this long to lie still after the pull; a rise after that = a new ball. Stops at 3 → bigger |
| `FLUSH_EMPTIES_S` | 1.0 | (2026-12-18h) a DPAD DOWN flush shorter than this keeps the ball count (3 at most), longer = 0 balls |
| `BallCounter.OVERLOAD_S` | 1.0 | (2026-12-18d) the 4-ball current this long with 2+ balls counted = FULL, whatever else |
| `FEED_PULSE_ON_S` / `FEED_PULSE_OFF_S` | 0.3 / 0.1 | (2026-12-18f) while shooting `m3` runs this long, then stops this long, and again; Main and both autos |
| `WheelHold.KP` / `KI` / `KD` | 0.012 / 0.05 / 0.0005 | (2026-12-18g) how hard `m1` holds its place. Swings back and forth → all smaller; about the strongest that stayed calm in the simulation |
| `WheelHold.FULL_GAIN_LOOP_S` | 0.025 | (2026-12-18g) a loop slower than this makes the hold weaker (else it would swing) |
| `WheelHold.LET_GO_DEG` | 360 | (2026-12-18g) turned further than this = stop pushing, only brake until the next shot |
| `BallCounter.CHECK_S` | 0.5 | The current went up: look again this much later, ball or spike? (1.0 until 2026-12-18) |
| `BallCounter.START_SETTLE_S` / `PULL_SETTLE_S` | 0.6 / 0.4 | Wait after `m0` starts / after `m3`'s pull, before measuring the baseline |
| `BallCounter.BASELINE_READINGS` / `BASELINE_SPREAD_AMPS` / `BASELINE_MAX_S` | 3 / 0.10 / 1.0 | Baseline = median of 3 readings within 0.10 A; never calm = taken anyway after 1 s |
| `BallCounter.LOWER_AMPS` / `LOWER_S` | 0.05 / 1.0 | The current stays this much lower this long: the baseline follows it down |
| `M0_SHOOT_POWER` | 0.7 | `m0` (1st stage) power while shooting (team-set 2026-12-07) |
| `M3_SHOOT_POWER` | 1.0 | `m3` (2nd stage) power while shooting (0.7 until 2026-12-11; full power because two balls side by side jammed the intake) |
| `M1_SHOOT_POWER` | 1.0 | `m1` (3rd stage) power while shooting (0.5 until 12-10, 0.7 until 12-11, now full: jams) |
| `M0_DIRECTION` / `M3_DIRECTION` / `M1_DIRECTION` | REVERSE | Flip if a wheel pushes the wrong way (`M3` is a guess) |

## Shooter ([[Shooter]])
| Constant | Value | What it does |
|---|---|---|
| `SHOOTER_RPM` | 2450 | Target wheel speed at START. 2026-12-16, team: better from the new spot (2550 until then, old 60° shooter) |
| `RPM_ADJUST_*` | commented out | The bumper rpm adjustment (+/− 50), commented out 2026-12-07 after 2550 was found. Remove the `//` on the lines marked RPM_ADJUST to use it again |
| `SHOOTER_FULL_POWER` | false | true = plain full power, no speed control |
| `SHOOTER_SPINUP_S` | 1.75 | (3.5 until 2026-12-12) Soft start: 0 → target rpm in this many seconds; the autos use Main's (since 2026-12-07k our own controller; the hub PIDF P 150 / I 5 / D 0 is gone) |
| `SHOOTER_KF` | 1/6000 | Feedforward power per rpm at 12 V (corrected for the battery voltage) |
| `SHOOTER_SOFT_KP` / `SOFT_KI` | 0.0015 / 0.0005 | Gains during the soft start (KP 0.0005 until 2026-12-12; 3x so the wheel keeps up with the 1.75 s ramp). "at speed after X s" in the telemetry: slow = raise KP, overshoot = lower it |
| `SHOOTER_HOLD_KP` / `HOLD_KI` | 0.0015 / 0.001 | Between shots (2026-12-11, first guess): keep ±50 rpm without jerking. Knocks = lower KP; drifts = raise KI |
| `SHOOTER_HARD_KP` / `HARD_KI` | 0.003 / 0.002 | Aggressive gains, ONLY while the balls are fed since 2026-12-11 (100 rpm under → +0.3 power) |
| `SHOOTER_FULL_POWER_BELOW_RPM` | 100 | Aggressive: this much too slow = full power |
| `SHOOTER_I_LIMIT` | 0.3 | The I part never adds / takes more power than this |
| `M2_DIRECTION` | REVERSE | Check it |
| `SHOOTER_GEAR_RATIO` | 1.0 | Wheel turns per motor turn |

## Ball arm ([[Arm Servos sL sR]])
| Constant | Value | What it does |
|---|---|---|
| `ARM_UP` / `ARM_DOWN` | 0.59 / 0.13 (DOWN 0.14 until 2026-12-12d: 1-2° lower for the flower) | The two CROSS positions, in sR numbers (UP = at START). Team-set in Android Studio (found on disk 2026-12-11; were 0.4 / 0.08) |
| `ARM_DOWN_RUNS_INTAKE` / `ARM_DOWN_INTAKE_POWER` | true / 0.7 | Arm DOWN = the intake (`m0`) spins by itself at this power (2026-12-07) |
| `ARM_SL_OFFSET` | 0.14 | sL gets sR + this, so both are in sync (team-set, found on disk 2026-12-11; was 0.03 from Servo Test) |
| `ARM_SL_REVERSED` / `ARM_SR_REVERSED` | true / false | They face each other, so sL turns the other way |

## Camera pitch ([[Camera Servos s2L s2R]])
| Constant | Value | What it does |
|---|---|---|
| `CAMERA_DOWN` / `CAMERA_UP` | 0.06 / 0.38 | **2026-12-16 new mount, first guesses (were 0.0 / 0.27).** The two CIRCLE positions, in s2R numbers (DOWN = at START). UP: 0.4 too far up → 0.24 not far enough → 0.30 (2026-12-07) → 0.27 (2026-12-11, BRIO camera, 0.30 looked too far up). Main + Main Auto |
| `CAMERA_S2L_OFFSET` | 0.03 | s2L gets s2R + this (in sync at s2R 0.10 = s2L 0.13) |
| `CAMERA_S2L_REVERSED` / `CAMERA_S2R_REVERSED` | true / false | They face each other, so s2L turns the other way |

## AprilTag aim ([[AprilTag Aim]])
| Constant | Value | What it does |
|---|---|---|
| `TAG_AIM_GROUP_ON` | all true | Which tag groups count: RED SCORING (30-33), RED AUDIENCE (34-37), BLUE AUDIENCE (38-41), BLUE SCORING (42-45) |
| `TAG_DECIMATION` | 1 | 1 = longest range (small 320x240 picture), 2-3 = faster, shorter range |
| `TAG_LENS_FX` / `_FY` / `_CX` / `_CY` | 290 / 290 / 160 / 120 | Estimated webcam lens numbers for the distance / angle readout. Change them = read the target numbers again |
| `AIM_KP`, `AIM_TOLERANCE_PX`, `AIM_MIN_POWER`, `MAX_AIM_TURN_POWER` | shared | The turning, same numbers as the ball grab (see below) |

## Driving ([[Heading Hold]], [[Point Turning]])
| Constant | Value | What it does |
|---|---|---|
| `HOLD_KP` / `HOLD_KD` | 0.02 / 0.001 | Heading hold strength / drift damping |
| `HOLD_DEADBAND_DEG` | 1 | No angle correction below this |
| `POINT_KP` / `KI` / `KD` | 0.005 / 0.02 / 0.002 | Point turn PID |
| `POINT_STICK_MIN` | 0.5 | How far to push the stick in POINT mode |
| `LOGO_DIRECTION` / `I2C_PORT_DIRECTION` | UP / FORWARD | How the REV [[IMU]] is mounted (Main only uses it if there is no Pinpoint) |

## Ball grab ([[Ball Grab]], [[Ball Detection]]) (only in [[Secondary TeleOp]] since 2026-12-07)
| Constant | Value | What it does |
|---|---|---|
| `BALL_MIN/MAX_Y` | 80 / 255 | Ball color: brightness |
| `BALL_MIN/MAX_CR` | 105 / 145 | Ball color: red-ness |
| `BALL_MIN/MAX_CB` | 0 / 95 | Ball color: blue-ness |
| `BALL_MIN_AREA` / `BALL_MAX_AREA` | 30 / 30000 | Blob size limits (px) |
| `BALL_MIN_CIRCULARITY` | 0.6 | How round a blob must be |
| `SEARCH_TURN_POWER` / `SEARCH_DIRECTION` | 0.25 / +1 | Search spin speed / clockwise |
| `LOCK_CONFIRM_SECONDS` | 0.2 | How long to see a ball before driving |
| `HIT_APPROACH_POWER` | 0.35 | Driving speed toward the ball |
| `HIT_PUSH_POWER` / `HIT_PUSH_SECONDS` | 0.6 / 0.45 | The final push |
| `AIM_KP` | 0.001 | How hard it steers toward the ball |
| `CALIBRATION_RADIUS_PX` | 48 | Ball radius at 30 cm (never measured) |
| `WHITE_BALANCE_STRENGTH` / `MAX_GAIN` | 0.5 / 1.6 | Color fix |

## Odometry: goBILDA Pinpoint (Main TeleOp, since 2026-12-07, see [[Odometry Pods]]; measure them with [[Pinpoint Calibration]])
| Constant | Value | What it does |
|---|---|---|
| `PINPOINT_NAME` | "pinpoint" | DS config name (Expansion Hub, I2C bus 1). Since 2026-12-08 all `PINPOINT_*` in Main are copies of `pedro/Constants.java`: change them THERE |
| `PINPOINT_X_POD_OFFSET_MM` | −56.95 | X (forward) pod is 56.95 mm RIGHT of the turning center (left = +) |
| `PINPOINT_Y_POD_OFFSET_MM` | −80.8 | Y (sideways) pod is 80.8 mm BEHIND the turning center (forward = +) |
| `PINPOINT_TICKS_PER_MM` | 19.89 | goBILDA 4-Bar pods (goBILDA's number, since 2026-12-08; was 51.33). Check with a 100 cm push |
| `PINPOINT_X_DIRECTION` / `PINPOINT_Y_DIRECTION` | FORWARD / **REVERSED** | Flip if X / Y count the wrong way. Y read backwards with FORWARD, so REVERSED since 2026-12-07 |
| `HEADING_FROM_PINPOINT` | true | The driving's heading from the Pinpoint's gyro (2026-12-07). false = the REV [[IMU]] like before |

## Go home (SQUARE, temporary, Main TeleOp; tune with [[Go Home Tuner]])
| Constant | Value | What it does |
|---|---|---|
| `HOME_DRIVE_KP` | 0.03 | Drive power per cm still to go (higher = faster, too high = overshoot) |
| `HOME_DRIVE_KD` | 0.003 | Power taken off per cm/s of speed (brakes, less overshoot) |
| `HOME_DRIVE_KS` | 0.10 | Extra push while not there yet (least power that moves the robot) |
| `HOME_DRIVE_MAX` | 0.6 | Top drive power |
| `HOME_TURN_KP` / `KD` / `KS` / `MAX` | 0.012 / 0.0008 / 0.08 / 0.5 | The same for turning back to the INIT heading (per degree, per deg/s) |
| `HOME_DONE_CM` / `HOME_DONE_DEG` | 1.5 / 1.5 | Arrived when this close, this straight and (almost) standing still |
| `CAMERA_LIVE_VIEW` | false | Camera preview on the Control Hub's HDMI (costs processor time; the DS camera stream is separate) |
| `CameraAutoExposure.PICTURE_ROTATE_180` / `PICTURE_MIRROR` | false / false | **false since 2026-12-16 (new mount).** Turns the camera picture 180° (BRIO mounted upside down, 2026-12-11), before the tag finder and the DS stream |
| `CameraAutoExposure.CLIP_LEVEL` / `MAX_CLIPPED_SHARE` | 235 / 0.75 | Pixels this bright (window, lamp) are left out of the brightness measurement; only if more than 75 % of the picture is that bright does it darken (2026-12-11) |
| `CameraAutoExposure.TARGET_BRIGHTNESS` / `MAX_EXPOSURE_MS` / `PICTURE_GAMMA` | 115 / 25 / 2.0 | Wanted median brightness; longest exposure before gain is used; JPEG curve used to size each step |

## Auto shooting, start positions, field position (Main TeleOp, 2026-12-07j, see [[Auto Shooting]])
| Constant | Value | What it does |
|---|---|---|
| `FAST_SPEED` / `PRECISE_SPEED` / `START_IN_FAST` | 1.0 / 0.5 / true | Stick power in SPEED 2 (RB) / precise (LB); the match starts in SPEED 2 |
| `INTAKE_ON_AT_START` / `CAMERA_UP_AT_START` | true / true | Pickup spins and the camera is UP from START |
| `ARM_DOWN_RUNS_INTAKE` | false | Arm DOWN no longer starts the intake (it spins anyway) |
| `SHOOT_SECONDS` | 2.0 (5.0 until 2026-12-11; autos 4.0) | How long one AUTOMATIC shooting (RT) feeds. DPAD UP has no time limit since 2026-12-11 (on until DPAD UP again) |
| `FLUSH_POWER` | -1.0 | DPAD DOWN held: all three intake stages backwards (2026-12-11) |
| `SHOOTER_NO_SPEED_SECONDS` / `SHOOTER_ENCODER_BACK_SHARE` | 1.0 / 0.3 | Shooter speed must read under 10 % of the goal this long in a row before it switches to plain power; reads 30 % again = speed control back (2026-12-11 fix) |
| `START_NAMES` / `START_X_CM` / `START_Y_CM` / `START_HEADING_DEG` | 4 positions | Start positions (LB / RB at INIT); assume an 18 in robot, **measure ours** |
| `AUTO_POSE_MAX_AGE_S` | 300 | (2026-12-12) Main offers / picks "continue from the auto" only if an auto ended at most this many seconds before INIT |
| `AUTO_POSE_MATCH_CM` / `_DEG` | 30 / 20 | (2026-12-12) after an auto the Pinpoint is kept without a reset; farther off than this from the auto's last pose = reset to that pose instead |
| `SHOOT_AIM_TRIM_DEG` | −3 | (2026-12-12; 5 was too much) added to the AUDIENCE-cell spot (red C3, blue D4) heading; minus = the robot faces more RIGHT. `MainAuto` uses Main's value |
| `SHOOT_AIM_TRIM_FAR_DEG` | +1 | (2026-12-12d) the FAR-cell spot (red C4, blue D3), a mirror image of the audience spot: the −3 turned it the wrong way (team: almost nothing went in, 3-5° more LEFT). +1 = 4° left of before; full mirror = +3. Plus = more LEFT. `aimTrimDeg(spot)` picks the trim |
| `START_DEFAULT_INDEX` | 2 | PIROS POZ 1 shown first |
| `RED_DRIVER_FORWARD_DEG` / `BLUE_DRIVER_FORWARD_DEG` | 0 / 180 | "Away from the driver" on the field per alliance |
| `SPOT_X_CM` / `SPOT_Y_CM` / `SPOT_AIM_DEG` | 4 spots | **Since 2026-12-16 (new 75° shooter; was 60°; the team drew the spot): red near = (102, 74) / 58° (moved by the team in 12-16f; first the tile corner B1/C1/B2/C2 (121.9, 61) / 72°), red far = its mirror image (102, 291.8) / −58°; blue = red turned 180° (worked out in code from `RED_NEAR_*`, so red and blue can not differ). `SHOOTER_RPM` 2450 (was 2550). The −3° trim is still from the old shooter. On the way to a spot the robot goes around the HIVE legs (`teamcode/HiveRoute.java`, lane at X 72 cm); it does not know other robots.** Before: Shooting spots (one per HIVE cell); red audience **(65, 68) / 45°** (the first spot; team chose it again on 2026-12-11 after trying (57, 81) / 38° and (37, 60) / 34°), the others point / mirror images: **measure** |
| `SHOOTER_DIRECTION_DEG` | 0 | Which side the balls leave (0 = front / intake side, 180 = back): **check** |
| `SHOOT_ARRIVE_CM` / `SHOOT_ARRIVE_DEG` | 2.0 / 1.5 | At the spot when this close / straight and still |
| `PUSHED_CM` / `PUSHED_DEG` | 5.0 / 3.0 | Pushed this far while feeding = pause and drive back |
| `SHOOT_DRIVE_TIMEOUT_S` / `SHOOT_RECOVER_TIMEOUT_S` / `SHOOTER_SPEED_WAIT_S` | 5 / 4 / 1 | Give-up times; max wait for AT SPEED |
| `TagPositionFix.RED_NEAR_TAG_X_CM` / `_Y_CM`, `CAMERA_PITCH_UP_DEG`, `TAG_LENS_FX`, `CAMERA_AXIS_FORWARD_CM` / `LENS_FROM_AXIS_CM` / `CAMERA_LEFT_CM` | 149.4 / 136.4, 58.5, 380, 20.37 / 3.0 / −0.86 | Last three from the CAD (2026-12-16), the rest: AprilTag odometry correction (2026-12-16): fill in from [[Camera Calibration]]. NaN = correction off. |
| *(AprilTag position fix constants: `TAG_FIELD_X/Y_CM`, `START_SIGMA_CM`, `ODO_VARIANCE_PER_CM`, `VISION_*`)* | removed | Removed from Main on 2026-12-08 with the camera position fix; see `teamcode/FieldLocalizer.java` (kept, unused) |
| `CAMERA_PITCH_UP_DEG` / `CAMERA_FORWARD_CM` / `CAMERA_LEFT_CM` / `CAMERA_YAW_DEG` | 30 / 0 / 0 / 0 | Camera tilt at UP and place on the robot: **measure** |
| `RUNAWAY_CM` | 30 | Auto shooting / go home stop if the robot gets this much farther from the target than it has been (2026-12-08; the power ramp `PowerRamp` was removed that day) |
| `pedro/Constants`: `X_POD_OFFSET_MM` / `Y_POD_OFFSET_MM` / `TICKS_PER_MM` / directions | −56.95 / −80.8 / 19.89 / X FORWARD, Y REVERSED | ALL Pinpoint settings since 2026-12-08 (Main's `PINPOINT_*` are copies) |
| `PinpointReset.STILL_COUNTS` | 20 (about 1 mm) | Pods moved more than this during the gyro calibration = redo it |
| `PedroOdometry.DRIFT_WARN_DEG_PER_S` / `FIELD_VIEW_ROTATED_180` | 0.3 / false | Heading creep warning; turns only the Panels picture |

## Old odometry (in `experimental/OdometryTest.java`, see [[Odometry Test]]; pods no longer on the hubs since 2026-12-07)
| Constant | Value | What it does |
|---|---|---|
| `FORWARD_TICKS_PER_CM` / `SIDEWAYS_TICKS_PER_CM` | ≈513 | Measure with a 100 cm push |
| `FORWARD_POD_REVERSED` / `SIDEWAYS_POD_REVERSED` | false | Flip if X / Y count the wrong way |
| `FORWARD_POD_LEFT_CM` / `SIDEWAYS_POD_FORWARD_CM` | 8.5 / −16 | Where the pods sit |

## Flower (Main Auto "Auto kamerával", 2026-12-12b, see [[Main Auto]])
| Name | Value | What it does |
|---|---|---|
| `FLOWER_GAP_CM` | −10 | (team: 30 → 5 → 0, then −10 on 2026-12-12d: minus = it presses against the flower until the approach time is up, wheels may slip) gap between the arm's tip and the flower when the robot stops. **Start safe, lower it step by step** (a hard push can break the flower) |
| `ARM_REACH_CM` | 10 | how far the arm reaches ahead of the robot's front (team; 20 until 2026-12-12c: stopped ~10 cm too far) |
| `ROBOT_FRONT_CM` | 22.9 | robot center → front edge (18 in robot guess). Measure |
| `FLOWER_FRONT_FROM_WALL_CM` | 15 | how far the flower sticks out of the wall (guess). Measure |
| `FLOWER_X_CM` / `FLOWER_Y_CM` / `FLOWER_FACE_DEG` | 4 flowers | where each flower touches the wall, and the heading that faces it |
| `FLOWER_TIMEOUT_S` | 5 | give up driving to the line-up point after this long |
| `FLOWER_LINEUP_EXTRA_CM` | 25 | (2026-12-12c) line-up point: this much farther out than the final point, facing the flower |
| `FLOWER_APPROACH_POWER` | 0.25 | (2026-12-12c) the slow last bit toward the flower |
| `FLOWER_APPROACH_TIMEOUT_S` | 3 | (2026-12-12c) slow approach + pressing (pollen rolls in): time up = go on (no error) |
| `FLOWER_BACK_OUT_POWER` | 0.4 | (2026-12-12d) back straight out of the flower to the line-up point, arm still DOWN |
| `PARK_LATEST_START_CAMERA_S` | 25 | (2026-12-12d) "Auto kamerával": if still busy at this auto time, skip the rest (back out of the flower first) and park |
