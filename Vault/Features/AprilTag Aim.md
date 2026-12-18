---
tags: [feature, vision, untested]
updated: 2026-12-07
---
# AprilTag Aim

In: [[Main TeleOp]] (new 2026-12-02, untested). Tilt the camera **UP** with CIRCLE, then press **HOME (PS)**: the robot **turns** until the BioBuzz AprilTags are in the middle of the picture. It **never drives toward them**: the left stick still drives (field-centric) while it aims.

HOME does two different things, depending on the [[Camera Servos s2L s2R|camera]]:

| Camera | HOME = |
|---|---|
| DOWN | nothing in [[Main TeleOp]] since 2026-12-07 ([[Ball Grab]] only in [[Secondary TeleOp]]) |
| UP | **AprilTag aim** (only turns toward the tags) |

## The BioBuzz tags
The SDK (12.0.0, `AprilTagGameDatabase.getBioBuzzTagLibrary()`) knows four groups ("clusters") of 4 tags (3.25 in each):

| Tag numbers | Group |
|---|---|
| 30-33 | RED SCORING (the red basket) |
| 34-37 | RED AUDIENCE |
| 38-41 | BLUE AUDIENCE |
| 42-45 | BLUE SCORING |

> [!warning] Found 2026-12-07
> The SDK reports these tags **only as whole groups** (`AprilTagClusterDetection`), never as single tags. The first version (12-02) only looked at single tags, so it could never have seen them. Now it uses the groups.

`TAG_AIM_GROUP_ON` picks which groups the robot may aim at (all four now). If several groups are in view, it aims at the closest one, at the middle of the whole group.

## Tag readout (since 2026-12-07): finding the best shooting spot
With the camera UP the telemetry shows one line per group in view, e.g.
`RED SCORING (50% of its tags): distance 182.4 cm, bearing -3.1 deg, tag yaw 14.2 deg (sideways 9.8, ahead 182.1 cm)`

| Number | Means |
|---|---|
| distance | camera → middle of the group, along the floor (cm) |
| bearing | how far the group is from straight ahead; **+ = to the LEFT**, 0 = dead ahead |
| tag yaw | how much the robot looks at the group from the side; 0 = straight in front of it |
| sideways / ahead | the same position as x (+ = right) / y (ahead), in cm |

**Plan:** put the robot on the spot where it shoots best, write down distance / bearing / tag yaw, and give them to Claude. The robot can then drive / turn until it reads the same numbers.

> [!note] Lens numbers are estimates
> There is no measured lens calibration for our webcam at 320x240, so `TAG_LENS_FX/FY` (380 since 2026-12-16, worked out from the team's "Kamera kalibráció"; was 290) are estimates. Distances may be off by some %, but always the same way, so the target numbers still work. **If `TAG_LENS_*` changes, read the target numbers again.**

## How the aim behaves
- Group in view: turns with the same aim settings as the ball grab (`AIM_KP`, `AIM_TOLERANCE_PX` 10 px, `AIM_MIN_POWER`, `MAX_AIM_TURN_POWER`).
- No group in view: doesn't turn by itself ([[Heading Hold]] keeps it still) and waits. It does **not** search.
- Stops on: HOME again, turning with the right stick, moving the camera (CIRCLE) or SQUARE (go home).
- The tag finder only runs while the camera is UP (saves processing). The camera stream shows an outline + number on each tag found.
- Camera UP = `CAMERA_UP` 0.30 (since 12-07; 0.4 was too far up, 0.24 not far enough).

## Tuning
- Finds no tags far away: `TAG_DECIMATION` is already 1 (best range). The picture is only 320x240, so the range is limited.
- Swings past the tag: lower `AIM_KP` (this also changes the [[Ball Grab]]).

Related: [[Webcam]], [[Tuning Constants]], [[Robot Test Checklist]]
