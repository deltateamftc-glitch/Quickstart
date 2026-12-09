---
tags: [code, helper, vision]
file: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/WhiteBalanceProcessor.java
---
# WhiteBalanceProcessor

File: `WhiteBalanceProcessor.java`. A camera `VisionProcessor` that **fixes tinted light** in software, so ball colors still match.

## Idea: "gray world"
On average a picture should be gray. If it's too yellow, boost blue a bit (and the other way around). The correction changes slowly (`SMOOTHING` 0.2 per frame) so it doesn't flicker.

## Options
| Option | Ball Detect (default) | Main |
|---|---|---|
| Only measure grayish pixels (`setIgnoreColorfulPixels`) | off | **on**, so the yellow balls don't pull the average |
| Strength (`setStrength`) | 1 (full) | **0.5** (`WHITE_BALANCE_STRENGTH`) |
| Max boost (`setMaxGain`) | 3 | **1.6** (`WHITE_BALANCE_MAX_GAIN`) |

Main is gentler because the full correction turned our yellow-lit room **blue** and the balls weren't found anymore (2026-11-11, see [[Lessons Learned]]).

It must be the **first** processor added to the camera, because it changes the picture in place for the others. See [[Ball Detection]].
