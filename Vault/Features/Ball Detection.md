---
tags: [feature, vision]
---
# Ball Detection

How the [[Webcam]] picture becomes "there's a ball, there". Used by [[Ball Grab]] in Main and by [[Ball Detect TeleOp]].

## Pipeline (Main)
The picture goes through three processors, **in this order** (order matters, each changes the picture for the next):

```mermaid
flowchart LR
    C[Webcam<br/>320×240 MJPEG] --> WB[WhiteBalanceProcessor<br/>color fix]
    WB --> CS[ColorSampler<br/>white box probe]
    CS --> BL[ColorBlobLocator<br/>finds yellow blobs]
    BL --> F[Filters + groups] --> T[Target]
```

1. **[[WhiteBalanceProcessor]]**: corrects yellow-tinted room light (gentle in Main: half strength, max gain 1.6, only measured on grayish pixels).
2. **[[ColorSampler]]**: the white box in the middle; telemetry shows the color inside it.
3. **Blob locator** (SDK `ColorBlobLocatorProcessor`): finds areas with the ball color.

## The ball color (YCrCb)
This season's balls are **lime / greenish-yellow**. The SDK's built-in `YELLOW` matched the gray floor and missed the ball, so Main uses its own range:

| | min | max |
|---|---|---|
| Y (brightness) | 80 | 255 |
| Cr (red-ness) | 105 | 145 |
| Cb (blue-ness) | 0 | 95 |

These are estimates from a photo of the DS screen. **To tune:** INIT Main, open Camera Stream, put a ball in the white box, read "color in the white box" in telemetry, and widen the range around it.

## Filters
- Size: `BALL_MIN_AREA` 30 to `BALL_MAX_AREA` 30000 px (bigger = a wall or the floor).
- Roundness: circularity ≥ 0.6. (Known limit: balls touching each other can merge into one non-round blob and get thrown away.)
- Biggest blob = closest.

## Distance estimate
`distance = 30 cm × 48 px / radius`. The 48 (`CALIBRATION_RADIUS_PX`) was **never measured**. To calibrate: put a ball exactly 30 cm from the lens and read its radius.

Related: [[Tuning Constants]], [[Lessons Learned]]
