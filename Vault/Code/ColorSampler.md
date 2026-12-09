---
tags: [code, helper, vision]
file: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ColorSampler.java
---
# ColorSampler

File: `ColorSampler.java`. The **color probe** used in [[Main TeleOp]].

- Draws a **white 16×16 box** in the middle of the camera stream.
- Averages the color inside it and converts it to **Y / Cr / Cb** (the same color space the ball range uses).
- Telemetry **"color in the white box"** shows those numbers and says **BALL COLOR** if they're inside the ball range.
- Works live during INIT.

## How to use it to tune the ball color
1. INIT Main TeleOp. On the DS: **⋮ → Camera Stream**.
2. Hold a ball so it fills the white box.
3. Read Y / Cr / Cb from the telemetry. Try a few spots and lighting.
4. Set `BALL_MIN/MAX_Y/CR/CB` so all your readings are inside (with a little margin). See [[Ball Detection]].
