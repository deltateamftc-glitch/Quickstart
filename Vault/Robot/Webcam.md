---
tags: [robot, hardware, sensor, vision]
updated: 2026-12-10
---
# Webcam

- Config name **`Webcam 1`**, plugged into the Control Hub's **USB 3.0** port.
- **320×240 in MJPEG.** This webcam has no 320×240 in the default YUY2 format, and asking for it crashes at INIT (see [[Lessons Learned]]).
- To see the picture: on the DS, **⋮ → Camera Stream**, only during INIT.
- This season's game pieces are **lime-yellow balls**.

Used by: [[Ball Detection]] → [[Ball Grab]] (Main), [[Ball Detect TeleOp]].

- **Since 2026-12-01** the camera can pitch up and down on two servos: [[Camera Servos s2L s2R]].

- **AprilTags (2026-12-02):** with the camera UP, Main also runs an AprilTag finder (BioBuzz tags 30-45) for the [[AprilTag Aim]]. The stream then shows an outline + number on each tag.

## Own auto exposure + white balance (2026-12-10)
**Problem:** with the camera UP in our room (ceiling lamps, white walls, windows in view) the webcam's own automatic made the picture **very dark** and **blue**. The AprilTags were too dark to be found, so [[Main Auto]]'s tip check always said "tipped". The webcam also **remembers** a manual setting from an earlier OpMode until it is unplugged.

**Fix:** `teamcode/CameraAutoExposure.java`, used by [[Main TeleOp]] and [[Main Auto]]. It switches the camera to manual and corrects it by itself, all the time, so it works **in any light** (no hand-set numbers):
- **Brightness:** the **median** brightness of the picture (half the pixels darker, half brighter: a few lamps or windows can't pull it, unlike the camera's average) is steered to 115 / 255 (`TARGET_BRIGHTNESS`). Darker = longer exposure first (up to 25 ms, `MAX_EXPOSURE_MS`, longer would blur while the robot moves), then more gain. Brighter = less gain first, then shorter exposure.
- **White balance:** only **grayish** pixels are measured (floor, walls, metal; the red / blue HIVE and the yellow balls are left out). Gray must have equal blue and red: too blue = the camera's kelvin goes up, too red / yellow = down.
- Small steps (at most ×1.8, at most 400 K), and each step is measured on a NEW picture first, so it doesn't swing. It starts at INIT, so the picture is good by START.
- Telemetry **"camera"**: brightness (target), exposure ms, gain, WB kelvin, blue / red.
- At the end of the OpMode the camera gets its own automatic back (for OpModes without this class).
- [[Secondary TeleOp]] and [[Ball Detect TeleOp]] don't use it yet (they still have the software color fix only).
