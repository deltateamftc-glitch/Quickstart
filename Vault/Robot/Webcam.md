---
tags: [robot, hardware, sensor, vision]
---
# Webcam

- Config name **`Webcam 1`**, plugged into the Control Hub's **USB 3.0** port.
- **320×240 in MJPEG.** This webcam has no 320×240 in the default YUY2 format, and asking for it crashes at INIT (see [[Lessons Learned]]).
- To see the picture: on the DS, **⋮ → Camera Stream**, only during INIT.
- This season's game pieces are **lime-yellow balls**.

Used by: [[Ball Detection]] → [[Ball Grab]] (Main), [[Ball Detect TeleOp]].

- **Since 2026-12-01** the camera can pitch up and down on two servos: [[Camera Servos s2L s2R]].

- **AprilTags (2026-12-02):** with the camera UP, Main also runs an AprilTag finder (BioBuzz tags 30-45) for the [[AprilTag Aim]]. The stream then shows an outline + number on each tag.
