---
tags: [robot, hardware, sensor, vision]
updated: 2026-12-16
---
# Webcam

- **Since 2026-12-11: Logitech BRIO 105** (USB id `046d:094b`, serial 2542ZB410X08). Its exposure CAN be set, see "BRIO 105" at the bottom. The old no-name webcam (sections below) could not.
- Config name **`Webcam 1`**, plugged into the Control Hub's **USB 3.0** port. **A new camera needs a DS config rescan:** the config ties "Webcam 1" to the camera's USB id / serial, so after swapping cameras: ⋮ → Configure Robot → Edit → Scan → name the new webcam `Webcam 1` (delete the old one) → Save.
- **320×240 in MJPEG.** The old webcam had no 320×240 in the default YUY2 format, and asking for it crashed at INIT (see [[Lessons Learned]]). The BRIO has 320×240 in both.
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

## Camera not found / Wi-Fi freezes (2026-12-10)
Read from the Control Hub's kernel log (`adb shell dmesg`):
- Our webcam reports itself as **"LSK Meeting Eye for Business & Home"**, USB id `1d6b:0105` (that vendor id belongs to the Linux Foundation, so it's a no-name camera; it also offers an H.265 format the hub doesn't know).
- **USB 3.0 port lock-up:** at 12:17 that day, while an OpMode stopped the camera, the hub's USB 3.0 controller (xHCI) stopped answering ("Timeout while waiting for a slot", "device not accepting address"). After that **no camera is found on that port until the robot is switched fully OFF and ON** with the main switch. Replugging the camera or the DS "Restart Robot" do NOT help (they don't cut the power). That's why it seemed random.
- **USB 2.0 port = Wi-Fi trouble:** inside the Control Hub the USB 2.0 port sits on the same internal hub as the **Wi-Fi chip** (Realtek 802.11ac). A camera there takes its bandwidth / power and the Wi-Fi freezes. **Always use the USB 3.0 (blue) port.**
- [[Main TeleOp]] and [[Main Auto]] show **"!! CAMERA NOT WORKING ..."** at the top of the telemetry when the camera doesn't stream 6 s after INIT, or stops sending pictures for 2 s, with the fix (main switch off 10 s, on).
- Don't deploy code while an OpMode has the camera open (the app is killed mid-stream).
- If it keeps happening after power cycles: try another cable, and consider a well-known webcam (e.g. Logitech C270 / C920).

## Our webcam can't set its exposure (2026-12-10, later)
The robot log (the SDK writes every camera setting call into it) showed: for our webcam **every exposure mode is "not supported" and `isExposureSupported` is false**. White balance (2400-7100 K) and gain (0-15) do work. So the exposure part above never ran: the camera's own automatic always decides, and a lamp / window in view still darkened the whole picture.

**Fix (works with any camera):** a **software brightness curve** ("gamma") on every picture, before the AprilTag finder and the DS Camera Stream get it. It moves the picture's median brightness to 115: dark parts are lifted a lot, bright parts (lamp, window) only a little, so they don't become one white blob. It follows the light smoothly from picture to picture.
- Telemetry "camera": `brightness from camera X -> after our curve Y (target 115, gamma G)`. Gamma < 1 = brightening (0.3 = the most), 1 = no change.
- Limit: lifting a very dark picture lifts its noise too. A webcam that allows exposure control (e.g. **Logitech C270 / C920**) gives a cleaner, sharper picture; `CameraAutoExposure` then uses its exposure by itself, nothing to change in the code.
- For debugging: every 2 s the status goes to the robot log (`adb logcat`, tag `CameraAutoExposure`).

## What our webcam can really do (USB descriptor, read from the robot 2026-12-10)
`adb exec-out cat /sys/bus/usb/devices/1-1/descriptors`, the UVC "Camera Terminal" and "Processing Unit" control bits:
- **Camera part:** only zoom and pan / tilt. **No exposure time and no auto-exposure mode at all**: the camera simply doesn't offer them, so no code (ours or the SDK's) can set its exposure.
- **Picture processing part:** brightness, contrast, hue, saturation, sharpness, gamma, white balance (+ auto), backlight compensation, gain, power line frequency. The FTC SDK only gives us **white balance and gain** of these (no brightness / gamma / backlight compensation).
- Two vendor "extension units" (secret, maker-specific commands).

**Software brightness curve switched OFF (2026-12-10d):** on this camera's very dark pictures it only lifted noise and turned the dark parts RED (there is almost no detail left in them after the camera's exposure and the JPEG compression). The white balance control stays (it works).

**Rewriting the camera's firmware?** Not realistic: no-name maker, unknown chip, no firmware or tools, a mistake can kill the camera for good, and the exposure is done inside the chip anyway. Changing a COTS camera's firmware may also be a rules question.

**The real fix: a webcam whose exposure can be set**, e.g. **Logitech C270** (the usual FTC camera; the SDK's own AprilTag exposure example is written for it) or C920. `CameraAutoExposure` then controls its exposure + gain by itself (nothing to change in the code). With it, a short exposure (a few ms) + more gain gives sharp AprilTags even while the robot moves.

## BRIO 105: exposure works (2026-12-11)
The team bought a **Logitech BRIO 105** because the old webcam's exposure could not be set (only gain, which made noise).
- **USB descriptor** (read from the robot): the camera part offers **auto-exposure mode, auto-exposure priority and exposure time**; the processing part has brightness, contrast, saturation, sharpness, white balance (+ auto), backlight compensation, gain, power line frequency. 320×240 in MJPEG and YUY2.
- **SDK (robot log, tag `CameraAutoExposure`, "camera can do" line at the start):** exposure supported, modes **Manual** and **AperturePriority** (= its own auto), exposure **0.5-250 ms**, gain **0-255**. In the first test our control moved it by itself from 8.3 ms to 25 ms, brightness held at 115. Team: "the exposure correction is good".
- **Windows and lamps:** `CameraAutoExposure` now leaves blown-out pixels (brighter than `CLIP_LEVEL` 235) out of the median. A window / lamp may turn white; the exposure is set for the rest (field, AprilTags). Only when more than 75 % of the picture is white (`MAX_CLIPPED_SHARE`) does it darken. Telemetry "camera": `brightness 115 (target 115), 20% white (ignored), exposure .. ms, gain .., WB .. K`.
- Each step now also accounts for the JPEG brightness curve (`PICTURE_GAMMA` 2: twice the light ≈ 1.4× the brightness number), so it reaches the target in fewer steps.
- White balance: unchanged.
- **The picture was upside down** (the camera is mounted the other way round): `PICTURE_ROTATE_180` = true turns every picture 180° before the AprilTag finder and the DS Camera Stream. If it is then right side up but mirrored (text backwards): `PICTURE_ROTATE_180` false, `PICTURE_MIRROR` true.
- **Still to do:** the lens is different, so `TAG_LENS_FX/FY` (290, an estimate for the old camera) is probably wrong → AprilTag **distances** are off (the aim left / right is not affected much). Measure: a tag group at a known distance, compare.

## New mount (2026-12-16)
**New camera mount since 2026-12-16** (looks lower, camera the other way up): `CAMERA_DOWN` 0.06 (first guess, was 0), `CAMERA_UP` 0.41 (set at the shooting spot 2026-12-16, about 58.5° up; was 0.27), `PICTURE_ROTATE_180` false (was true). Check the Camera Stream, then run [[Camera Calibration]].

**Lens position (team's CAD, mount v21 = v22, 2026-12-16):** level, 23.37 cm in front of the turning center, 0.86 cm to the RIGHT, 30.9 cm above the floor; tilt axis 3.0 cm behind the lens, so `TagPositionFix` works out forward = 20.37 + 3.0 × cos(tilt) (`CAMERA_AXIS_FORWARD_CM`, `LENS_FROM_AXIS_CM`, `CAMERA_LEFT_CM` −0.86). If the camera ever sits upside down again (`PICTURE_ROTATE_180` true), the lens is ~1.2 cm to the LEFT instead.
