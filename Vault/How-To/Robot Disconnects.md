---
tags: [howto, troubleshooting, odometry]
updated: 2026-12-08
---
# Robot Disconnects

**Problem (since 2026-12-07):** the robot sometimes "crashes" or disconnects. It started when the goBILDA Pinpoint ([[Odometry Pods]]) was added; all cables look fine. Cause not found yet.

> [!danger] Found on 2026-12-08 (evening): THE WEBCAM USB PORT RESETS THE WI-FI
> robotControllerLog: at 16:54:06, 17:02:43 and 17:08:55 the webcam (USB 7531:261) and the Control Hub's own USB Wi-Fi chip (Realtek 0bda:c820) were DETACHED and re-attached at the same moment, and 1-3 s later the Driver Station connection dropped (DISCONNECTED / "Peer connection lost"). The OpMode only stops when the SDK notices the lost peer (about 2 s at 17:08), and until then the robot keeps the LAST gamepad command, so it drives on in the same direction. This is the known Control Hub problem: **static electricity (ESD) on the USB 2.0 port reaches the Wi-Fi chip**. The FTC docs say to plug the webcam into the **USB 3.0 (blue) port**. Our odometry pods dragging on the foam tiles (since 2026-12-07) make more static, which fits "disconnects since the Pinpoint".
> **Do:** (1) webcam into the USB 3.0 port, (2) a REV Resistive Grounding Strap (frame → XT30 on the hub), (3) the robot Wi-Fi is on 2.4 GHz channel 6, shared with the school networks (eduroam / Oktatas, 25-50 % busy on 1 / 6 / 11): a 5 GHz channel helps the link (Driver Hub and Control Hub both support it).
> At 17:15:01 the link dropped again with no USB event (radio link only), and the Driver Hub left the robot Wi-Fi at 17:15:12 and did not rejoin by itself: on the Driver Hub check Settings → Wi-Fi, it must be on `34097-RC`.

> [!important] Found on 2026-12-08: the robot app crash-looped every minute
> With adb, logcat showed `FATAL EXCEPTION: OpModeThread ... ClassNotFoundException: Invalid name: org/firstinspires/ftc/teamcode/MySensorBNO055IMU$1` about every 60 s, and the app restarted each time. Cause: two **old OnBot Java build jars** (June 2026) in `/sdcard/FIRST/java/build/jars/`. The class scanner used by Pedro's tuning and Panels (Sloth / Sinister) crashes on them. Fix: the whole `/sdcard/FIRST/java` was backed up to `C:\Users\USER\StudioProjects\robot_backup_2026-12-08_onbotjava`, AND THE TWO JAR FOLDERS WERE MOVED TO `/SDCARD/FIRST/ONBOTJAVA_JARS_DISABLED_2026-12-08/` (SOURCES KEPT). AFTERWARDS: NO CRASH. THIS MAY HAVE BEEN (PART OF) THE DISCONNECTS. **DON'T BUILD IN ONBOT JAVA ON THIS ROBOT** (IT WOULD MAKE A NEW JAR). TO CHECK FOR IT AGAIN: ASK CLAUDE TO "CHECK THE ROBOT LOGCAT FOR FATAL EXCEPTION".

## 1. Next time it happens: write down exactly what the Driver Station says
Different messages mean very different problems:

| DS shows | Usually means |
|---|---|
| Red text with an error, the OpMode stopped | The code crashed: send the text to Claude |
| "Expansion Hub not responding" / a hub missing | The Expansion Hub lost power or its RS485 link, or it reset (static shock, loose XT30 / power / RS485 cable) |
| "No robot connected" / Wi-Fi lost, the Control Hub reboots | Control Hub lost power or rebooted (battery cable, main power switch, static shock) |
| The robot stops, but the DS looks normal | Often a brief power drop (brownout) |

## 2. Save the robot's log right away (before restarting anything)
1. Join the robot's Wi-Fi on the laptop and double-click **Connect robot** on the desktop.
2. Ask Claude to "pull the robot log": it runs `adb pull /sdcard/robotControllerLog.txt` and reads it. The log shows what happened in the seconds before the disconnect.

## 3. Things to check / try
- **Static electricity (ESD):** odometry pods drag on the foam tiles and can build up a static charge, which can reset a hub. Fit a **REV Resistive Grounding Strap** (frame → the hub's XT30 power port), as the game manual allows.
- **Move the Pinpoint to a Control Hub I2C port** (any free bus, e.g. I2C bus 1, then change the DS config: Control Hub → I2C Bus 1 → "goBILDA® Pinpoint Odometry Computer", name `pinpoint`). Then the Pinpoint no longer talks through the Expansion Hub and its RS485 cable. Its reads also get faster (Expansion Hub I2C goes through RS485 every loop).
- **Route the Pinpoint's I2C cable and the pod cables away from motor wires**, and keep them short.
- **Watch the telemetry:** "odometry bad reads" counts garbled Pinpoint reads. If it climbs a lot, the I2C cable / connector is suspicious. "fw v…" = the Pinpoint's firmware version.
- Battery: fully charged, tight connector, main switch firmly on.

Related: [[Robot Configuration]], [[Lessons Learned]]
