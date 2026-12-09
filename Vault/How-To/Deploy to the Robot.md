---
tags: [how-to]
---
# Deploy to the Robot

How to get new code onto the Control Hub.

## 1. Connect to the robot
**With a USB cable:** plug the Control Hub into the computer. Done.

**Over Wi-Fi:**
1. Join the robot's Wi-Fi network on the computer.
2. Double-click **"Connect robot"** on the desktop (or `connect_robot.cmd` in the Quickstart folder).
3. It should say `connected to 192.168.43.1:5555`.

## 2. Deploy
1. In Android Studio, top toolbar: the run configuration dropdown must say **TeamCode**.
2. The device dropdown next to it must say **REV Robotics Control Hub v1.0**.
3. Click **Run ▶** (green triangle). Wait for "Install successfully finished" at the bottom.
4. On the Driver Station, pick the OpMode, press **INIT**, then **▶ START**.

> [!tip] Is the new code really on?
> [[Main TeleOp]] shows `CODE_VERSION` at the top of the telemetry. If it shows the old text, the deploy didn't happen.

## Problems
- **Run button grey:** Gradle sync is probably still running (bottom bar). Wait.
- **No "FtcRobotController" run configuration:** correct, there isn't one this season. Use **TeamCode** ([[Lessons Learned]]).
- **INIT fails with "unable to find a hardware device":** a name is missing in the DS config ([[Robot Configuration]]).

## Compile check without the robot (for Claude)
Git Bash, about 1 minute, exit 0 = OK:
```
JAVA_HOME="/c/Program Files/Android/Android Studio/jbr" ./gradlew --offline -q :TeamCode:compileDebugJavaWithJavac
```

Related: [[Branches and GitHub]]
