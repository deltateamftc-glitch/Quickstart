@echo off
rem Run this BEFORE the laptop leaves the robot Wi-Fi (e.g. to switch to a network with internet).
rem It closes the adb connection to the Control Hub properly, so the robot's adb program is not left
rem waiting on a laptop that simply vanished. (Test, 2026-12-15: does this stop the "offline until power cycle" problem?)
cd /d "%LOCALAPPDATA%\Android\Sdk\platform-tools"
adb disconnect 192.168.43.1:5555
adb devices
echo.
echo Now you can switch Wi-Fi.
pause
