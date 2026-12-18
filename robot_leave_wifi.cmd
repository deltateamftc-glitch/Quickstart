@echo off
rem Desktop shortcut "Robot Wi-Fi elhagyasa": use it INSTEAD of the Wi-Fi menu when leaving the robot Wi-Fi.
rem 1) closes the adb connection properly (a laptop that just vanished left the robot's adb "offline"
rem    until a power cycle, 2026-12-15), 2) opens the Windows Wi-Fi list so you pick the other network.
rem Windows has no "before disconnect" event, so this cannot run by itself.
chcp 65001 > nul
"%LOCALAPPDATA%\Android\Sdk\platform-tools\adb.exe" disconnect 192.168.43.1:5555
start "" ms-availablenetworks:
echo.
echo  Az adb kapcsolat lezarva. Most valaszd ki a masik Wi-Fi-t a listaban.
ping -n 4 127.0.0.1 > nul
