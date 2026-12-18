@echo off
rem Runs AUTOMATICALLY on the team laptop when it joins the robot Wi-Fi (34097-RC):
rem Windows scheduled task "Connect robot (auto)" (trigger: WLAN-AutoConfig event 8001 with that SSID).
rem Waits until the Control Hub answers, then connects adb so Android Studio sees the robot.
rem Every run is logged to %USERPROFILE%\robot_autoconnect_log.txt.
chcp 65001 > nul
title Robot adb csatlakozas
setlocal
set ADB=%LOCALAPPDATA%\Android\Sdk\platform-tools\adb.exe
set LOG=%USERPROFILE%\robot_autoconnect_log.txt
set ROBOT=192.168.43.1:5555
echo Robot Wi-Fi: varok, amig a robot valaszol...

rem Wait up to ~30 s for the robot (DHCP can take a few seconds after joining).
set /a TRIES=0
:wait
ping -n 1 -w 1000 192.168.43.1 | find "TTL=" > nul
if not errorlevel 1 goto up
set /a TRIES+=1
if %TRIES% geq 30 goto noping
ping -n 2 127.0.0.1 > nul
goto wait

:up
rem Drop a stale (offline) entry first, then connect.
"%ADB%" disconnect %ROBOT% > nul 2>&1
"%ADB%" connect %ROBOT%
ping -n 3 127.0.0.1 > nul
"%ADB%" devices | findstr /r /c:"^192\.168\.43\.1:5555[ 	]*device" > nul
if errorlevel 1 goto bad
echo %DATE% %TIME% OK, connected>> "%LOG%"
echo.
echo  KESZ: az Android Studio latja a robotot.
echo  Mielott elhagyod a robot Wi-Fi-t: asztal, "Robot Wi-Fi elhagyasa".
ping -n 6 127.0.0.1 > nul
exit /b 0

:bad
"%ADB%" devices
echo %DATE% %TIME% FAILED: adb not "device" (offline?)>> "%LOG%"
echo.
echo  !! A robot adb kapcsolata nem jott letre (offline).
echo  Ne inditsd ujra a robotot: zard be az Android Studiot, futtasd a
echo  robot_diag.cmd-t (Quickstart mappa), es kuldd el Claude-nak, amit kiir.
pause
exit /b 1

:noping
echo %DATE% %TIME% FAILED: robot did not answer ping in 30 s>> "%LOG%"
echo.
echo  !! A robot 30 mp alatt nem valaszolt (192.168.43.1). Biztos be van kapcsolva?
pause
exit /b 1
