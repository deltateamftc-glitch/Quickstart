@echo off
rem Robot connection check. Run it when the laptop is on the robot Wi-Fi but Android Studio / adb can't reach the robot,
rem BEFORE switching the robot off. It tests the connection layer by layer and saves everything to robot_diag_log.txt
rem (in your user folder). Then send the result to Claude.
rem CLOSE ANDROID STUDIO FIRST: it kills every adb server it did not start itself, which spoils step 7.
setlocal
set LOG=%USERPROFILE%\robot_diag_log.txt
set ADB=%LOCALAPPDATA%\Android\Sdk\platform-tools\adb.exe
call :main > "%TEMP%\robot_diag_now.txt" 2>&1
type "%TEMP%\robot_diag_now.txt"
type "%TEMP%\robot_diag_now.txt" >> "%LOG%"
echo.
echo Saved to %LOG%
pause
exit /b

:main
echo ================= %DATE% %TIME% =================
echo --- 1. Which Wi-Fi, which IP
powershell -NoProfile -Command "Get-NetConnectionProfile | ft Name,InterfaceAlias,IPv4Connectivity -Auto; Get-NetIPAddress -AddressFamily IPv4 | ? InterfaceAlias -like 'Wi-Fi*' | ft InterfaceAlias,IPAddress,PrefixOrigin -Auto"
echo --- 1b. Band / channel / cipher / signal (needs Windows Location turned on, else it only prints a warning)
netsh wlan show interfaces | findstr /i /c:"SSID" /c:"Band" /c:"Channel" /c:"Radio" /c:"Cipher" /c:"Signal" /c:"State" /c:"location" /c:"Csatorna" /c:"Titkos" /c:"Jel" /c:"Állapot" /c:"Sáv"
echo --- 2. Does the robot answer at all? (ping)
ping -n 3 -w 1000 192.168.43.1
echo --- 3. Robot's MAC as the laptop sees it
arp -a 192.168.43.1
echo --- 4. Is adb (5555) and Panels (8001) open on the robot?
powershell -NoProfile -Command "foreach($p in 5555,8001){ $c=New-Object Net.Sockets.TcpClient; try { $t=$c.ConnectAsync('192.168.43.1',$p); if($t.Wait(3000) -and $c.Connected){'port '+$p+': OPEN'} else {'port '+$p+': NO ANSWER (timeout)'} } catch { 'port '+$p+': ERROR '+$_.Exception.InnerException.Message } finally { $c.Close() } }"
echo --- 4b. Does the robot's adb program answer? (direct test, without the laptop's adb)
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0robot_diag_probe.ps1"
echo --- 5. adb as it is now
"%ADB%" devices -l
echo --- 6. adb: forget the old connection, connect again
"%ADB%" disconnect 192.168.43.1:5555
"%ADB%" connect 192.168.43.1:5555
ping -n 4 127.0.0.1 > nul
"%ADB%" devices -l
echo --- 7. adb: restart the laptop's adb server, connect again
"%ADB%" kill-server
"%ADB%" start-server
"%ADB%" connect 192.168.43.1:5555
ping -n 4 127.0.0.1 > nul
"%ADB%" devices -l
echo --- done
exit /b
