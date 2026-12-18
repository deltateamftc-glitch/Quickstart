# Talks to the robot's adb program (adbd) directly, without the laptop's adb server.
# Sends the adb "hello" (CNXN) and waits 5 s for the answer.
#   answer CNXN or AUTH -> adbd on the robot is alive (problem is on the laptop side)
#   no answer           -> adbd on the robot is stuck (the port only looks open)
# Used by robot_diag.cmd.
$ip = '192.168.43.1'; $port = 5555
$payload = [Text.Encoding]::ASCII.GetBytes("host::`0")
$sum = 0; foreach ($b in $payload) { $sum += $b }
$cmd = 0x4e584e43                      # 'CNXN'
$hdr = New-Object byte[] 24
[BitConverter]::GetBytes([uint32]$cmd).CopyTo($hdr, 0)
[BitConverter]::GetBytes([uint32]0x01000000).CopyTo($hdr, 4)   # protocol version
[BitConverter]::GetBytes([uint32]4096).CopyTo($hdr, 8)         # max data
[BitConverter]::GetBytes([uint32]$payload.Length).CopyTo($hdr, 12)
[BitConverter]::GetBytes([uint32]$sum).CopyTo($hdr, 16)
[BitConverter]::GetBytes([uint32]($cmd -bxor 0xffffffffL)).CopyTo($hdr, 20)
$c = New-Object Net.Sockets.TcpClient
try {
    if (-not $c.ConnectAsync($ip, $port).Wait(3000)) { 'adb probe: TCP connect timed out'; return }
    $s = $c.GetStream(); $s.ReadTimeout = 5000
    $s.Write($hdr, 0, 24); $s.Write($payload, 0, $payload.Length); $s.Flush()
    $buf = New-Object byte[] 24; $n = 0
    try { while ($n -lt 24) { $r = $s.Read($buf, $n, 24 - $n); if ($r -le 0) { break }; $n += $r } } catch { }
    if ($n -ge 4) {
        $name = [Text.Encoding]::ASCII.GetString($buf, 0, 4)
        "adb probe: robot ANSWERED with '$name' ($n bytes) -> adbd on the robot is ALIVE"
    } elseif ($n -eq 0) {
        'adb probe: NO ANSWER in 5 s (or the robot closed the connection) -> adbd on the robot looks STUCK'
    } else { "adb probe: only $n bytes came back" }
} catch { 'adb probe: ERROR ' + $_.Exception.Message } finally { $c.Close() }
