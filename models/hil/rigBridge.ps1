param(
    [string]$Port = "COM3",
    [int]$Baud = 921600,
    [int]$BridgePort = 47001,     # MATLAB connects here (TCP, loopback only)
    [int]$IdleSeconds = 10,       # ends when MATLAB has sent nothing this long
    [double]$HoldSeconds = 1.0,   # keeps the heartbeat this long after MATLAB's last command
    [string]$Log = ""
)
# rigBridge.ps1  The rig's serial port, outside MATLAB (FP-80).
#
# Started by RigLink. It copies the bytes between the board's serial port and one MATLAB
# connected over TCP on the loopback, and it keeps the heartbeat (FP-83): when MATLAB has sent no
# command for 0.1 s, it sends MATLAB's last command again, unchanged, but only for HoldSeconds
# after MATLAB's last command. So a short MATLAB stall (drawing the console held MATLAB 0.4 to
# 1 s at times, 2026-11-28) no longer stops the motor, while a MATLAB that has frozen or died
# stops it within HoldSeconds + the board's 0.5 s. A pulled cable or a dead bridge stops it in
# 0.5 s as before: the board's watchdog is unchanged. It never makes a command up: it repeats
# only a whole command frame MATLAB sent (a damaged one the board rejects, which stops the motor).
# The port lives in this process because reading it through
# .NET inside MATLAB crashed MATLAB twice on 2026-11-28 (access violations), while the same .NET
# code in its own process ran 10 min clean.
# It ends, closing the port properly, when MATLAB disconnects (or dies), after IdleSeconds without
# a byte from MATLAB, or if nobody connects within 15 s; so after a MATLAB crash COM3 is free at
# once (a process killed with the port open leaves it stuck until the USB cable is replugged).
$ErrorActionPreference = "Stop"
function Note([string]$message) {
    if ($Log) { Add-Content -Path $Log -Value ("{0:HH:mm:ss.fff} {1}" -f (Get-Date), $message) }
}
$sp = New-Object System.IO.Ports.SerialPort $Port, $Baud, None, 8, One
$sp.DtrEnable = $false      # DTR and RTS drive the ESP32's reset and boot pins: keep them low
$sp.RtsEnable = $false
$sp.ReadBufferSize = 1048576
$sp.WriteTimeout = 100
$listener = New-Object System.Net.Sockets.TcpListener ([System.Net.IPAddress]::Loopback), $BridgePort
$client = $null
$toPc = 0; $toBoard = 0; $repeats = 0
$F = 16                                   # command frame: A5 5A 02, 11 bytes payload, CRC (rigLinkFormat)
$acc = New-Object System.Collections.Generic.List[byte]
$lastCommand = $null
try {
    $listener.Start()
    $sp.Open()
    Note "opened $Port at $Baud, waiting for MATLAB on $BridgePort"
    $waited = [Diagnostics.Stopwatch]::StartNew()
    while (-not $listener.Pending()) {
        if ($waited.Elapsed.TotalSeconds -gt 15) { Note "nobody connected in 15 s"; return }
        Start-Sleep -Milliseconds 20
    }
    $client = $listener.AcceptTcpClient()
    $client.NoDelay = $true
    $client.SendBufferSize = 1048576
    $stream = $client.GetStream()
    $stream.WriteTimeout = 2000
    $sp.DiscardInBuffer()
    Note "MATLAB connected"
    $quiet = [Diagnostics.Stopwatch]::StartNew()       # since MATLAB's last bytes
    $sinceSent = [Diagnostics.Stopwatch]::StartNew()   # since the last command went to the board
    $incoming = New-Object byte[] 4096
    while ($true) {
        $n = $sp.BytesToRead
        if ($n -gt 0) {
            $buffer = New-Object byte[] $n
            $got = $sp.Read($buffer, 0, $n)
            $stream.Write($buffer, 0, $got)
            $toPc += $got
        }
        if ($client.Client.Poll(0, [System.Net.Sockets.SelectMode]::SelectRead)) {
            if ($client.Available -eq 0) { Note "MATLAB disconnected"; return }
            $got = $stream.Read($incoming, 0, [Math]::Min($client.Available, $incoming.Length))
            $sp.Write($incoming, 0, $got)
            $toBoard += $got
            $quiet.Restart()
            $sinceSent.Restart()
            # keep the newest whole command frame MATLAB sent
            for ($i = 0; $i -lt $got; $i++) { $acc.Add($incoming[$i]) }
            $start = 0
            for ($i = 0; $i -le $acc.Count - $F; $i++) {
                if ($acc[$i] -eq 0xA5 -and $acc[$i + 1] -eq 0x5A -and $acc[$i + 2] -eq 0x02) {
                    $lastCommand = $acc.GetRange($i, $F).ToArray()
                    $start = $i + $F
                    $i = $start - 1
                }
            }
            if ($acc.Count -gt 4 * $F -and $start -eq 0) { $start = $acc.Count - $F }   # no frame: keep a tail
            if ($start -gt 0) { $acc.RemoveRange(0, $start) }
        }
        # the heartbeat while MATLAB is held up, for HoldSeconds at most
        if ($lastCommand -and $sinceSent.Elapsed.TotalSeconds -ge 0.1 -and $quiet.Elapsed.TotalSeconds -le $HoldSeconds) {
            $sp.Write($lastCommand, 0, $F)
            $repeats++
            $sinceSent.Restart()
        }
        if ($quiet.Elapsed.TotalSeconds -gt $IdleSeconds) { Note "nothing from MATLAB for $IdleSeconds s"; return }
        Start-Sleep -Milliseconds 2
    }
}
catch {
    Note ("error: " + $_.Exception.Message)
}
finally {
    if ($client) { $client.Close() }
    $listener.Stop()
    if ($sp.IsOpen) { $sp.Close() }
    $sp.Dispose()
    Note "closed: $toPc bytes to MATLAB, $toBoard bytes to the board, $repeats commands repeated"
}
