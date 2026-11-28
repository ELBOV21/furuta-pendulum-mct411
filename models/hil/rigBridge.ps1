param(
    [string]$Port = "COM3",
    [int]$Baud = 921600,
    [int]$BridgePort = 47001,     # MATLAB connects here (TCP, loopback only)
    [int]$IdleSeconds = 10,       # ends when MATLAB has sent nothing this long
    [string]$Log = ""
)
# rigBridge.ps1  The rig's serial port, outside MATLAB (FP-80).
#
# Started by RigLink. It copies bytes and nothing else, between the board's serial port and one
# MATLAB connected over TCP on the loopback. It sends no commands of its own, so the board's
# heartbeat rule still sees MATLAB: if MATLAB stalls or dies, the commands stop and the board
# switches the motor off after 0.5 s. The port lives in this process because reading it through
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
$toPc = 0; $toBoard = 0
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
    $quiet = [Diagnostics.Stopwatch]::StartNew()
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
    Note "closed: $toPc bytes to MATLAB, $toBoard bytes to the board"
}
