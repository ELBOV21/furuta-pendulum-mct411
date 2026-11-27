param([string]$Port = "COM3", [int]$Seconds = 20)
# Usage (from the project root): powershell -ExecutionPolicy Bypass -File models\hil\rigLinkProbe.ps1 -Seconds 60
# Close the rig console first: only one program can hold the port. FP-80, 2026-11-27: 117971 frames
# in 590 s, none lost or bad, longest step 5020 us.
# Probe the rig's serial link without MATLAB: sends "all off" commands at 10 Hz,
# reads the telemetry frames, checks CRC and sequence numbers (format: rigLinkFormat.m).
function Crc16([byte[]]$b, [int]$start, [int]$count) {
    $crc = 0xFFFF
    for ($i = $start; $i -lt $start + $count; $i++) {
        $crc = $crc -bxor ([int]$b[$i] -shl 8)
        for ($k = 0; $k -lt 8; $k++) {
            if ($crc -band 0x8000) { $crc = (($crc -shl 1) -bxor 0x1021) -band 0xFFFF } else { $crc = ($crc -shl 1) -band 0xFFFF }
        }
    }
    return $crc
}
function CommandFrame([int]$seq) {
    $body = [byte[]](@(2, ($seq % 256), 0, 3) + [BitConverter]::GetBytes([single]0) + [BitConverter]::GetBytes([single]0))
    $crc = Crc16 $body 0 $body.Length
    return [byte[]](@(0xA5, 0x5A) + $body + @(($crc -band 0xFF), ($crc -shr 8)))
}
$sp = New-Object System.IO.Ports.SerialPort $Port, 921600, None, 8, One
$sp.DtrEnable = $false
$sp.RtsEnable = $false
$sp.ReadTimeout = 50
$sp.WriteTimeout = 50
$sp.ReadBufferSize = 1048576
$buf = New-Object System.Collections.Generic.List[byte]
$good = 0; $bad = 0; $lost = 0; $lastSeq = -1; $seq = 0; $sent = 0
$gapMax = 0; $gapSum = 0; $over6 = 0; $last = $null
$sw = [Diagnostics.Stopwatch]::StartNew(); $nextCmd = 0
try {
    $sp.Open()
    "opened $Port"
    while ($sw.Elapsed.TotalSeconds -lt $Seconds) {
        if ($sw.ElapsedMilliseconds -ge $nextCmd) {
            $seq++; $f = CommandFrame $seq; $sp.Write($f, 0, $f.Length); $sent++; $nextCmd += 100
        }
        $n = $sp.BytesToRead
        if ($n -gt 0) { $tmp = New-Object byte[] $n; $r = $sp.Read($tmp, 0, $n); $buf.AddRange([byte[]]$tmp[0..($r - 1)]) }
        $a = $buf.ToArray(); $i = 0
        while ($i + 58 -le $a.Length) {
            if ($a[$i] -eq 0xA5 -and $a[$i + 1] -eq 0x5A) {
                $crc = Crc16 $a ($i + 2) 54
                $got = [int]$a[$i + 56] + 256 * [int]$a[$i + 57]
                if ($a[$i + 2] -eq 1 -and $crc -eq $got) {
                    $s = [BitConverter]::ToUInt16($a, $i + 3)
                    if ($lastSeq -ge 0) { $d = ($s - $lastSeq + 65536) % 65536 - 1; if ($d -gt 0) { $lost += $d } }
                    $lastSeq = $s; $good++
                    $gap = [BitConverter]::ToUInt16($a, $i + 3 + 46); $gapSum += $gap; if ($gap -gt $gapMax) { $gapMax = $gap }; if ($gap -gt 6000) { $over6++ }
                    $last = @{ seq = $s; step = [BitConverter]::ToUInt32($a, $i + 5); theta1 = [BitConverter]::ToSingle($a, $i + 13);
                               mode = $a[$i + 45]; trip = $a[$i + 46]; flags = $a[$i + 47]; cmdSeq = $a[$i + 55] }
                    $i += 58; continue
                }
                $bad++
            }
            $i++
        }
        $buf = New-Object System.Collections.Generic.List[byte]; if ($i -lt $a.Length) { $buf.AddRange([byte[]]$a[$i..($a.Length - 1)]) }
        Start-Sleep -Milliseconds 10
    }
}
catch { "ERROR: " + $_.Exception.Message }
finally { if ($sp.IsOpen) { $f = CommandFrame ($seq + 1); $sp.Write($f, 0, $f.Length); $sp.Close() }; $sp.Dispose(); "port closed" }
$t = $sw.Elapsed.TotalSeconds
"{0:N1} s: frames {1} ({2:N0}/s), lost {3}, bad {4}, commands sent {5}" -f $t, $good, ($good / $t), $lost, $bad, $sent
if ($good -gt 0) {
    "step gap: mean {0:N0} us, max {1} us, over 6 ms {2:N1} %" -f ($gapSum / $good), $gapMax, (100 * $over6 / $good)
    "last frame: seq {0} step {1} theta1 {2:N2} rad mode {3} trip {4} flags {5} cmdSeq {6}" -f $last.seq, $last.step, $last.theta1, $last.mode, $last.trip, $last.flags, $last.cmdSeq
}
