# Bobby real-time control loop (v2)
#
# Lessons from the v1 wall collision:
#   - The HC-SR04 was aimed down at servo 40 and measured FLOOR distance, not
#     the wall ahead. The servo is now forced level (90) before driving.
#   - A flat/angled wall reflects the echo away and reports a LONGER distance
#     than reality. Absolute distance alone is not trustworthy.
#   - At 500 ms telemetry and speed 170 the robot covers ~15 cm between
#     readings, so a held lease can drive blind into an obstacle.
#
# v2 therefore:
#   - drives in short bursts and re-reads between every burst
#   - treats a DECREASING trend as an obstacle even when the value looks clear
#   - uses a much larger stop margin
#   - never holds a motion lease across a stale reading
#   - always stops on every exit path

param(
    [string]$Ip = '192.168.254.105',
    [int]$DurationSec = 25,
    [int]$StopCm = 80,
    [int]$SlowCm = 120,
    [int]$BurstMs = 400,
    [int]$Speed = 140,
    [int]$FrameEveryMs = 2500,
    [string]$OutDir = "$env:TEMP\bobby-run2"
)

$ErrorActionPreference = 'Continue'
New-Item -ItemType Directory -Path $OutDir -Force | Out-Null

function Send-Cmd([string]$var, [string]$val) {
    curl.exe --silent --max-time 2 -o NUL "http://$Ip/control?var=$var&val=$val" 2>$null
}

function Get-Status {
    try { return Invoke-RestMethod -Uri "http://$Ip/status" -TimeoutSec 3 }
    catch { return $null }
}

function Read-Distance($status) {
    if ($null -eq $status) { return @{ cm = -1; known = $false; age = -1 } }
    $cm = [int]$status.ultrasonicCm
    # ultrasonicAgeMs is uint32; 0xFFFFFFFF ("never received") overflows [int].
    $age = if ([double]$status.ultrasonicAgeMs -gt [int]::MaxValue) { -1 } else { [int]$status.ultrasonicAgeMs }
    $known = ($cm -lt 255) -and ($age -ge 0) -and ($age -lt 1200)
    return @{ cm = $cm; known = $known; age = $age }
}

Write-Output "=== BOBBY CONTROL v2 ==="
Write-Output "duration=${DurationSec}s stop<${StopCm}cm slow<${SlowCm}cm burst=${BurstMs}ms speed=$Speed"
Write-Output ""

# Level the sensor before anything else: at servo 40 it reads the floor.
Send-Cmd 'servo' '90'
Send-Cmd 'speed' "$Speed"
Start-Sleep -Milliseconds 700

$log = @()
$frameIndex = 0
$lastFrameAt = 0
$prevCm = -1
$sw = [Diagnostics.Stopwatch]::StartNew()

try {
    while ($sw.Elapsed.TotalSeconds -lt $DurationSec) {
        $status = Get-Status
        $d = Read-Distance $status

        # ---- decide ----
        $action = 'stop'
        $reason = ''

        if (-not $d.known) {
            $action = 'stop'
            $reason = if ($d.cm -eq 255) { 'no-echo (unknown)' } else { "stale ($($d.age)ms)" }
        }
        elseif ($d.cm -lt $StopCm) {
            $action = 'stop'
            $reason = "obstacle $($d.cm)cm"
        }
        elseif ($prevCm -gt 0 -and $d.cm -lt ($prevCm - 25)) {
            # Distance collapsed by more than 25 cm since the last reading.
            # A flat wall can still report a large absolute value, so the
            # trend matters more than the number.
            $action = 'stop'
            $reason = "closing fast $prevCm->$($d.cm)cm"
        }
        elseif ($d.cm -lt $SlowCm) {
            $action = 'creep'
            $reason = "close $($d.cm)cm"
        }
        else {
            $action = 'forward'
            $reason = "clear $($d.cm)cm"
        }

        # ---- act: one short burst, then stop and re-read ----
        if ($action -eq 'forward' -or $action -eq 'creep') {
            Send-Cmd 'car' '1'
            Start-Sleep -Milliseconds $BurstMs
            Send-Cmd 'car' '3'
        }
        else {
            Send-Cmd 'car' '3'
        }

        # ---- capture ----
        if (($sw.Elapsed.TotalMilliseconds - $lastFrameAt) -ge $FrameEveryMs) {
            $lastFrameAt = $sw.Elapsed.TotalMilliseconds
            $frameIndex++
            $path = Join-Path $OutDir ("frame-{0:D3}.jpg" -f $frameIndex)
            curl.exe --silent --max-time 6 -o $path "http://$Ip/capture?_cb=$(Get-Random)" 2>$null
        }

        $line = "{0,6:N1}s  {1,-8} {2,-24} rssi={3}" -f `
            $sw.Elapsed.TotalSeconds, $action, $reason, $(if ($status) { $status.rssi } else { '?' })
        Write-Output $line
        $log += $line

        if ($d.known) { $prevCm = $d.cm }
        Start-Sleep -Milliseconds 250
    }
}
finally {
    Send-Cmd 'car' '3'
    Send-Cmd 'speed' '240'
    Write-Output ""
    Write-Output "STOP sent. Frames in $OutDir"
    $log | Set-Content -Path (Join-Path $OutDir 'run.log')
}
