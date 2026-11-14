# Bobby explorer with heading mapping + crash recovery
#
# HARDWARE GEOMETRY (the key insight):
#   - The CAMERA sits on the servo. servo=0..180 aims the camera only.
#   - The ULTRASONIC is FIXED FORWARD on the chassis. The only way to aim it
#     is to spin the chassis.
#   - A servo pan therefore says nothing about distance, and a distance
#     reading says nothing about what the camera is looking at.
#
# SCAN MODEL (verified: 8 spin steps of 450 ms at speed 130 ~= 360 deg):
#   Read the distance, THEN spin one step. So map[i] is the distance at the
#   heading BEFORE the i-th spin. After the loop the chassis has advanced
#   ScanSteps steps, i.e. it is back at the start heading.
#   To face map[i] again, spin (i) steps forward.
#
# CRASH RECOVERY:
#   - Every scan is appended to map.log immediately (survives a crash).
#   - state.json is rewritten after every scan with the map, counters and the
#     robot's bootCount.
#   - On start, if state.json exists and bootCount is unchanged, the previous
#     counters are restored and the run continues.
#   - If bootCount changed, the robot rebooted: counters reset and the map is
#     re-scanned, because the robot has no odometry and cannot know where it
#     is after a power loss.
#
# LCD (32 chars max, newline pads row 1 to 16):
#   row 1: "AI MODE  <state>"
#   row 2: "<thought>"

param(
    [string]$Ip = '192.168.254.105',
    [int]$DurationMin = 60,
    [int]$StopCm = 120,
    [int]$Speed = 130,
    [int]$BurstMs = 250,
    [int]$SpinStepMs = 450,
    [int]$ScanSteps = 8,
    [int]$FrameEverySec = 25,
    [int]$LcdEverySec = 45,
    [string]$OutDir = "$env:TEMP\bobby-map"
)

$ErrorActionPreference = 'Continue'
New-Item -ItemType Directory -Path $OutDir -Force | Out-Null
$logPath = Join-Path $OutDir 'map.log'
$statePath = Join-Path $OutDir 'state.json'
$frameDir = Join-Path $OutDir 'frames'
New-Item -ItemType Directory -Path $frameDir -Force | Out-Null

function Send-Cmd([string]$var, [string]$val) {
    curl.exe --silent --max-time 2 -o NUL "http://$Ip/control?var=$var&val=$val" 2>$null
}

function Get-Status {
    try { return Invoke-RestMethod -Uri "http://$Ip/status" -TimeoutSec 3 }
    catch { return $null }
}

function Read-Distance {
    $s = Get-Status
    if ($null -eq $s) { return @{ cm = -1; known = $false } }
    $cm = [int]$s.ultrasonicCm
    # ultrasonicAgeMs is uint32; 0xFFFFFFFF ("never received") overflows [int].
    $age = if ([double]$s.ultrasonicAgeMs -gt [int]::MaxValue) { -1 } else { [int]$s.ultrasonicAgeMs }
    return @{ cm = $cm; known = (($cm -lt 255) -and ($age -ge 0) -and ($age -lt 1500)) }
}

function Set-Lcd([string]$state, [string]$thought) {
    $row1 = ("AI MODE  " + $state)
    if ($row1.Length -gt 16) { $row1 = $row1.Substring(0, 16) }
    $row1 = $row1.PadRight(16)
    $row2 = $thought
    if ($row2.Length -gt 15) { $row2 = $row2.Substring(0, 15) }
    $enc = [uri]::EscapeDataString($row1 + "`n" + $row2)
    curl.exe --silent --max-time 3 -o NUL "http://$Ip/control?var=lcdtext&val=$enc" 2>$null
}

function Write-Log([string]$line) {
    $entry = "$((Get-Date).ToString('HH:mm:ss'))  $line"
    Write-Output $entry
    Add-Content -Path $logPath -Value $entry
}

function Spin-Step([int]$direction, [int]$ms) {
    Send-Cmd 'car' "$direction"
    Start-Sleep -Milliseconds $ms
    Send-Cmd 'car' '3'
    Start-Sleep -Milliseconds 350
}

function Save-State($state) {
    try { $state | ConvertTo-Json -Depth 5 | Set-Content -Path $statePath -Encoding UTF8 }
    catch { Write-Log "WARN: could not write state.json" }
}

# ---------------------------------------------------------------------------
# Setup + recovery
# ---------------------------------------------------------------------------
Write-Log "=== HEADING-MAP EXPLORER START ==="
Write-Log "duration=${DurationMin}min stop<${StopCm}cm speed=$Speed scanSteps=$ScanSteps"

Send-Cmd 'servo' '90'
Send-Cmd 'speed' "$Speed"
Send-Cmd 'flash' '0'
Send-Cmd 'quality' '10'
Send-Cmd 'fps' '10'
Send-Cmd 'lcd' 'text'
Start-Sleep -Milliseconds 800

$start = Get-Status
if ($null -eq $start) { Write-Log "ABORT: cannot reach $Ip"; exit 1 }

$bootCount = [int]$start.bootCount
$totalForward = 0
$totalScans = 0
$totalTurns = 0
$frameIndex = 0

if (Test-Path $statePath) {
    try {
        $prev = Get-Content -Raw $statePath | ConvertFrom-Json
        if ([int]$prev.bootCount -eq $bootCount) {
            $totalForward = [int]$prev.totalForward
            $totalScans = [int]$prev.totalScans
            $totalTurns = [int]$prev.totalTurns
            $frameIndex = [int]$prev.frameIndex
            Write-Log "RESUMED from state.json (bootCount $bootCount unchanged): scans=$totalScans fwd=$totalForward"
        }
        else {
            Write-Log "ROBOT REBOOTED (bootCount $($prev.bootCount) -> $bootCount). Counters reset; position unknown, re-scanning."
        }
    }
    catch { Write-Log "WARN: state.json unreadable; starting fresh" }
}
else {
    Write-Log "no prior state; starting fresh"
}

Write-Log "connected: rssi=$($start.rssi) bootCount=$bootCount"

# ---------------------------------------------------------------------------
# Main loop
# ---------------------------------------------------------------------------
$sw = [Diagnostics.Stopwatch]::StartNew()
$limitSec = $DurationMin * 60
$lastFrameAt = 0
$lastLcdAt = -999
$lastLogAt = -999

try {
    while ($sw.Elapsed.TotalSeconds -lt $limitSec) {

        # ---- SCAN: read, then spin. map[i] = distance at heading i. ----
        Set-Lcd 'SCAN   ' 'mapping room'
        $map = @()
        for ($i = 0; $i -lt $ScanSteps; $i++) {
            $d = Read-Distance
            $map += [pscustomobject]@{ Step = $i; Cm = $d.cm; Known = $d.known }
            Spin-Step 10 $SpinStepMs
        }
        $totalScans++

        $mapText = ($map | ForEach-Object { if ($_.Cm -eq 255) { '--' } else { $_.Cm } }) -join ' '
        Write-Log "scan $totalScans : $mapText"

        Save-State ([pscustomobject]@{
            timestamp = (Get-Date).ToString('o')
            bootCount = $bootCount
            totalScans = $totalScans
            totalForward = $totalForward
            totalTurns = $totalTurns
            frameIndex = $frameIndex
            map = $map
        })

        $real = $map | Where-Object { $_.Known }
        $best = $real | Sort-Object -Property Cm -Descending | Select-Object -First 1

        if ($null -eq $best) {
            Write-Log "  no usable heading; rotating further"
            Set-Lcd 'BLIND  ' 'no echo here'
            Spin-Step 10 900
            continue
        }

        Write-Log "  best: step $($best.Step) at $($best.Cm)cm"

        if ($best.Cm -lt $StopCm) {
            Write-Log "  best still too close ($($best.Cm)cm); rotating"
            Set-Lcd 'BLOCKED' "best $($best.Cm)cm"
            Spin-Step 10 900
            continue
        }

        # ---- ALIGN: after the scan the chassis is back at heading 0, so
        # spinning best.Step times forward faces the best heading. ----
        for ($i = 0; $i -lt $best.Step; $i++) {
            Spin-Step 10 $SpinStepMs
            $totalTurns++
        }

        # ---- VERIFY: confirm the heading with a real reading ----
        $check = Read-Distance
        if (-not $check.known -or $check.cm -lt $StopCm) {
            Write-Log "  verify failed ($($check.cm)cm); re-scanning"
            Set-Lcd 'VERIFY ' 'mismatch'
            continue
        }
        Write-Log "  verified $($check.cm)cm"

        # ---- LOOK: capture a frame at this heading ----
        Set-Lcd 'VERIFY ' "clear $($check.cm)cm"
        Start-Sleep -Milliseconds 250
        $frameIndex++
        $path = Join-Path $frameDir ("f{0:D4}.jpg" -f $frameIndex)
        curl.exe --silent --max-time 6 -o $path "http://$Ip/capture?_cb=$(Get-Random)" 2>$null

        # ---- DRIVE: short bursts, re-checking the fixed sensor ----
        $moved = 0
        for ($b = 0; $b -lt 6; $b++) {
            $d = Read-Distance
            if (-not $d.known) { Write-Log "  burst $b : no echo, stop"; break }
            if ($d.cm -lt $StopCm) { Write-Log "  burst $b : $($d.cm)cm too close, stop"; break }
            Send-Cmd 'car' '1'
            Start-Sleep -Milliseconds $BurstMs
            Send-Cmd 'car' '3'
            Start-Sleep -Milliseconds 200
            $moved++
            $totalForward++
        }
        Write-Log "  drove $moved bursts"

        if (($sw.Elapsed.TotalSeconds - $lastLcdAt) -ge $LcdEverySec) {
            $lastLcdAt = $sw.Elapsed.TotalSeconds
            Set-Lcd 'EXPLORE' "fwd $totalForward"
        }

        if (($sw.Elapsed.TotalSeconds - $lastFrameAt) -ge $FrameEverySec) {
            $lastFrameAt = $sw.Elapsed.TotalSeconds
            $frameIndex++
            $p = Join-Path $frameDir ("f{0:D4}.jpg" -f $frameIndex)
            curl.exe --silent --max-time 6 -o $p "http://$Ip/capture?_cb=$(Get-Random)" 2>$null
        }

        if (($sw.Elapsed.TotalSeconds - $lastLogAt) -ge 30) {
            $lastLogAt = $sw.Elapsed.TotalSeconds
            Write-Log ("t={0,5:N0}s scans={1} fwd={2} turns={3}" -f `
                $sw.Elapsed.TotalSeconds, $totalScans, $totalForward, $totalTurns)
        }
    }
}
finally {
    Send-Cmd 'car' '3'
    Send-Cmd 'speed' '240'
    Set-Lcd 'DONE   ' 'run complete'
    Save-State ([pscustomobject]@{
        timestamp = (Get-Date).ToString('o')
        bootCount = $bootCount
        totalScans = $totalScans
        totalForward = $totalForward
        totalTurns = $totalTurns
        frameIndex = $frameIndex
        map = @()
        finished = $true
    })
    Write-Log "=== END: scans=$totalScans fwd=$totalForward turns=$totalTurns frames=$frameIndex ==="
    Write-Log "elapsed=$([math]::Round($sw.Elapsed.TotalMinutes,1)) min"
}
