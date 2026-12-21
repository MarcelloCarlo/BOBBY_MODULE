# Bobby auto-learning runner
#
# Chains exploration sessions back to back so the robot keeps learning without
# supervision. Each session is a fixed length; between sessions the runner
# checks health, recovers if needed, and continues.
#
# WHY SESSIONS RATHER THAN ONE LONG RUN:
#   - A single 8-hour process is fragile: one unhandled error ends everything.
#   - Short sessions give natural checkpoints where health can be verified.
#   - The learned model persists to learn.json, so progress is never lost.
#   - If the robot reboots or the link drops, only the current session is lost.
#
# HEALTH CHECKS BETWEEN SESSIONS:
#   - /status reachable
#   - bootCount unchanged (a change means the robot rebooted)
#   - tofAgeMs fresh (the primary sensor is alive)
#   - rssi above a floor (the link is usable)
#
# RECOVERY:
#   - Robot unreachable  -> wait and retry, up to MaxRecoverAttempts
#   - Robot rebooted     -> re-apply servo/speed/LED settings and continue
#   - Sensor stale       -> log it and continue (the explorer falls back)
#
# Every session appends to auto.log so the whole night is auditable.

param(
    [string]$Ip = '192.168.254.105',
    [double]$TotalHours = 8,
    [int]$SessionMinutes = 10,
    [int]$Speed = 150,
    [int]$BurstMs = 300,
    [int]$SpinMs = 500,
    [int]$ReverseMs = 400,
    [int]$UltrasonicFloorCm = 45,
    [int]$SweepEveryMoves = 4,
    [int]$MaxRecoverAttempts = 10,
    [int]$MinRssi = -85,
    # Default to a dated folder inside the repo so run data survives %TEMP%
    # cleanup. runs/ is gitignored, so this never gets committed.
    [string]$OutDir = "",
    # Saved learn.json to start from when the run folder has none. Lets a new
    # run reuse what a previous run learned about the room.
    [string]$SeedModel = ""
)

$ErrorActionPreference = 'Continue'

if ([string]::IsNullOrWhiteSpace($OutDir)) {
    $repoRoot = Split-Path $PSScriptRoot -Parent
    $OutDir = Join-Path $repoRoot ("runs\" + (Get-Date).ToString('yyyy-MM-dd-HHmm'))
}
New-Item -ItemType Directory -Path $OutDir -Force | Out-Null
$autoLog = Join-Path $OutDir 'auto.log'
$explorer = Join-Path $PSScriptRoot 'bobby-cam-explore.ps1'

function Write-Auto([string]$line) {
    $entry = "$((Get-Date).ToString('yyyy-MM-dd HH:mm:ss'))  $line"
    Write-Output $entry
    Add-Content -Path $autoLog -Value $entry
}

function Send-Cmd([string]$var, [string]$val) {
    curl.exe --silent --max-time 2 -o NUL "http://$Ip/control?var=$var&val=$val" 2>$null
}

function Get-Status {
    try { return Invoke-RestMethod -Uri "http://$Ip/status" -TimeoutSec 4 }
    catch { return $null }
}

# Apply the settings the explorer expects. Called at start and after any
# detected reboot, because the robot forgets them on power loss.
function Initialize-Robot {
    Send-Cmd 'car' '3'
    Send-Cmd 'servo' '90'
    Send-Cmd 'speed' "$Speed"
    Send-Cmd 'quality' '10'
    Send-Cmd 'fps' '10'
    Send-Cmd 'lcd' 'text'
    Start-Sleep -Milliseconds 600
}

# Wait for the robot to answer, retrying a bounded number of times.
function Wait-ForRobot([int]$attempts) {
    for ($i = 1; $i -le $attempts; $i++) {
        $s = Get-Status
        if ($null -ne $s) { return $s }
        Write-Auto "  robot unreachable (attempt $i/$attempts), waiting 15s"
        Start-Sleep -Seconds 15
    }
    return $null
}

# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------
Write-Auto "=== AUTO-LEARNING START ==="
Write-Auto "total=${TotalHours}h  session=${SessionMinutes}min  speed=$Speed  sweepEvery=$SweepEveryMoves"

if (-not (Test-Path $explorer)) {
    Write-Auto "ABORT: explorer script not found at $explorer"
    exit 1
}

$status = Wait-ForRobot $MaxRecoverAttempts
if ($null -eq $status) {
    Write-Auto "ABORT: robot never became reachable"
    exit 1
}

$baselineBoot = [int]$status.bootCount
Write-Auto "connected: bootCount=$baselineBoot rssi=$($status.rssi) tof=$($status.tofCm)cm"
Initialize-Robot

$sw = [Diagnostics.Stopwatch]::StartNew()
$limitSec = [double]$TotalHours * 3600.0
$session = 0
$failures = 0

try {
    while ($sw.Elapsed.TotalSeconds -lt $limitSec) {
        $session++
        $remainingMin = [math]::Round(($limitSec - $sw.Elapsed.TotalSeconds) / 60, 0)
        $thisSession = [math]::Min($SessionMinutes, $remainingMin)
        if ($thisSession -lt 1) { break }

        Write-Auto "--- session $session : ${thisSession}min (elapsed $([math]::Round($sw.Elapsed.TotalMinutes,0))min) ---"

        # Health check before starting.
        $pre = Get-Status
        if ($null -eq $pre) {
            Write-Auto "  pre-session: robot unreachable, attempting recovery"
            $pre = Wait-ForRobot $MaxRecoverAttempts
            if ($null -eq $pre) {
                Write-Auto "  recovery failed; stopping"
                break
            }
            Initialize-Robot
        }

        if ([int]$pre.bootCount -ne $baselineBoot) {
            Write-Auto "  ROBOT REBOOTED (bootCount $baselineBoot -> $($pre.bootCount)); re-applying settings"
            $baselineBoot = [int]$pre.bootCount
            Initialize-Robot
        }

        if ([int]$pre.rssi -lt $MinRssi) {
            Write-Auto "  WARNING: weak link rssi=$($pre.rssi) (floor $MinRssi)"
        }

        # Live motor-speed check. The Uno echoes its speed every 2 s, so a
        # brownout revert (speed back to the compile-time default) is visible
        # here instead of only at the next session boundary. 255 means the
        # echo has not arrived yet (older firmware), in which case re-apply
        # unconditionally — the command is idempotent.
        $reportedSpeed = if ($null -ne $pre.motorSpeed) { [int]$pre.motorSpeed } else { 255 }
        if ($reportedSpeed -ne $Speed) {
            Write-Auto "  SPEED DRIFT: robot reports $reportedSpeed, expected $Speed; re-applying"
            Send-Cmd 'speed' "$Speed"
            Start-Sleep -Milliseconds 400
        }

        # tofAgeMs is uint32 and uses 0xFFFFFFFF for "never received", which
        # overflows a signed [int] cast. Compare as double instead.
        if ([double]$pre.tofAgeMs -gt 2000) {
            Write-Auto "  WARNING: iToF stale (age $($pre.tofAgeMs)ms)"
        }

        # Run one session. The explorer handles its own stop-on-exit.
        # Its OutDir is the run folder, so frames, cam.log and learn.json all
        # land next to auto.log instead of in %TEMP%.
        try {
            & $explorer -Ip $Ip -DurationMin $thisSession -Speed $Speed `
                -BurstMs $BurstMs -SpinMs $SpinMs -ReverseMs $ReverseMs `
                -UltrasonicFloorCm $UltrasonicFloorCm -SweepEveryMoves $SweepEveryMoves `
                -OutDir $OutDir -SeedModel $SeedModel 2>&1 | ForEach-Object {
                    Add-Content -Path $autoLog -Value "    $_"
                }
            $failures = 0
        }
        catch {
            $failures++
            Write-Auto "  session $session threw: $($_.Exception.Message)"
            Send-Cmd 'car' '3'
            if ($failures -ge 3) {
                Write-Auto "  3 consecutive failures; stopping"
                break
            }
            Start-Sleep -Seconds 10
        }

        # Post-session health.
        $post = Get-Status
        if ($null -eq $post) {
            Write-Auto "  post-session: robot unreachable"
        }
        else {
            Write-Auto "  post-session: bootCount=$($post.bootCount) rssi=$($post.rssi) tof=$($post.tofCm)cm uptime=$([math]::Round($post.uptimeMs/60000,1))min"
        }

        # Brief pause so the ESP32 can service other clients.
        Start-Sleep -Seconds 5
    }
}
finally {
    Send-Cmd 'car' '3'
    Send-Cmd 'speed' '240'
    $final = Get-Status
    if ($final) {
        Write-Auto "=== END: sessions=$session elapsed=$([math]::Round($sw.Elapsed.TotalMinutes,0))min bootCount=$($final.bootCount) ==="
    } else {
        Write-Auto "=== END: sessions=$session elapsed=$([math]::Round($sw.Elapsed.TotalMinutes,0))min (robot unreachable) ==="
    }
    $modelPath = Join-Path $OutDir 'learn.json'
    if (Test-Path $modelPath) {
        Write-Auto "final model: $(Get-Content -Raw $modelPath)"
    }
}
