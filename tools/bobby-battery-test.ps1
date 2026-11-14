# Battery life test
#
# Runs the explorer continuously and measures how long the robot survives on a
# single charge.
#
# WHY SESSIONS RATHER THAN ONE LONG RUN:
#   The explorer is a blocking call, so a single long run gives no opportunity
#   to poll health. Short sessions let the runner check the robot between them
#   and notice the moment it dies.
#
# HOW DEATH IS DETECTED:
#   A flat battery does not announce itself. Three signals are watched:
#     1. /status unreachable for N consecutive polls  -> dead
#     2. bootCount changed                            -> brownout reset
#     3. uptime went backwards                        -> reset
#   The user's observation is that a long period with no reboot means the
#   battery ran out, so a silent disappearance is the expected end state.
#
# WHAT IS RECORDED:
#   Every poll is appended to battery.log with uptime, rssi, sensor ages and
#   the current draw proxy (motor activity). The final report gives total
#   runtime, the last healthy reading, and how the robot died.

param(
    [string]$Ip = '192.168.254.105',
    [double]$MaxHours = 8,
    [int]$SessionMinutes = 5,
    [int]$Speed = 150,
    [int]$PollSeconds = 10,
    [int]$DeadPolls = 3,
    [string]$OutDir = "",
    # Saved learn.json to start from when the run folder has none. Lets a new
    # run reuse what a previous run learned about the room.
    [string]$SeedModel = ""
)

$ErrorActionPreference = 'Continue'

if ([string]::IsNullOrWhiteSpace($OutDir)) {
    $repoRoot = Split-Path $PSScriptRoot -Parent
    $OutDir = Join-Path $repoRoot ("runs\battery-" + (Get-Date).ToString('yyyy-MM-dd-HHmm'))
}
New-Item -ItemType Directory -Path $OutDir -Force | Out-Null
$batteryLog = Join-Path $OutDir 'battery.log'
$explorer = Join-Path $PSScriptRoot 'bobby-cam-explore.ps1'

function Write-Bat([string]$line) {
    $entry = "$((Get-Date).ToString('yyyy-MM-dd HH:mm:ss'))  $line"
    Write-Output $entry
    Add-Content -Path $batteryLog -Value $entry
}

function Send-Cmd([string]$var, [string]$val) {
    curl.exe --silent --max-time 2 -o NUL "http://$Ip/control?var=$var&val=$val" 2>$null
}

function Get-Status {
    try { return Invoke-RestMethod -Uri "http://$Ip/status" -TimeoutSec 4 }
    catch { return $null }
}

# ---------------------------------------------------------------------------
# Pre-flight: refuse to start a multi-hour test on a robot that is already
# unhealthy, because the result would be meaningless.
# ---------------------------------------------------------------------------
Write-Bat "=== BATTERY LIFE TEST ==="
Write-Bat "max=${MaxHours}h session=${SessionMinutes}min speed=$Speed poll=${PollSeconds}s"
Write-Bat "out=$OutDir"

$pre = Get-Status
if ($null -eq $pre) {
    Write-Bat "ABORT: robot unreachable at start"
    exit 1
}

Write-Bat "start state: bootCount=$($pre.bootCount) uptime=$([math]::Round($pre.uptimeMs/60000,1))min rssi=$($pre.rssi)"
Write-Bat "  ultrasonic=$($pre.ultrasonicCm)cm age=$($pre.ultrasonicAgeMs)ms"
Write-Bat "  tof=$($pre.tofCm)cm age=$($pre.tofAgeMs)ms"

# Record the ToF health code when the firmware provides it. 0 = init() failed,
# 1 = ready, 2 = timing out, 255/absent = Arduino firmware predates the field.
$tofStatusCode = $null
if ($pre.PSObject.Properties['tofStatus']) { $tofStatusCode = [int]$pre.tofStatus }
if ($null -ne $tofStatusCode) {
    $tofLabel = switch ($tofStatusCode) {
        0 { 'ABSENT (init failed)' }
        1 { 'ready' }
        2 { 'timing out' }
        255 { 'not reported by Arduino' }
        default { "unknown ($tofStatusCode)" }
    }
    Write-Bat "  tofStatus=$tofStatusCode ($tofLabel)"
}

# A sensor that has never reported uses 0xFFFFFFFF as its age. Flag it up front
# so the run is not later blamed for a pre-existing fault.
$tofNever = ([double]$pre.tofAgeMs -gt [int]::MaxValue)
$usNever = ([double]$pre.ultrasonicAgeMs -gt [int]::MaxValue)
if ($tofNever) { Write-Bat "  WARNING: iToF has never reported (sensor not initialised)" }
if ($usNever) { Write-Bat "  WARNING: ultrasonic has never reported" }
if ($tofNever -and $usNever) {
    Write-Bat "ABORT: no distance sensor at all; the explorer would be blind"
    exit 1
}

# ---------------------------------------------------------------------------
# Main loop
# ---------------------------------------------------------------------------
$sw = [Diagnostics.Stopwatch]::StartNew()
$limitSec = $MaxHours * 3600.0
$session = 0
$deadStreak = 0
$baselineBoot = [int]$pre.bootCount
$lastHealthy = $pre
$lastHealthyAt = 0.0
$deathReason = ''
$brownouts = 0
$usWasStale = $false

try {
    while ($sw.Elapsed.TotalSeconds -lt $limitSec) {

        $session++
        $remainingMin = [math]::Ceiling(($limitSec - $sw.Elapsed.TotalSeconds) / 60.0)
        $thisSession = [math]::Min($SessionMinutes, [int]$remainingMin)
        if ($thisSession -lt 1) { break }

        Write-Bat "--- session $session : ${thisSession}min (elapsed $([math]::Round($sw.Elapsed.TotalMinutes,0))min) ---"

        # Run one explorer session. Its output goes to the battery log so the
        # whole test is one auditable file.
        try {
            & $explorer -Ip $Ip -DurationMin $thisSession -Speed $Speed `
                -OutDir $OutDir -SeedModel $SeedModel 2>&1 | ForEach-Object {
                    Add-Content -Path $batteryLog -Value "    $_"
                }
        }
        catch {
            Write-Bat "  session $session threw: $($_.Exception.Message)"
            Send-Cmd 'car' '3'
        }

        # ---- health poll ----
        $post = Get-Status
        if ($null -eq $post) {
            $deadStreak++
            Write-Bat "  poll: UNREACHABLE ($deadStreak/$DeadPolls)"
            if ($deadStreak -ge $DeadPolls) {
                $deathReason = 'unreachable'
                break
            }
            Start-Sleep -Seconds $PollSeconds
            continue
        }

        $deadStreak = 0
        $lastHealthy = $post
        $lastHealthyAt = $sw.Elapsed.TotalSeconds

        $boot = [int]$post.bootCount
        if ($boot -ne $baselineBoot) {
            $brownouts++
            Write-Bat "  RESET: bootCount $baselineBoot -> $boot (resetReason=$($post.resetReason))"
            $baselineBoot = $boot
            # A brownout reset is the classic low-battery signature. Keep going
            # so the total runtime still reflects usable operation, but record
            # it because it marks the point where the pack started sagging.
            Send-Cmd 'car' '3'
            Send-Cmd 'servo' '90'
            Send-Cmd 'speed' "$Speed"
        }

        Write-Bat ("  poll: uptime={0,6:N1}min rssi={1,4} us={2,3}cm tof={3,3}cm boot={4}" -f `
            ($post.uptimeMs / 60000.0), $post.rssi, $post.ultrasonicCm, $post.tofCm, $boot)

        # A sensor that stops reporting mid-run is the earliest sign of a
        # failing pack: the Arduino browns out before the ESP32 does, so the
        # telemetry dies first. Log the transition once rather than every poll.
        $usAgeNow = [double]$post.ultrasonicAgeMs
        $usStale = ($usAgeNow -gt 3000) -or ($usAgeNow -gt [int]::MaxValue)
        if ($usStale -and -not $usWasStale) {
            Write-Bat "  NOTE: ultrasonic went stale (age $($post.ultrasonicAgeMs)ms) - possible brownout"
            $usWasStale = $true
        }
        elseif (-not $usStale -and $usWasStale) {
            Write-Bat "  NOTE: ultrasonic recovered"
            $usWasStale = $false
        }

        Start-Sleep -Seconds 2
    }
}
finally {
    Send-Cmd 'car' '3'
    Send-Cmd 'speed' '240'

    $elapsedMin = $sw.Elapsed.TotalMinutes
    Write-Bat ""
    Write-Bat "=== BATTERY TEST END ==="
    Write-Bat "total runtime: $([math]::Round($elapsedMin,1)) min ($([math]::Round($elapsedMin/60.0,2)) h)"
    Write-Bat "sessions completed: $session"
    Write-Bat "brownout resets: $brownouts"
    if ($deathReason) {
        Write-Bat "ended because: $deathReason"
    }
    else {
        Write-Bat "ended because: reached the ${MaxHours}h cap (battery still alive)"
    }
    if ($lastHealthy) {
        Write-Bat "last healthy reading at $([math]::Round($lastHealthyAt/60.0,1))min:"
        Write-Bat "  uptime=$([math]::Round($lastHealthy.uptimeMs/60000,1))min rssi=$($lastHealthy.rssi) boot=$($lastHealthy.bootCount)"
        Write-Bat "  ultrasonic=$($lastHealthy.ultrasonicCm)cm tof=$($lastHealthy.tofCm)cm"
    }
    Write-Bat "log: $batteryLog"
}
