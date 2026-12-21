# Bobby camera-first explorer with self-learning
#
# WHY CAMERA-FIRST: the drive motors drift, so the robot cannot trust its own
# rotation. That makes heading-map navigation unreliable (a "spin 2 steps"
# lands somewhere else). The camera, by contrast, always shows what is
# actually ahead. So the camera becomes the primary sensor and the ultrasonic
# is only a secondary cross-check.
#
# IMAGE OBSTACLE DETECTION
#   Measured behaviour on this floor:
#     open floor -> high mean (~70-105) and high spread (~24-30), because the
#                  tiles are bright with visible seams
#     obstacle   -> low mean (~13) and low spread (~8), because a dark uniform
#                  object fills the band
#   So an obstacle shows up as a DROP in both mean and spread versus baseline.
#
# SELF-LEARNING
#   The thresholds are not fixed. After every forward burst the robot looks
#   again and records whether the floor band got worse. Two adaptive values
#   are maintained:
#     - clearMean / clearStd : running average of the band when the robot
#       successfully drove forward (i.e. what "clear" looks like here)
#     - blockMean / blockStd : running average of the band when the robot
#       decided to avoid (i.e. what "blocked" looks like here)
#   The decision threshold is then placed midway between the two clusters,
#   which adapts to the actual room instead of relying on a guess. The learned
#   values are persisted to learn.json so they survive a restart.
#
# SENSOR PRIORITY
#   1. Camera floor-band statistics -> primary (drift-immune)
#   2. Ultrasonic distance          -> secondary, with workarounds:
#        - 255 (no echo) is never treated as clear
#        - stale readings are ignored
#        - a 3-sample median is used so one bad reading cannot trigger a stop
#   3. If they disagree, trust the camera.
#
# LCD (32 chars max, newline pads row 1 to 16):
#   row 1: "AI MODE  <state>"
#   row 2: "<thought>"

param(
    [string]$Ip = '192.168.254.105',
    [int]$DurationMin = 20,
    [int]$Speed = 150,
    [int]$BurstMs = 300,
    [int]$SpinMs = 500,
    [int]$FrameEverySec = 15,
    [int]$LcdEverySec = 45,
    [double]$MeanDropThreshold = 20.0,
    [double]$StdDropThreshold = 10.0,
    # NOTE: the old -EdgeMinPct / -StdMin / -NearFarMin knobs were removed on
    # 2026-11-14. The classifier is nearest-centroid over the learned clusters,
    # so there is no single threshold to tune; adjust the model instead
    # (runs/learn-seed.json) or re-measure with bobby-map-analyze.ps1.
    [double]$DarkSceneMean = 60.0,
    [int]$UltrasonicFloorCm = 45,
    # Slow-down band. Inside this range the robot halves its burst before the
    # hard stop at UltrasonicFloorCm, so a fast approach has time to correct.
    # The new motors are quicker than the old ones, so the extra margin matters.
    [int]$SlowApproachCm = 80,
    [int]$SweepEveryMoves = 4,
    [int]$ReverseMs = 400,
    # Camera angle. MEASURED on this robot (2026-11-14): only 40-45 sees the
    # floor filling the measurement window. 60+ points at furniture or the
    # ceiling, which reads as "blocked" and stops the robot moving. 90 is
    # mechanically centred but points at the ceiling here, so it is NOT the
    # useful angle. See the servo table in AI_HANDOFF.md.
    [int]$ServoCenter = 42,
    [double]$SideDropThreshold = 12.0,
    [int]$SteerCooldownSec = 6,
    [int]$StuckMoveCm = 3,
    [int]$StuckBursts = 4,
    [switch]$ResetModel,
    # Path to a saved learn.json to start from when the run folder has none.
    # Lets a new run reuse what a previous run learned about the room.
    [string]$SeedModel = "",
    [string]$OutDir = "$env:TEMP\bobby-cam"
)

$ErrorActionPreference = 'Continue'
New-Item -ItemType Directory -Path $OutDir -Force | Out-Null
$logPath = Join-Path $OutDir 'cam.log'
$frameDir = Join-Path $OutDir 'frames'
New-Item -ItemType Directory -Path $frameDir -Force | Out-Null

Add-Type -AssemblyName System.Drawing

function Send-Cmd([string]$var, [string]$val) {
    curl.exe --silent --max-time 2 -o NUL "http://$Ip/control?var=$var&val=$val" 2>$null
}

function Get-Status {
    try { return Invoke-RestMethod -Uri "http://$Ip/status" -TimeoutSec 3 }
    catch { return $null }
}

# The ESP32 reports sensor ages as uint32 and uses 0xFFFFFFFF for "never
# received". PowerShell's [int] is signed 32-bit, so a direct cast throws
# "Value was either too large or too small for an Int32" and kills the run.
# Anything above Int32.MaxValue is treated as "no reading"; the callers only
# compare against 1000/1500 ms, so the exact value above that is irrelevant.
function ConvertTo-AgeMs($value) {
    if ($null -eq $value) { return -1 }
    $n = [double]$value
    if ($n -lt 0 -or $n -gt [int]::MaxValue) { return -1 }
    return [int]$n
}

function Set-Lcd([string]$state, [string]$thought) {
    $row1 = ("AI MODE  " + $state)
    if ($row1.Length -gt 16) { $row1 = $row1.Substring(0, 16) }
    $row1 = $row1.PadRight(16)
    $row2 = $thought
    if ($row2.Length -gt 15) { $row2 = $row2.Substring(0, 15) }
    $enc = [uri]::EscapeDataString($row1 + "`n" + $row2)
    curl.exe --silent --max-time 3 -o NUL "http://$Ip/control?var=lcdtext&val=$enc" 2>$null
    $script:lastLcdState = $state
    $script:lastLcdThought = $thought
}

# Only push to the LCD when the message actually changes, so we do not spam
# the serial link during a tight control loop.
function Set-LcdIfChanged([string]$state, [string]$thought) {
    if ($state -eq $script:lastLcdState -and $thought -eq $script:lastLcdThought) { return }
    Set-Lcd $state $thought
}

function Write-Log([string]$line) {
    $entry = "$((Get-Date).ToString('HH:mm:ss'))  $line"
    Write-Output $entry
    Add-Content -Path $logPath -Value $entry
}

# ---------------------------------------------------------------------------
# Self-learning model
#
# Two clusters are maintained: what "clear floor" looks like and what
# "blocked" looks like. The decision threshold sits between them. Each
# observation nudges the relevant cluster, so the robot adapts to the actual
# room rather than a guessed constant.
# ---------------------------------------------------------------------------
$learnPath = Join-Path $OutDir 'learn.json'

$model = [pscustomobject]@{
    clearMean = $null
    clearStd  = $null
    blockMean = $null
    blockStd  = $null
    clearN    = 0
    blockN    = 0
    # Brightness centroids. Optional: models written before 2026-11-14 do not
    # have them, in which case the classifier falls back to edge/std only.
    clearBright = $null
    blockBright = $null
}

if ($ResetModel -and (Test-Path $learnPath)) {
    Remove-Item $learnPath -Force -ErrorAction SilentlyContinue
    Write-Log "learn.json cleared (-ResetModel)"
}

# Seed the model from a saved file when the run folder has none.
#
# This is what makes prior learning reusable. The model is a property of the
# ROOM, not of the sensor that produced it: it records what "clear floor" and
# "blocked" look like to the camera. So a model trained with the ToF present is
# still valid when the ToF is absent, because the camera analysis is unchanged.
#
# Without this, every new run folder starts from zero and re-learns the same
# room from scratch.
if (-not (Test-Path $learnPath) -and $SeedModel -and (Test-Path $SeedModel)) {
    try {
        Copy-Item $SeedModel $learnPath -Force
        Write-Log "seeded model from $SeedModel"
    }
    catch { Write-Log "WARN: could not seed from $SeedModel" }
}

if (Test-Path $learnPath) {
    try {
        $saved = Get-Content -Raw $learnPath | ConvertFrom-Json
        # The seed file uses explicit clearEdge/blockEdge names because
        # clearMean/blockMean are ambiguous: in this script they hold EDGE
        # density, but in the seed file "Mean" means BRIGHTNESS. Reading the
        # seed's brightness into clearMean would make the edge threshold
        # nonsense (it would land at ~81%, so every frame reads blocked).
        if ($null -ne $saved.clearEdge) {
            $model.clearMean = $saved.clearEdge
            $model.blockMean = $saved.blockEdge
            $model.clearBright = $saved.clearMean
            $model.blockBright = $saved.blockMean
        }
        else {
            $model.clearMean = $saved.clearMean
            $model.blockMean = $saved.blockMean
            if ($null -ne $saved.clearBright) { $model.clearBright = $saved.clearBright }
            if ($null -ne $saved.blockBright) { $model.blockBright = $saved.blockBright }
        }
        $model.clearStd = $saved.clearStd
        $model.blockStd = $saved.blockStd
        $model.clearN = [int]$saved.clearN
        $model.blockN = [int]$saved.blockN
        Write-Log "loaded learned model: clear(e=$($model.clearMean) s=$($model.clearStd) b=$($model.clearBright) n=$($model.clearN)) block(e=$($model.blockMean) s=$($model.blockStd) b=$($model.blockBright) n=$($model.blockN))"
    }
    catch { Write-Log "WARN: learn.json unreadable; starting fresh" }
}

function Save-Model {
    try {
        # Write unambiguous field names so the file can be read back by any
        # tool: clearEdge/blockEdge are EDGE density, clearMean/blockMean are
        # BRIGHTNESS. The in-memory names are kept for compatibility with the
        # rest of this script.
        $out = [pscustomobject]@{
            clearEdge   = $model.clearMean
            clearStd    = $model.clearStd
            clearMean   = $model.clearBright
            blockEdge   = $model.blockMean
            blockStd    = $model.blockStd
            blockMean   = $model.blockBright
            clearN      = $model.clearN
            blockN      = $model.blockN
            edgeScale   = 11.5
            stdScale    = 9.2
            meanScale   = 38.8
            servo       = $ServoCenter
            measuredAt  = (Get-Date).ToString('yyyy-MM-dd')
        }
        $out | ConvertTo-Json | Set-Content -Path $learnPath -Encoding UTF8
    }
    catch { Write-Log "WARN: could not save learn.json" }
}

# Model readiness. The classifier is nearest-centroid, so there is no threshold
# to derive; this only reports whether the clusters have enough samples to be
# trusted, which the log line uses.
$script:thr = $null

# Exponential moving average: newer observations matter more, but the model
# does not thrash on a single odd frame.
function Update-Cluster([string]$kind, [double]$mean, [double]$std, [double]$bright = -1) {
    $alpha = 0.25
    if ($kind -eq 'clear') {
        if ($null -eq $model.clearMean) {
            $model.clearMean = $mean; $model.clearStd = $std
            if ($bright -ge 0) { $model.clearBright = $bright }
        } else {
            $model.clearMean = [math]::Round((1 - $alpha) * $model.clearMean + $alpha * $mean, 1)
            $model.clearStd = [math]::Round((1 - $alpha) * $model.clearStd + $alpha * $std, 1)
            if ($bright -ge 0) {
                $model.clearBright = if ($null -eq $model.clearBright) { $bright }
                                     else { [math]::Round((1 - $alpha) * $model.clearBright + $alpha * $bright, 1) }
            }
        }
        $model.clearN = [int]$model.clearN + 1
    }
    else {
        if ($null -eq $model.blockMean) {
            $model.blockMean = $mean; $model.blockStd = $std
            if ($bright -ge 0) { $model.blockBright = $bright }
        } else {
            $model.blockMean = [math]::Round((1 - $alpha) * $model.blockMean + $alpha * $mean, 1)
            $model.blockStd = [math]::Round((1 - $alpha) * $model.blockStd + $alpha * $std, 1)
            if ($bright -ge 0) {
                $model.blockBright = if ($null -eq $model.blockBright) { $bright }
                                     else { [math]::Round((1 - $alpha) * $model.blockBright + $alpha * $bright, 1) }
            }
        }
        $model.blockN = [int]$model.blockN + 1
    }
    Update-Thresholds
}

# Report whether the learned clusters are usable. The classifier itself is
# nearest-centroid and needs no threshold, so this is informational only.
function Get-LearnedThresholds {
    $t = [pscustomobject]@{
        EdgeMin = $null
        StdMin  = $null
        Source  = 'default'
    }
    if ($model.clearN -lt 8 -or $model.blockN -lt 8) { return $t }
    if ($null -eq $model.clearMean -or $null -eq $model.blockMean) { return $t }
    $t.Source = 'learned'
    return $t
}

function Update-Thresholds {
    $script:thr = Get-LearnedThresholds
}

# Sweep the camera across its full range and report which angles are blocked.
# This inspects the scene WITHOUT moving the chassis, so it is immune to the
# motor drift that makes rotation unreliable.
#
# SERVO GEOMETRY: the robot uses a positional servo (MG90S) with 90 = straight
# ahead, matching the Arduino's own models which all call MOTORservo.write(90)
# for centre. The sweep is symmetric about 90 so the forward view is always
# sampled, and the extremes stay inside the mechanical range.
#
# This only works with a POSITIONAL servo. A continuous-rotation servo treats
# the value as a speed, so the camera never settles and every angle measures
# the same drifting view.
function Invoke-ServoSweep {
    # Sweep across the band that actually sees the floor. MEASURED: 40-45 is
    # the only range where the floor fills the measurement window with
    # near/far above 1. Higher angles point at furniture or the ceiling.
    $angles = @(35, 40, 45, 50, 55)
    $results = @()
    foreach ($a in $angles) {
        Send-Cmd 'servo' "$a"
        # A positional servo needs time to travel and settle. 550 ms covers a
        # 60 degree step on an MG90S (0.1 s/60 deg at 4.8 V) with margin for
        # the camera's own auto-exposure to stabilise.
        Start-Sleep -Milliseconds 550
        $f = Grab-Frame "sweep$a"
        if ($f) {
            $band = Measure-FloorBand $f
            if ($band) {
                $blocked = Test-Blocked $band
                $results += [pscustomobject]@{
                    Angle   = $a
                    Blocked = $blocked
                    Edge    = $band.EdgePct
                    Std     = $band.StdDev
                    NearFar = $band.NearFar
                }
            }
            Remove-Item $f -Force -ErrorAction SilentlyContinue
        }
    }
    # Return the servo to the forward-looking position.
    Send-Cmd 'servo' "$ServoCenter"
    Start-Sleep -Milliseconds 400
    return $results
}
#
#   edge density : open floor has tile seams (3-7%), obstacles are smooth (<1%)
#   std dev      : open floor is textured (25-30), obstacles are flat (6-11)
#   near/far     : an obstacle fills the near field, so the ratio drops below 1
function Test-Blocked($band) {
    if ($null -eq $band) { return $true }

    # NEAREST-CENTROID over the learned clusters.
    #
    # The previous version hardcoded the SIGN of every comparison (edge below
    # threshold => blocked, std below threshold => blocked). Measured on this
    # robot on 2026-11-14 (8 frames per class, servo 42), that assumption is
    # backwards:
    #
    #   class   edge%   std    brightness
    #   CLEAR   11.2    29.5   100.7      open floor: bright and smooth
    #   BLOCK   22.7    38.7    61.9      chair legs: dark and busy
    #
    # Open floor has LOWER edge and LOWER std than an obstacle, so the old rule
    # called open floor "blocked" and the robot refused to move. Comparing
    # distances to the two centroids removes the sign assumption entirely.
    #
    # Brightness is only used when the model has it; older models fall back to
    # edge/std, which still separates the classes but with less margin.
    $edgeScale = 11.5
    $stdScale = 9.2
    $meanScale = 38.8

    $dClear = [math]::Pow(($band.EdgePct - $model.clearMean) / $edgeScale, 2) +
              [math]::Pow(($band.StdDev - $model.clearStd) / $stdScale, 2)
    $dBlock = [math]::Pow(($band.EdgePct - $model.blockMean) / $edgeScale, 2) +
              [math]::Pow(($band.StdDev - $model.blockStd) / $stdScale, 2)

    if ($null -ne $model.clearBright -and $null -ne $model.blockBright) {
        $dClear += [math]::Pow(($band.Mean - $model.clearBright) / $meanScale, 2)
        $dBlock += [math]::Pow(($band.Mean - $model.blockBright) / $meanScale, 2)
    }

    $dClear = [math]::Sqrt($dClear)
    $dBlock = [math]::Sqrt($dBlock)

    $script:lastVoteDetail = "dC$([math]::Round($dClear,2))/dB$([math]::Round($dBlock,2))"
    return ($dBlock -lt $dClear)
}

# Grab a frame to a temp file and return the path, or $null on failure.
# Retries once: the first capture after a servo move can time out while the
# camera settles.
function Grab-Frame([string]$tag) {
    $path = Join-Path $OutDir ("tmp-$tag.jpg")
    for ($attempt = 0; $attempt -lt 2; $attempt++) {
        curl.exe --silent --max-time 8 -o $path "http://$Ip/capture?_cb=$(Get-Random)" 2>$null
        if ((Test-Path $path) -and ((Get-Item $path).Length -gt 2000)) { return $path }
        Start-Sleep -Milliseconds 250
    }
    return $null
}

# Measure the floor band. Returns several independent features so the
# decision can use a majority vote instead of one fragile threshold.
#
# IMPORTANT GEOMETRY: the bottom ~20% of the frame is Bobby's own reflective
# black chassis. It is smooth (edge 0%, std ~9) and would be misread as an
# obstacle, so the measurement window stops at 80% height.
#
# The band is also split into LEFT / CENTER / RIGHT thirds. Both distance
# sensors point straight ahead, so a side intrusion would otherwise go
# unnoticed until Bobby drifted into it. The thirds give free side awareness
# from the same frame.
function Measure-FloorBand([string]$path) {
    try {
        $img = [System.Drawing.Image]::FromFile($path)
        $bmp = New-Object System.Drawing.Bitmap($img)
        $w = $bmp.Width; $h = $bmp.Height

        # Floor band: y 55-80% of the frame, middle 70% horizontally.
        $y0 = [int]($h * 0.55); $y1 = [int]($h * 0.80)
        $x0 = [int]($w * 0.15); $x1 = [int]($w * 0.85)
        $nearY = [int]($h * 0.74); $farY = [int]($h * 0.57)

        # Third boundaries for side awareness.
        $third = [int](($x1 - $x0) / 3)
        $xL = $x0 + $third
        $xR = $x0 + 2 * $third

        $sum = 0.0; $sumSq = 0.0; $n = 0
        $nearSum = 0.0; $nearN = 0; $farSum = 0.0; $farN = 0
        $leftSum = 0.0; $leftN = 0; $rightSum = 0.0; $rightN = 0

        for ($y = $y0; $y -lt $y1; $y += 4) {
            for ($x = $x0; $x -lt $x1; $x += 4) {
                $p = $bmp.GetPixel($x, $y)
                $l = 0.299 * $p.R + 0.587 * $p.G + 0.114 * $p.B
                $sum += $l; $sumSq += $l * $l; $n++
                if ($y -ge $nearY) { $nearSum += $l; $nearN++ }
                elseif ($y -le $farY) { $farSum += $l; $farN++ }
                if ($x -lt $xL) { $leftSum += $l; $leftN++ }
                elseif ($x -ge $xR) { $rightSum += $l; $rightN++ }
            }
        }

        # Edge density: luma gradient above a threshold, checked in BOTH the
        # horizontal and vertical directions. Tile seams run diagonally in
        # this room, so a horizontal-only check misses them entirely and the
        # floor reads as a smooth obstacle.
        $edges = 0; $edgeN = 0
        for ($y = $y0; $y -lt $y1; $y += 4) {
            for ($x = $x0 + 4; $x -lt $x1; $x += 4) {
                $c = $bmp.GetPixel($x, $y)
                $lc = 0.299 * $c.R + 0.587 * $c.G + 0.114 * $c.B

                $hpx = $bmp.GetPixel($x - 4, $y)
                $lh = 0.299 * $hpx.R + 0.587 * $hpx.G + 0.114 * $hpx.B

                $vpx = $bmp.GetPixel($x, [math]::Min($y + 4, $h - 1))
                $lv = 0.299 * $vpx.R + 0.587 * $vpx.G + 0.114 * $vpx.B

                if ([math]::Abs($lc - $lh) -gt 14 -or [math]::Abs($lc - $lv) -gt 14) { $edges++ }
                $edgeN++
            }
        }

        $bmp.Dispose(); $img.Dispose()
        if ($n -eq 0 -or $edgeN -eq 0) { return $null }

        $mean = $sum / $n
        $std = [math]::Sqrt([math]::Max(0, ($sumSq / $n) - ($mean * $mean)))
        $nearAvg = if ($nearN -gt 0) { $nearSum / $nearN } else { 0 }
        $farAvg = if ($farN -gt 0) { $farSum / $farN } else { 1 }
        $leftAvg = if ($leftN -gt 0) { $leftSum / $leftN } else { 0 }
        $rightAvg = if ($rightN -gt 0) { $rightSum / $rightN } else { 0 }

        return [pscustomobject]@{
            Mean     = [math]::Round($mean, 1)
            StdDev   = [math]::Round($std, 1)
            EdgePct  = [math]::Round(100 * $edges / $edgeN, 1)
            NearFar  = [math]::Round($nearAvg / ($farAvg + 1), 2)
            LeftMean = [math]::Round($leftAvg, 1)
            RightMean = [math]::Round($rightAvg, 1)
        }
    }
    catch { return $null }
}

# ---------------------------------------------------------------------------
# Rear safety
#
# The camera faces forward and the distance sensors point forward, so nothing
# watches behind Bobby. Every avoid and every unstuck maneuver reverses, which
# means the robot backs up blind. That is the single largest remaining source
# of collisions.
#
# There is no rear sensor, so the only available evidence is:
#   1. The camera's wide view. At 640x480 with a 25 degree lens the frame
#      covers roughly +/-35 degrees, so the outer thirds already see part of
#      the flanks. A blocked outer third is a warning that reversing will
#      scrape something.
#   2. The distance sensors. If something is close in FRONT, reversing is
#      usually safe (we are backing away from it). If the front is wide open
#      but a flank is intruded, reversing is the risky case.
#
# So: allow a short reverse when the front is close (backing away from a known
# hazard), but refuse to reverse when the front is clear AND a flank is
# intruded, because then the reverse is blind into an unknown.
function Test-RearSafe($band, $sideLeft, $sideRight, $frontCm) {
    # Backing away from something we can see in front is the safe case.
    if ($null -ne $frontCm -and $frontCm -ge 0 -and $frontCm -lt $UltrasonicFloorCm) {
        return $true
    }
    # Front is clear. Only reverse if neither flank looks intruded.
    if ($sideLeft -or $sideRight) { return $false }
    return $true
}

# Reverse for a bounded time, but only if the rear is judged safe. Returns
# $true if the reverse actually happened.
function Invoke-SafeReverse([int]$ms, $band, $sideLeft, $sideRight, $frontCm) {
    if (-not (Test-RearSafe $band $sideLeft $sideRight $frontCm)) {
        Write-Log "  rear unsafe (flank intruded, front clear); skipping reverse"
        return $false
    }
    Send-Cmd 'car' '5'
    Start-Sleep -Milliseconds $ms
    Send-Cmd 'car' '3'
    Start-Sleep -Milliseconds 200
    return $true
}
# ---------------------------------------------------------------------------
# Setup + calibration
# ---------------------------------------------------------------------------
Write-Log "=== CAMERA-FIRST EXPLORER START ==="
Write-Log "duration=${DurationMin}min speed=$Speed burst=${BurstMs}ms meanDrop=$MeanDropThreshold stdDrop=$StdDropThreshold"

Send-Cmd 'servo' "$ServoCenter"
Send-Cmd 'speed' "$Speed"
Send-Cmd 'flash' '0'
Send-Cmd 'quality' '10'
Send-Cmd 'fps' '10'
Send-Cmd 'lcd' 'text'
Start-Sleep -Milliseconds 800

$start = Get-Status
if ($null -eq $start) { Write-Log "ABORT: cannot reach $Ip"; exit 1 }
Write-Log "connected: rssi=$($start.rssi) ultrasonic=$($start.ultrasonicCm)cm"

# ---------------------------------------------------------------------------
# Adaptive lighting
# The camera metric compares floor brightness against a baseline, so it needs
# enough light to see the floor at all. Measure ambient brightness with the
# LED off; if the scene is too dark, turn the LED on and re-measure.
# ---------------------------------------------------------------------------
function Measure-Ambient {
    $f = Grab-Frame "amb"
    if (-not $f) { return $null }
    $m = Measure-FloorBand $f
    Remove-Item $f -Force -ErrorAction SilentlyContinue
    return $m
}

$ambient = Measure-Ambient
if (-not $ambient) { Write-Log "ABORT: camera not responding"; exit 1 }
Write-Log "ambient (LED off): mean=$($ambient.Mean) std=$($ambient.StdDev)"

$flashLevel = 0
if ($ambient.Mean -lt $DarkSceneMean) {
    # Too dark for reliable floor detection. Step the LED up until the scene
    # is usable, but never so bright that it washes out the floor texture.
    foreach ($level in 80, 140, 200) {
        Send-Cmd 'flash' "$level"
        Start-Sleep -Milliseconds 700
        $probe = Measure-Ambient
        if ($probe) {
            Write-Log "  LED $level -> mean=$($probe.Mean) std=$($probe.StdDev)"
            if ($probe.Mean -ge $DarkSceneMean) { $flashLevel = $level; break }
        }
        $flashLevel = $level
    }
    Write-Log "scene was dark; using LED at $flashLevel"
}
else {
    Write-Log "scene is bright enough; LED stays off"
}

# Calibrate: average the floor band over a few frames so a single noisy
# capture does not set the baseline. Retries are generous because the first
# capture after a servo move can time out while the camera settles.
$samples = @()
for ($i = 0; $i -lt 6; $i++) {
    $f = Grab-Frame "cal$i"
    if ($f) {
        $m = Measure-FloorBand $f
        if ($m) { $samples += $m }
        Remove-Item $f -Force -ErrorAction SilentlyContinue
    }
    if ($samples.Count -ge 3) { break }
    Start-Sleep -Milliseconds 400
}
if ($samples.Count -eq 0) {
    Write-Log "ABORT: could not calibrate camera after 6 attempts"
    Send-Cmd 'car' '3'
    exit 1
}
$baseEdge = [math]::Round(($samples | Measure-Object -Property EdgePct -Average).Average, 1)
$baseStd = [math]::Round(($samples | Measure-Object -Property StdDev -Average).Average, 1)
$baseNearFar = [math]::Round(($samples | Measure-Object -Property NearFar -Average).Average, 2)
Write-Log "calibrated floor band: edge=$baseEdge% std=$baseStd near/far=$baseNearFar"
Write-Log "  (samples: $(($samples | ForEach-Object { "e$($_.EdgePct)/s$($_.StdDev)/n$($_.NearFar)" }) -join ' '))"

# Resolve the decision thresholds now that the saved model is loaded.
Update-Thresholds
Write-Log "classifier: nearest-centroid over edge/std/brightness (model=$($script:thr.Source))"

# ---------------------------------------------------------------------------
# Side-awareness baseline
#
# The flash LED is not centred on the camera, so one side of the frame is
# naturally darker than the other even on completely open floor. Comparing the
# left/right thirds against the band mean therefore reports a permanent
# "intrusion" on the dim side, which is what made the robot steer constantly.
#
# Instead, measure the natural left/right imbalance once on open floor and
# treat only a departure from THAT as an intrusion.
# ---------------------------------------------------------------------------
$baseLeftDrop = [math]::Round(($samples | ForEach-Object { $_.Mean - $_.LeftMean } | Measure-Object -Average).Average, 1)
$baseRightDrop = [math]::Round(($samples | ForEach-Object { $_.Mean - $_.RightMean } | Measure-Object -Average).Average, 1)
Write-Log "side baseline: leftDrop=$baseLeftDrop rightDrop=$baseRightDrop (natural LED imbalance)"

# ---------------------------------------------------------------------------
# Main loop
# ---------------------------------------------------------------------------
$sw = [Diagnostics.Stopwatch]::StartNew()
$limitSec = $DurationMin * 60
$frameIndex = 0
# Continue numbering from whatever is already in the folder. Each session used
# to restart at f0001, so a multi-session run silently overwrote the previous
# session's frames and only the last ~80 survived. Starting above the highest
# existing index keeps every session's frames.
$existing = @(Get-ChildItem $frameDir -Filter 'f*.jpg' -ErrorAction SilentlyContinue)
if ($existing.Count -gt 0) {
    $maxIdx = 0
    foreach ($e in $existing) {
        if ($e.BaseName -match '^f(\d+)$') {
            $n = [int]$matches[1]
            if ($n -gt $maxIdx) { $maxIdx = $n }
        }
    }
    $frameIndex = $maxIdx
    Write-Log "continuing frame numbering from f$('{0:D4}' -f ($frameIndex + 1)) ($($existing.Count) existing)"
}
$lastFrameAt = 0
$lastLcdAt = -999
$lastLogAt = -999
$totalForward = 0
$totalAvoid = 0
$totalSteer = 0
$totalUnstuck = 0
$totalBlind = 0
$totalRearBlocked = 0
$stuckStreak = 0
$lastMoveTof = $null
$lastMoveUs = $null
$lastSteerAt = -999
$usHistory = @()
# Last ultrasonic reading that passed the validity check. Retained so a single
# missed telemetry packet does not blind the robot when the ToF is absent.
$lastGoodUsCm = -1
# Counts how often a stale ultrasonic reading was reused. Surfaced in the log so
# a flaky link is visible rather than silently masked.
$usStaleReuse = 0
$script:lastLcdState = ''
$script:lastLcdThought = ''

try {
    while ($sw.Elapsed.TotalSeconds -lt $limitSec) {

        # ---- PERCEIVE ----
        $frame = Grab-Frame "live"
        $band = if ($frame) { Measure-FloorBand $frame } else { $null }
        $status = Get-Status

        # Sensor ages are uint32 on the ESP32 and use 0xFFFFFFFF for "never
        # received". Casting that straight to [int] throws, so clamp first.
        $usCm = if ($status) { [int]$status.ultrasonicCm } else { -1 }
        $usAge = if ($status) { ConvertTo-AgeMs $status.ultrasonicAgeMs } else { -1 }
        $tofCm = if ($status) { [int]$status.tofCm } else { -1 }
        $tofAge = if ($status) { ConvertTo-AgeMs $status.tofAgeMs } else { -1 }

        # Camera verdict, used only as a tie-breaker.
        $camBlocked = $false
        $camDetail = 'no frame'
        if ($band) {
            $camBlocked = Test-Blocked $band
            $camDetail = "e$($band.EdgePct)/s$($band.StdDev)/n$($band.NearFar)"
        }

        # ---- SENSOR VALIDITY ----
        # iToF (VL53L0X) is PRIMARY: it measures reflected light, so it never
        # returns an ambiguous "no echo" for absorbing surfaces. 255 means
        # "beyond range", which for a 45 cm threshold means clear.
        $tofValid = ($tofCm -ge 0) -and ($tofAge -ge 0) -and ($tofAge -lt 1000)

        # Ultrasonic is SECONDARY: longer reach but ambiguous at 255.
        #
        # A single stale reading must not blind the robot. The ESP32 reports
        # ultrasonicAgeMs, and the Arduino sends at 2 Hz, so an age under
        # 1500 ms is normal. But if the ToF is absent entirely, the ultrasonic
        # is the ONLY sensor, and one missed packet would otherwise halt the
        # robot. So when the ToF is not present, the ultrasonic age window is
        # widened and the last known good reading is retained.
        $tofPresent = ($tofAge -ge 0) -and ($tofAge -lt 1000)
        $usAgeLimit = if ($tofPresent) { 1500 } else { 4000 }
        $usValid = ($usCm -ge 0) -and ($usCm -lt 255) -and ($usAge -ge 0) -and ($usAge -lt $usAgeLimit)
        if ($usValid) {
            $usHistory += $usCm
            if ($usHistory.Count -gt 3) { $usHistory = $usHistory[-3..-1] }
            $lastGoodUsCm = $usCm
        }
        $usMedian = if ($usHistory.Count -gt 0) {
            ($usHistory | Sort-Object)[[int][math]::Floor($usHistory.Count / 2)]
        } else { -1 }

        # If the ultrasonic is momentarily stale but we have a recent reading,
        # keep using it rather than declaring the robot blind. This only applies
        # when the ToF is absent, because with a working ToF there is no need to
        # trust a stale secondary sensor.
        if (-not $usValid -and -not $tofPresent -and $lastGoodUsCm -ge 0) {
            $usMedian = $lastGoodUsCm
            $usValid = $true
            $usStaleReuse++
        }

        # ---- SIDE AWARENESS (option 4) ----
        # Both distance sensors point straight ahead, so a side intrusion
        # would go unnoticed until Bobby drifted into it. The camera's wide
        # view already covers the flanks, so compare the left and right thirds
        # of the floor band against the centre.
        #
        # A side is "intruded" when its mean luma is much darker than the
        # overall band, which is what a nearby object looks like.
        $sideLeft = $false
        $sideRight = $false
        $sideDetail = ''
        if ($band) {
            # Compare against the calibrated natural imbalance, not against the
            # band mean: the off-centre LED makes one side permanently darker.
            $leftDrop = ($band.Mean - $band.LeftMean) - $baseLeftDrop
            $rightDrop = ($band.Mean - $band.RightMean) - $baseRightDrop
            $sideLeft = $leftDrop -ge $SideDropThreshold
            $sideRight = $rightDrop -ge $SideDropThreshold
            if ($sideLeft -or $sideRight) {
                $sideDetail = "$(if ($sideLeft) { 'L' })$(if ($sideRight) { 'R' })"
            }
        }

        # ---- DECIDE: iToF primary, ultrasonic secondary, camera tie-break ----
        #
        #   tof < 45cm                    -> BLOCKED  (primary, trustworthy)
        #   tof beyond range + us < 45cm  -> BLOCKED  (secondary catches it)
        #   tof beyond range + us 255     -> camera decides
        #   tof beyond range + us clear   -> CLEAR
        #   tof invalid (sensor absent)   -> fall back to ultrasonic only
        #
        #   CAMERA VETO: the camera sees the floor band, which the distance
        #   sensors cannot. A dark/busy band with both sensors reporting clear
        #   is the classic absorbing-obstacle signature (rope posts, pet fur,
        #   soft furnishings swallow the ultrasonic echo and sit below the
        #   ToF's range gate). The camera therefore gets a veto whenever it
        #   judges the band blocked, not only when both sensors are blind.
        $action = 'forward'
        $reason = ''
        $thought = ''

        # The closest trustworthy reading, used for the slow-approach band.
        $frontCm = -1
        if ($tofValid -and $tofCm -lt 255) { $frontCm = $tofCm }
        elseif ($usValid -and $usMedian -lt 255) { $frontCm = $usMedian }

        if (-not $tofValid -and -not $usValid) {
            $action = 'stop'
            $reason = 'no distance sensor'
            $thought = 'sensors blind'
        }
        elseif ($tofValid -and $tofCm -lt $UltrasonicFloorCm) {
            # Primary sensor says something is close. Trust it.
            $action = 'avoid'
            $reason = "tof $($tofCm)cm"
            $thought = "tof $($tofCm)cm"
        }
        elseif ($usValid -and $usMedian -lt $UltrasonicFloorCm) {
            # iToF is beyond range but the ultrasonic sees something close.
            $action = 'avoid'
            $reason = "us $($usMedian)cm"
            $thought = "us $($usMedian)cm"
        }
        elseif ($camBlocked) {
            # CAMERA VETO: both distance sensors report clear, but the floor
            # band looks blocked. This is the absorbing-obstacle case, and it
            # is also what a low lip or rug edge looks like — anything the
            # ultrasonic echoes over and the ToF gates out. The camera is the
            # only sensor that can see it, so it wins.
            $action = 'avoid'
            $reason = "cam veto $camDetail"
            $thought = 'cam blocked'
        }
        elseif ($tofValid -and $tofCm -eq 255 -and $usCm -eq 255) {
            # Both report nothing in range and the camera agrees: creep rather
            # than drive at full speed, because "no echo" is not "clear".
            $action = 'probe'
            $reason = "both 255 + cam clear"
            $thought = 'probing'
        }
        elseif (-not $tofValid -and $usCm -eq 255) {
            # iToF is absent AND the ultrasonic reports no echo. 255 does NOT
            # mean clear: rope posts, pet fur and soft furnishings absorb the
            # echo. With no primary sensor to disambiguate, the camera is the
            # only evidence left, so creep rather than drive at full speed.
            $action = 'probe'
            $reason = 'us 255 + cam clear'
            $thought = 'probing'
        }
        else {
            $action = 'forward'
            $reason = if ($tofValid) { "tof $($tofCm)cm" } else { "us $($usMedian)cm" }
            $thought = if ($tofValid -and $tofCm -lt 255) { "clear $($tofCm)cm" } else { 'clear' }

            # Side intrusion while the front is clear: steer away rather than
            # driving straight into the flank hazard. The motors cannot
            # strafe, so a brief turn is the only lateral response available.
            #
            # A cooldown stops this from firing on consecutive iterations: one
            # steer already changes the view, so re-steering immediately just
            # spins the robot in circles without making progress.
            $steerReady = ($sw.Elapsed.TotalSeconds - $lastSteerAt) -ge $SteerCooldownSec
            if ($steerReady -and $sideLeft -and -not $sideRight) {
                $action = 'steerRight'
                $reason = "side L $sideDetail"
                $thought = 'side left'
            }
            elseif ($steerReady -and $sideRight -and -not $sideLeft) {
                $action = 'steerLeft'
                $reason = "side R $sideDetail"
                $thought = 'side right'
            }
            elseif ($sideLeft -and $sideRight) {
                # Both flanks tight: treat as blocked and back out.
                $action = 'avoid'
                $reason = "both sides $sideDetail"
                $thought = 'narrow gap'
            }
        }

        # ---- SLOW APPROACH ----
        # Inside the slow band the burst is halved before the hard stop at
        # UltrasonicFloorCm. The new motors are fast enough that a full burst
        # from 80 cm can carry the robot into an obstacle before the next
        # perception cycle; halving the burst gives the correction time to land.
        # A probe burst is already short, so it is not reduced further.
        if (($action -eq 'forward') -and ($frontCm -ge 0) -and ($frontCm -lt $SlowApproachCm)) {
            $thought = "slow $($frontCm)cm"
        }

        # ---- FREQUENT FLOOR CHECK ----
        # Every few moves, sweep the camera across its full range and confirm
        # the floor is clear ahead. This catches obstacles that are off to one
        # side but would be hit after a drift, and it costs no chassis motion
        # so it is immune to the motor drift.
        if ($action -eq 'forward' -and ($totalForward -gt 0) -and ($totalForward % $SweepEveryMoves -eq 0)) {
            Set-LcdIfChanged 'SCAN   ' 'floor check'
            $sweep = Invoke-ServoSweep
            $blockedAngles = @($sweep | Where-Object { $_.Blocked })
            $sweepText = ($sweep | ForEach-Object { if ($_.Blocked) { "X$($_.Angle)" } else { "$($_.Angle)" } }) -join ' '
            Write-Log "  floor check: $sweepText"

            if ($blockedAngles.Count -ge 3) {
                # Most of the view is blocked: turn rather than drive.
                $action = 'avoid'
                $reason = "sweep $($blockedAngles.Count)/$($sweep.Count) blocked"
                $thought = 'view blocked'
            }
            elseif ($blockedAngles.Count -ge 1) {
                # Something is visible off to one side. Note it but continue,
                # since the forward view itself was clear.
                $thought = "side $($blockedAngles[0].Angle)"
            }
        }

        # ---- STUCK DETECTION ----
        # The sensors can all report "clear" while the robot is physically
        # unable to move: a wheel jammed on a rug edge, a caster caught in a
        # threshold, a motor stalled against a low lip the sensors cannot see,
        # or the weak right motor failing to overcome friction.
        #
        # The only reliable evidence of movement is a change in the distance
        # readings. If we commanded forward motion several times and neither
        # distance sensor changed appreciably, we are stuck even though
        # nothing is "blocked".
        #
        # A distance change of at least StuckMoveCm counts as real movement.
        $stuckNow = $false
        if ($action -eq 'forward' -or $action -eq 'probe') {
            if ($null -ne $lastMoveTof -and $tofValid -and $tofCm -lt 255) {
                $delta = [math]::Abs($tofCm - $lastMoveTof)
                if ($delta -ge $StuckMoveCm) {
                    $stuckStreak = 0
                } else {
                    $stuckStreak++
                }
            }
            elseif ($null -ne $lastMoveUs -and $usValid) {
                $delta = [math]::Abs($usMedian - $lastMoveUs)
                if ($delta -ge $StuckMoveCm) {
                    $stuckStreak = 0
                } else {
                    $stuckStreak++
                }
            }

            if ($stuckStreak -ge $StuckBursts) {
                $stuckNow = $true
                $action = 'unstuck'
                $reason = "no movement x$stuckStreak"
                $thought = 'stuck!'
            }
        }

        # ---- ACT ----
        if ($action -eq 'forward' -or $action -eq 'probe') {
            $state = if ($action -eq 'probe') { 'PROBE  ' } else { 'EXPLORE' }
            Set-LcdIfChanged $state $thought

            # A probe is a shorter, slower creep: we are moving on camera
            # evidence alone, so cover less ground before re-checking.
            $burst = if ($action -eq 'probe') { [int]($BurstMs * 0.5) } else { $BurstMs }

            # Slow-approach band: inside SlowApproachCm the burst is halved so
            # the robot covers less ground before the next perception cycle.
            # The new motors are fast; a full burst from 80 cm can carry the
            # chassis into the obstacle the sensors already see.
            if ($action -eq 'forward' -and ($frontCm -ge 0) -and ($frontCm -lt $SlowApproachCm)) {
                $burst = [int]($burst * 0.5)
            }

            # Record the distance before moving so the next iteration can tell
            # whether the robot actually travelled.
            if ($tofValid -and $tofCm -lt 255) { $lastMoveTof = $tofCm }
            if ($usValid) { $lastMoveUs = $usMedian }

            Send-Cmd 'car' '1'
            Start-Sleep -Milliseconds $burst
            Send-Cmd 'car' '3'
            Start-Sleep -Milliseconds 200
            $totalForward++

            # LEARN: after driving, look again. If the floor band is still
            # healthy, this is a confirmed "clear" example.
            $after = Grab-Frame "after"
            if ($after) {
                $afterBand = Measure-FloorBand $after
                if ($afterBand) {
                    $stillClear = -not (Test-Blocked $afterBand)
                    if ($stillClear) {
                        Update-Cluster 'clear' $afterBand.EdgePct $afterBand.StdDev $afterBand.Mean
                    } else {
                        Update-Cluster 'block' $afterBand.EdgePct $afterBand.StdDev $afterBand.Mean
                    }
                }
                Remove-Item $after -Force -ErrorAction SilentlyContinue
            }
        }
        elseif ($action -eq 'unstuck') {
            # Sensors say clear but the robot is not moving. Escalate through
            # progressively more forceful maneuvers, because a jammed wheel
            # often needs a jolt rather than a gentle nudge.
            Set-LcdIfChanged 'UNSTUCK' $thought
            Write-Log "  UNSTUCK: no movement for $stuckStreak bursts, escalating"

            $totalUnstuck++
            $level = $totalUnstuck % 4

            if ($level -eq 0) {
                # Level 1: reverse hard, then forward hard. Rocking frees a
                # wheel caught on a lip or rug edge. The reverse is gated on
                # rear safety like every other reverse.
                Send-Cmd 'speed' '180'
                $null = Invoke-SafeReverse 600 $band $sideLeft $sideRight $tofCm
                Send-Cmd 'car' '1'
                Start-Sleep -Milliseconds 600
                Send-Cmd 'car' '3'
                Send-Cmd 'speed' "$Speed"
            }
            elseif ($level -eq 1) {
                # Level 2: spin in place both ways to break static friction.
                Send-Cmd 'speed' '180'
                Send-Cmd 'car' '15'
                Start-Sleep -Milliseconds 700
                Send-Cmd 'car' '3'
                Start-Sleep -Milliseconds 200
                Send-Cmd 'car' '10'
                Start-Sleep -Milliseconds 700
                Send-Cmd 'car' '3'
                Send-Cmd 'speed' "$Speed"
            }
            elseif ($level -eq 2) {
                # Level 3: crab diagonally. A pure forward burst stalls against
                # the same obstruction, but a diagonal drives two wheels
                # forward and two sideways, so the chassis slides off the lip
                # instead of pushing into it. All four diagonals are tried
                # because the weak right motor makes them unequal.
                Send-Cmd 'speed' '180'
                foreach ($diag in '6', '7', '8', '9') {
                    Send-Cmd 'car' $diag
                    Start-Sleep -Milliseconds 550
                    Send-Cmd 'car' '3'
                    Start-Sleep -Milliseconds 150
                }
                Send-Cmd 'speed' "$Speed"
            }
            else {
                # Level 4: full escape — back off and turn to a new heading.
                # The reverse is gated on rear safety; if it is refused, the
                # spin alone still changes heading, which is the useful part.
                Send-Cmd 'speed' '180'
                $null = Invoke-SafeReverse 900 $band $sideLeft $sideRight $tofCm
                Send-Cmd 'car' '15'
                Start-Sleep -Milliseconds 900
                Send-Cmd 'car' '3'
                Send-Cmd 'speed' "$Speed"
            }

            Start-Sleep -Milliseconds 300
            $stuckStreak = 0
            $lastMoveTof = $null
            $lastMoveUs = $null
        }
        elseif ($action -eq 'stop') {
            # Both distance sensors are blind (no telemetry, or stale). Driving
            # on camera evidence alone is unsafe, and the previous code fell
            # through to the avoid branch, which performed a full reverse-and-
            # turn escape on every iteration while blind. Hold still and wait
            # for the sensors to come back.
            Set-LcdIfChanged 'BLIND  ' $thought
            Send-Cmd 'car' '3'
            Start-Sleep -Milliseconds 400
            $totalBlind++
        }
        elseif ($action -eq 'steerRight' -or $action -eq 'steerLeft') {
            # A side is intruded but the front is clear. The motors cannot
            # strafe, so the only lateral response is a brief turn away from
            # the hazard, then continue forward.
            Set-LcdIfChanged 'STEER  ' $thought
            $turn = if ($action -eq 'steerRight') { '10' } else { '15' }
            Send-Cmd 'car' $turn
            Start-Sleep -Milliseconds ([int]($SpinMs * 0.6))
            Send-Cmd 'car' '3'
            Start-Sleep -Milliseconds 250

            # Then a short forward burst so progress continues.
            Send-Cmd 'car' '1'
            Start-Sleep -Milliseconds $BurstMs
            Send-Cmd 'car' '3'
            Start-Sleep -Milliseconds 200
            $totalForward++
            $totalSteer++
            $lastSteerAt = $sw.Elapsed.TotalSeconds
        }
        else {
            Set-LcdIfChanged 'AVOID  ' $thought
            Send-Cmd 'car' '3'
            Start-Sleep -Milliseconds 200

            # LEARN: only record a blocked example when the CAMERA judged this
            # band blocked. An avoid triggered by a distance sensor says
            # nothing about what the floor band looks like, and recording it
            # anyway is what polluted the block cluster until blockMean rose
            # above clearMean and inverted the discriminator.
            if ($band -and $camBlocked) { Update-Cluster 'block' $band.EdgePct $band.StdDev $band.Mean }

            # ---- ESCAPE: reverse a little, then turn away ----
            # Backing off first gives clearance so the turn does not scrape
            # whatever is in front. The reverse is gated on rear safety: with
            # no rear sensor, backing up blind is how the robot collides.
            #
            # The turn direction alternates. Always turning left made the robot
            # orbit the same corner repeatedly; alternating breaks that loop.
            # Odd avoids use an arc (car=2 / car=4) instead of a spin
            # (car=15): an arc covers ground while turning, so it leaves the
            # hazard faster than a spin in place that ends up facing the same
            # wall.
            $reversed = Invoke-SafeReverse $ReverseMs $band $sideLeft $sideRight $tofCm
            if (-not $reversed) {
                # Could not back off safely, so turn in place instead. A spin
                # needs no clearance behind.
                $totalRearBlocked++
            }
            Start-Sleep -Milliseconds 250

            $useArc = ($totalAvoid % 2) -eq 1
            if ($useArc) {
                # Alternate the arc direction as well, so a corner is not
                # always taken the same way.
                $arc = if (($totalAvoid % 4) -eq 1) { '2' } else { '4' }
                Send-Cmd 'car' $arc
                Start-Sleep -Milliseconds ([int]($SpinMs * 1.4))
            }
            else {
                Send-Cmd 'car' '15'
                Start-Sleep -Milliseconds $SpinMs
            }
            Send-Cmd 'car' '3'
            Start-Sleep -Milliseconds 350

            $totalAvoid++
        }

        Save-Model

        # ---- keep the interesting frames ----
        if ($frame -and (($sw.Elapsed.TotalSeconds - $lastFrameAt) -ge $FrameEverySec -or $action -eq 'avoid')) {
            $lastFrameAt = $sw.Elapsed.TotalSeconds
            $frameIndex++
            $keep = Join-Path $frameDir ("f{0:D4}.jpg" -f $frameIndex)
            Move-Item -Path $frame -Destination $keep -Force -ErrorAction SilentlyContinue
        }
        elseif ($frame) {
            Remove-Item $frame -Force -ErrorAction SilentlyContinue
        }

        # Periodic status refresh so the LCD also shows progress counters.
        if (($sw.Elapsed.TotalSeconds - $lastLcdAt) -ge $LcdEverySec) {
            $lastLcdAt = $sw.Elapsed.TotalSeconds
            $state = if ($action -eq 'forward') { 'EXPLORE' } else { 'AVOID  ' }
            Set-Lcd $state ("f$totalForward a$totalAvoid")
        }

        if (($sw.Elapsed.TotalSeconds - $lastLogAt) -ge 20) {
            $lastLogAt = $sw.Elapsed.TotalSeconds
            $learned = if ($model.clearN -ge 3 -and $model.blockN -ge 3) {
                "clear(e$($model.clearMean)/s$($model.clearStd)/b$($model.clearBright)) block(e$($model.blockMean)/s$($model.blockStd)/b$($model.blockBright)) model=$($script:thr.Source)"
            } else { "learning ($($model.clearN) clear / $($model.blockN) block)" }
            Write-Log ("t={0,5:N0}s {1,-8} {2,-24} fwd={3} avoid={4} steer={5} stuck={6} blind={7} rearX={8} usReuse={9} | {10}" -f `
                $sw.Elapsed.TotalSeconds, $action, $reason, $totalForward, $totalAvoid, $totalSteer, $totalUnstuck, $totalBlind, $totalRearBlocked, $usStaleReuse, $learned)
        }
    }
}
finally {
    Send-Cmd 'car' '3'
    Send-Cmd 'speed' '240'
    Set-Lcd 'DONE   ' 'run complete'
    Save-Model
    Write-Log "=== END: fwd=$totalForward avoid=$totalAvoid steer=$totalSteer stuck=$totalUnstuck blind=$totalBlind rearX=$totalRearBlocked usReuse=$usStaleReuse frames=$frameIndex ==="
    Write-Log "learned: clear(m=$($model.clearMean) s=$($model.clearStd) n=$($model.clearN)) block(m=$($model.blockMean) s=$($model.blockStd) n=$($model.blockN))"
    Write-Log "elapsed=$([math]::Round($sw.Elapsed.TotalMinutes,1)) min"
}

