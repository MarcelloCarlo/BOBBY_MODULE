# Bobby live-stream explorer
#
# Drives the robot using a CONTINUOUS MJPEG stream rather than one capture per
# decision. This is the pre-emptive avoidance the user asked for: the camera is
# analysed many times per second, so an obstacle is seen while there is still
# time to steer around it instead of stopping at it.
#
# WHY THIS IS BETTER THAN bobby-cam-explore.ps1
#   The older explorer does: capture (200-400 ms) -> analyse -> decide -> move.
#   At speed 150 the robot covers ~15 cm during one capture, so by the time the
#   decision is made the obstacle is already close. This script keeps a stream
#   open and analyses frames as they arrive, so the decision uses a frame that
#   is at most ~100 ms old.
#
#   It also keeps a short history of frames, so it can tell the difference
#   between "something is there" and "something is GETTING CLOSER". A closing
#   obstacle is what actually needs pre-emptive action.
#
# ARCHITECTURE
#   - One background job reads the MJPEG stream and writes the newest frame to
#     a shared file. A job is used because PowerShell cannot read a socket and
#     drive the robot in the same thread without one starving the other.
#   - The main loop reads that file, measures it, decides, and commands motors.
#   - The ultrasonic is still used as a hard backstop: if it reports something
#     very close, the robot stops regardless of what the camera thinks.
#
# USAGE
#   .\bobby-live-explore.ps1 -DurationMin 10
#   .\bobby-live-explore.ps1 -DurationMin 30 -Speed 130 -SeedModel ..\runs\learn-seed.json

param(
    [string]$Ip = '192.168.254.105',
    [int]$StreamPort = 81,
    [int]$DurationMin = 10,
    [int]$Speed = 150,
    # Camera angle. MEASURED on this robot (2026-11-14) by sweeping the servo
    # while stationary on open floor and inspecting the frames:
    #
    #   servo  edge%   std    near/far   what the camera sees
    #    40    33.8   25.1    1.23       floor fills the lower frame  <- BEST
    #    45    33.8   25.2    1.23       floor fills the lower frame  <- BEST
    #    50    32.6   26.7    0.87       floor + furniture legs
    #    55    30.8   28.3    1.25       floor + furniture legs
    #    60    25.3   26.3    0.88       desk and a person
    #    70    21.8   25.5    0.88       desk and a person
    #    80    16.4   29.1    0.59       ceiling
    #    90    13.2   23.3    0.68       ceiling
    #
    # 40-45 is the only band where the floor fills the measurement window with
    # near/far above 1 (near field brighter than far, i.e. looking down at the
    # floor). Higher angles point at furniture or the ceiling, which read as
    # "blocked" and make the robot refuse to move.
    [int]$ServoCenter = 42,
    [int]$BurstMs = 250,
    [int]$SpinMs = 450,
    [int]$ReverseMs = 350,
    [int]$StopCm = 35,
    [int]$SlowCm = 60,
    [double]$ClosingThreshold = 0.15,
    [int]$SteerCooldownSec = 3,
    [string]$SeedModel = "",
    [string]$OutDir = ""
)

$ErrorActionPreference = 'Continue'
Add-Type -AssemblyName System.Drawing

if ([string]::IsNullOrWhiteSpace($OutDir)) {
    $repoRoot = Split-Path $PSScriptRoot -Parent
    $OutDir = Join-Path $repoRoot ("runs\live-" + (Get-Date).ToString('yyyy-MM-dd-HHmm'))
}
New-Item -ItemType Directory -Path $OutDir -Force | Out-Null
$logPath = Join-Path $OutDir 'live.log'
$frameDir = Join-Path $OutDir 'frames'
New-Item -ItemType Directory -Path $frameDir -Force | Out-Null
$streamDir = Join-Path $OutDir 'stream'
New-Item -ItemType Directory -Path $streamDir -Force | Out-Null

function Write-Log([string]$line) {
    $entry = "$((Get-Date).ToString('HH:mm:ss'))  $line"
    Write-Output $entry
    Add-Content -Path $logPath -Value $entry
}

function Send-Cmd([string]$var, [string]$val) {
    curl.exe --silent --max-time 2 -o NUL "http://$Ip/control?var=$var&val=$val" 2>$null
}

function Get-Status {
    try { return Invoke-RestMethod -Uri "http://$Ip/status" -TimeoutSec 3 }
    catch { return $null }
}

# Push a two-line status to the LCD.
#
# The Arduino's lcdRender() splits the payload at a FIXED offset of 16 chars
# and space-pads both lines; it does not look for a newline. The ESP32's
# handleLcdTextCmd() also replaces every char outside 32..126 with a space, so
# a "\n" separator would be silently turned into a space and shift line 2 one
# column to the right. Send exactly 32 printable chars, no separator.
#
# Only sent when the text changes, to avoid spamming the serial link.
function Set-Lcd([string]$state, [string]$detail) {
    $row1 = ("AI MODE  " + $state)
    if ($row1.Length -gt 16) { $row1 = $row1.Substring(0, 16) }
    $row1 = $row1.PadRight(16)
    $row2 = $detail
    if ($row2.Length -gt 16) { $row2 = $row2.Substring(0, 16) }
    $row2 = $row2.PadRight(16)
    $text = $row1 + $row2
    if ($text -eq $script:lastLcdText) { return }
    $script:lastLcdText = $text
    $enc = [uri]::EscapeDataString($text)
    curl.exe --silent --max-time 3 -o NUL "http://$Ip/control?var=lcdtext&val=$enc" 2>$null
}

# ---------------------------------------------------------------------------
# Learned model
#
# Centroids for the two classes, in the feature space Measure-Frame produces.
# Defaults below are MEASURED on this robot (2026-11-14, 8 frames per class,
# servo 42, under the dining table):
#
#   class   edge%        std          mean
#   CLEAR   11.2 (11.1-11.4)  29.5 (29.2-29.6)  100.7 (100.5-101.0)
#   BLOCK   22.7 (22.3-23.3)  38.7 (38.2-39.3)   61.9 ( 60.9- 62.3)
#
# Open floor is BRIGHT and SMOOTH; chair legs are DARK and BUSY. Both classes
# are tightly clustered, so nearest-centroid separates them with a wide margin.
# ---------------------------------------------------------------------------
$clearEdge = 11.2; $clearStd = 29.5; $clearMean = 100.7
$blockEdge = 22.7; $blockStd = 38.7; $blockMean = 61.9

# Per-feature scales so the three features contribute comparably. These are
# roughly the observed class separations; a feature that does not separate the
# classes gets a large scale and therefore little influence.
$edgeScale = 11.5
$stdScale = 9.2
$meanScale = 38.8

$modelSource = 'measured defaults (2026-11-14)'

$candidates = @()
if ($SeedModel) { $candidates += $SeedModel }
$candidates += (Join-Path $OutDir 'learn.json')
$repoRoot2 = Split-Path $PSScriptRoot -Parent
$candidates += (Join-Path $repoRoot2 'runs\learn-seed.json')

foreach ($c in $candidates) {
    if (-not (Test-Path $c)) { continue }
    try {
        $m = Get-Content -Raw $c | ConvertFrom-Json
        # Require the centroid fields; older models only stored edge/std and
        # cannot be used by the nearest-centroid classifier.
        if ($null -eq $m.clearEdge -or $null -eq $m.blockEdge -or
            $null -eq $m.clearMean -or $null -eq $m.blockMean) { continue }
        if ($m.clearN -lt 8 -or $m.blockN -lt 8) { continue }

        $clearEdge = [double]$m.clearEdge; $clearStd = [double]$m.clearStd; $clearMean = [double]$m.clearMean
        $blockEdge = [double]$m.blockEdge; $blockStd = [double]$m.blockStd; $blockMean = [double]$m.blockMean
        if ($null -ne $m.edgeScale) { $edgeScale = [double]$m.edgeScale }
        if ($null -ne $m.stdScale) { $stdScale = [double]$m.stdScale }
        if ($null -ne $m.meanScale) { $meanScale = [double]$m.meanScale }
        $modelSource = "learned from $c"
        break
    }
    catch { }
}

# ---------------------------------------------------------------------------
# Frame measurement - same geometry as the explorer so numbers are comparable.
# ---------------------------------------------------------------------------
function Measure-Frame([string]$path) {
    try {
        $img = [System.Drawing.Image]::FromFile($path)
        $bmp = New-Object System.Drawing.Bitmap($img)
        $w = $bmp.Width; $h = $bmp.Height

        $y0 = [int]($h * 0.55); $y1 = [int]($h * 0.80)
        $x0 = [int]($w * 0.15); $x1 = [int]($w * 0.85)
        $nearY = [int]($h * 0.74); $farY = [int]($h * 0.57)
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
            Mean      = [math]::Round($mean, 1)
            StdDev    = [math]::Round($std, 1)
            EdgePct   = [math]::Round(100 * $edges / $edgeN, 1)
            NearFar   = [math]::Round($nearAvg / ($farAvg + 1), 2)
            LeftMean  = [math]::Round($leftAvg, 1)
            RightMean = [math]::Round($rightAvg, 1)
        }
    }
    catch { return $null }
}

function Test-Blocked($band) {
    if ($null -eq $band) { return $true }

    # Nearest-centroid over the features the model actually stores.
    #
    # The previous version hardcoded the SIGN of every comparison (edge below
    # threshold => blocked, std below threshold => blocked). That assumption is
    # wrong for this robot: measured on 2026-11-14, open floor reads LOW edge
    # (11.2%) and HIGH brightness (mean 100.7), while chair legs read HIGH edge
    # (22.7%) and LOW brightness (mean 61.9). The old rule therefore called
    # open floor "blocked" and refused to move.
    #
    # Comparing distances to the two learned centroids removes the sign
    # assumption entirely, so the same code works whether the environment makes
    # obstacles brighter or darker than the floor.
    $dClear = [math]::Sqrt(
        [math]::Pow(($band.EdgePct - $clearEdge) / $edgeScale, 2) +
        [math]::Pow(($band.StdDev - $clearStd) / $stdScale, 2) +
        [math]::Pow(($band.Mean - $clearMean) / $meanScale, 2))
    $dBlock = [math]::Sqrt(
        [math]::Pow(($band.EdgePct - $blockEdge) / $edgeScale, 2) +
        [math]::Pow(($band.StdDev - $blockStd) / $stdScale, 2) +
        [math]::Pow(($band.Mean - $blockMean) / $meanScale, 2))

    $script:lastWhy = "dC$([math]::Round($dClear,2))/dB$([math]::Round($dBlock,2))"
    return ($dBlock -lt $dClear)
}

# ---------------------------------------------------------------------------
# Stream reader job
#
# Runs in a separate process so socket reads never block motor commands. Each
# frame is written to its own numbered file in $FrameDir; the main loop reads
# the highest number, so there is no shared-file lock conflict.
# ---------------------------------------------------------------------------
$readerScript = {
    param($Ip, $Port, $FrameDir)

    $client = New-Object System.Net.Sockets.TcpClient
    try { $client.Connect($Ip, $Port) } catch { return }
    $stream = $client.GetStream()
    $stream.ReadTimeout = 5000

    $req = [System.Text.Encoding]::ASCII.GetBytes("GET /stream HTTP/1.0`r`nHost: $Ip`r`n`r`n")
    $stream.Write($req, 0, $req.Length)

    # Skip HTTP headers.
    $b = New-Object byte[] 1
    $tail = 0
    while ($true) {
        if ($stream.Read($b, 0, 1) -le 0) { $client.Close(); return }
        if ($b[0] -eq 10) { $tail++ } elseif ($b[0] -eq 13) { } else { $tail = 0 }
        if ($tail -ge 2) { break }
    }

    $body = New-Object System.Collections.Generic.List[byte]
    $buf = New-Object byte[] 8192
    $seq = 0

    # Each frame is written to its OWN numbered file. The main loop reads the
    # highest number and never touches a file the reader is writing, so there
    # is no lock conflict. A shared "newest.jpg" was tried first and failed:
    # Image::FromFile holds the file open, so the reader's Move-Item onto it
    # silently failed and the frame never updated.
    while ($true) {
        $n = 0
        try { $n = $stream.Read($buf, 0, $buf.Length) } catch { break }
        if ($n -le 0) { break }
        for ($i = 0; $i -lt $n; $i++) { $body.Add($buf[$i]) }

        $start = -1; $end = -1
        for ($i = 0; $i -lt $body.Count - 1; $i++) {
            if ($body[$i] -eq 0xFF -and $body[$i+1] -eq 0xD8) { $start = $i; break }
        }
        if ($start -lt 0) { if ($body.Count -gt 2000000) { $body.Clear() }; continue }
        for ($i = $start + 2; $i -lt $body.Count - 1; $i++) {
            if ($body[$i] -eq 0xFF -and $body[$i+1] -eq 0xD9) { $end = $i + 1; break }
        }
        if ($end -lt 0) { if ($body.Count -gt 2000000) { $body.Clear() }; continue }

        $jpeg = $body.GetRange($start, $end - $start + 1).ToArray()
        $body.RemoveRange(0, $end + 1)

        $seq++
        $path = Join-Path $FrameDir ("frame-{0:D6}.jpg" -f $seq)
        try { [System.IO.File]::WriteAllBytes($path, $jpeg) } catch { }

        # Keep only the newest few so the folder does not grow without bound.
        if (($seq % 20) -eq 0) {
            Get-ChildItem $FrameDir -Filter 'frame-*.jpg' -ErrorAction SilentlyContinue |
                Sort-Object Name |
                Select-Object -SkipLast 5 |
                Remove-Item -Force -ErrorAction SilentlyContinue
        }
    }

    try { $stream.Close() } catch { }
    try { $client.Close() } catch { }
}

# ---------------------------------------------------------------------------
# Setup
# ---------------------------------------------------------------------------
Write-Log "=== LIVE-STREAM EXPLORER START ==="
Write-Log "duration=${DurationMin}min speed=$Speed servo=$ServoCenter stop<${StopCm}cm slow<${SlowCm}cm"
Write-Log ("model: clear(e{0}/s{1}/m{2}) block(e{3}/s{4}/m{5}) scales {6}/{7}/{8} ({9})" -f `
    $clearEdge, $clearStd, $clearMean, $blockEdge, $blockStd, $blockMean,
    $edgeScale, $stdScale, $meanScale, $modelSource)
Write-Log "out=$OutDir"

$start = Get-Status
if ($null -eq $start) { Write-Log "ABORT: cannot reach $Ip"; exit 1 }
Write-Log "connected: rssi=$($start.rssi) ultrasonic=$($start.ultrasonicCm)cm"

Send-Cmd 'servo' "$ServoCenter"
Send-Cmd 'speed' "$Speed"
Send-Cmd 'flash' '0'
Send-Cmd 'quality' '10'
Send-Cmd 'fps' '15'
Send-Cmd 'lcd' 'text'
Start-Sleep -Milliseconds 800

# Start the stream reader.
$reader = Start-Job -ScriptBlock $readerScript -ArgumentList $Ip, $StreamPort, $streamDir
Write-Log "stream reader started (job $($reader.Id))"

# Wait for the first frame.
$waitSw = [Diagnostics.Stopwatch]::StartNew()
while (-not (Get-ChildItem $streamDir -Filter 'frame-*.jpg' -ErrorAction SilentlyContinue) -and
       $waitSw.Elapsed.TotalSeconds -lt 10) {
    Start-Sleep -Milliseconds 200
}
$firstFrames = @(Get-ChildItem $streamDir -Filter 'frame-*.jpg' -ErrorAction SilentlyContinue)
if ($firstFrames.Count -eq 0) {
    Write-Log "ABORT: no frames from the stream after 10s"
    Stop-Job $reader -ErrorAction SilentlyContinue
    Remove-Job $reader -Force -ErrorAction SilentlyContinue
    Send-Cmd 'car' '3'
    exit 1
}
Write-Log "first frame received"

# ---------------------------------------------------------------------------
# Main loop
# ---------------------------------------------------------------------------
$sw = [Diagnostics.Stopwatch]::StartNew()
$limitSec = $DurationMin * 60
$totalForward = 0
$totalAvoid = 0
$totalSteer = 0
$totalStop = 0
$totalFrames = 0
$lastSteerAt = -999
$lastLogAt = -999
$lastFrameAt = 0.0
$frameIndex = 0
$lastUsCm = -1
$lastUsAt = 0.0
$usHistory = @()
$prevNearFar = $null
$closingCount = 0
$script:lastLcdText = ''

try {
    while ($sw.Elapsed.TotalSeconds -lt $limitSec) {

        # ---- PERCEIVE ----
        # Read the newest numbered frame. The reader writes each frame to its
        # own file, so there is no lock conflict and no race on a shared path.
        $newest = Get-ChildItem $streamDir -Filter 'frame-*.jpg' -ErrorAction SilentlyContinue |
                  Sort-Object Name -Descending |
                  Select-Object -First 1

        $band = $null
        $frameAge = 9999
        if ($newest) {
            $frameAge = ((Get-Date) - $newest.LastWriteTime).TotalMilliseconds
            if ($frameAge -lt 1500) {
                $band = Measure-Frame $newest.FullName
            }
        }

        $status = Get-Status
        $usCm = if ($status) { [int]$status.ultrasonicCm } else { -1 }
        $usAge = if ($status) { [double]$status.ultrasonicAgeMs } else { -1 }
        $usValid = ($usCm -ge 0) -and ($usCm -lt 255) -and ($usAge -ge 0) -and ($usAge -lt 4000)
        if ($usValid) {
            $usHistory += $usCm
            if ($usHistory.Count -gt 3) { $usHistory = $usHistory[-3..-1] }
            $lastUsCm = $usCm
            $lastUsAt = $sw.Elapsed.TotalSeconds
        }
        $usMedian = if ($usHistory.Count -gt 0) {
            ($usHistory | Sort-Object)[[int][math]::Floor($usHistory.Count / 2)]
        } else { -1 }

        # ---- CLOSING DETECTION ----
        # near/far ratio falls as an obstacle approaches. A sustained fall over
        # consecutive frames means something is getting closer, which is the
        # signal that justifies pre-emptive steering rather than waiting for the
        # threshold to be crossed.
        $closing = $false
        if ($band -and $null -ne $prevNearFar) {
            $delta = $prevNearFar - $band.NearFar
            if ($delta -ge $ClosingThreshold) {
                $closingCount++
                if ($closingCount -ge 2) { $closing = $true }
            }
            else { $closingCount = 0 }
        }
        if ($band) { $prevNearFar = $band.NearFar }

        # ---- DECIDE ----
        $action = 'forward'
        $reason = ''
        $thought = ''

        $camBlocked = if ($band) { Test-Blocked $band } else { $false }
        $camDetail = if ($band) { "e$($band.EdgePct)/s$($band.StdDev)/n$($band.NearFar)" } else { 'no frame' }

        if ($usValid -and $usMedian -ge 0 -and $usMedian -lt $StopCm) {
            $action = 'avoid'
            $reason = "us $usMedian cm"
            $thought = "close $usMedian"
        }
        elseif ($camBlocked) {
            $action = 'avoid'
            $reason = "cam $camDetail"
            $thought = 'blocked'
        }
        elseif ($closing) {
            # Pre-emptive: not blocked yet, but closing. Steer now while there
            # is room, rather than waiting for the threshold.
            $action = 'steer'
            $reason = "closing nf=$($band.NearFar)"
            $thought = 'closing'
        }
        elseif ($usValid -and $usMedian -ge 0 -and $usMedian -lt $SlowCm) {
            $action = 'slow'
            $reason = "us $usMedian cm"
            $thought = "slow $usMedian"
        }
        else {
            $action = 'forward'
            $reason = if ($usValid) { "us $usMedian cm" } else { 'cam clear' }
            $thought = 'clear'
        }

        # ---- ACT ----
        if ($action -eq 'forward' -or $action -eq 'slow') {
            $state = if ($action -eq 'slow') { 'SLOW   ' } else { 'EXPLORE' }
            Set-Lcd $state ("f$totalForward a$totalAvoid")
            $burst = if ($action -eq 'slow') { [int]($BurstMs * 0.6) } else { $BurstMs }
            Send-Cmd 'car' '1'
            Start-Sleep -Milliseconds $burst
            Send-Cmd 'car' '3'
            Start-Sleep -Milliseconds 60
            $totalForward++
        }
        elseif ($action -eq 'steer') {
            $steerReady = ($sw.Elapsed.TotalSeconds - $lastSteerAt) -ge $SteerCooldownSec
            if ($steerReady) {
                Set-Lcd 'STEER  ' 'closing in'
                # Steer away from whichever side is darker (closer object).
                $leftDrop = if ($band) { $band.Mean - $band.LeftMean } else { 0 }
                $rightDrop = if ($band) { $band.Mean - $band.RightMean } else { 0 }
                $turn = if ($leftDrop -gt $rightDrop) { '10' } else { '15' }
                Send-Cmd 'car' $turn
                Start-Sleep -Milliseconds ([int]($SpinMs * 0.5))
                Send-Cmd 'car' '3'
                Start-Sleep -Milliseconds 80
                $totalSteer++
                $lastSteerAt = $sw.Elapsed.TotalSeconds
            }
            else {
                Send-Cmd 'car' '1'
                Start-Sleep -Milliseconds $BurstMs
                Send-Cmd 'car' '3'
                Start-Sleep -Milliseconds 60
                $totalForward++
            }
        }
        else {
            # ---- ESCAPE ----
            # The previous version reversed and spun blindly, then re-decided.
            # That produced an infinite loop: spin -> face a wall -> camera
            # says blocked -> spin again, with fwd never incrementing.
            #
            # The fix is to VERIFY the new heading before committing. After
            # each spin, re-measure the camera. If still blocked, keep
            # rotating the SAME way rather than reversing again - reversing
            # just returns to the wall we came from.
            Send-Cmd 'car' '3'
            Start-Sleep -Milliseconds 80

            Set-Lcd 'AVOID  ' 'obstacle'

            # Reverse only if the ultrasonic says something is very close.
            # Otherwise there is no need, and reversing wastes the escape.
            if ($usValid -and $usMedian -ge 0 -and $usMedian -lt $StopCm) {
                Send-Cmd 'car' '5'
                Start-Sleep -Milliseconds $ReverseMs
                Send-Cmd 'car' '3'
                Start-Sleep -Milliseconds 80
            }

            # Rotate in steps, checking the camera after each one. Stop as soon
            # as the view is clear, so the robot does not overshoot into
            # another wall.
            $escapeTurn = if (($totalAvoid % 2) -eq 0) { '15' } else { '10' }
            $cleared = $false
            for ($step = 0; $step -lt 4; $step++) {
                Send-Cmd 'car' $escapeTurn
                Start-Sleep -Milliseconds ([int]($SpinMs * 0.7))
                Send-Cmd 'car' '3'
                # Let the camera settle: a spinning frame is motion-blurred and
                # reads as "blocked" regardless of what is actually there.
                Start-Sleep -Milliseconds 250

                $check = Get-ChildItem $streamDir -Filter 'frame-*.jpg' -ErrorAction SilentlyContinue |
                         Sort-Object Name -Descending |
                         Select-Object -First 1
                if (-not $check) { continue }
                $checkAge = ((Get-Date) - $check.LastWriteTime).TotalMilliseconds
                if ($checkAge -gt 1500) { continue }

                $checkBand = Measure-Frame $check.FullName
                if ($checkBand -and -not (Test-Blocked $checkBand)) {
                    $cleared = $true
                    break
                }
            }

            if (-not $cleared) {
                # Four steps and still blocked. Back off further and try once
                # more, so a corner does not trap the robot permanently.
                Send-Cmd 'car' '5'
                Start-Sleep -Milliseconds ([int]($ReverseMs * 1.5))
                Send-Cmd 'car' '3'
                Start-Sleep -Milliseconds 100
                Send-Cmd 'car' $escapeTurn
                Start-Sleep -Milliseconds $SpinMs
                Send-Cmd 'car' '3'
                Start-Sleep -Milliseconds 250
            }

            $totalAvoid++
        }

        # ---- keep interesting frames ----
        # The reader prunes old frames every 20 frames, so $newest (captured at
        # the top of this iteration) can already be gone by the time we get
        # here. Test-Path plus a catch keeps that race from aborting the run.
        if ($band -and $action -eq 'avoid' -and $newest) {
            $frameIndex++
            $keep = Join-Path $frameDir ("f{0:D4}.jpg" -f $frameIndex)
            try {
                if (Test-Path -LiteralPath $newest.FullName) {
                    Copy-Item -LiteralPath $newest.FullName -Destination $keep -Force -ErrorAction Stop
                }
            }
            catch { }
        }

        if (($sw.Elapsed.TotalSeconds - $lastLogAt) -ge 15) {
            $lastLogAt = $sw.Elapsed.TotalSeconds
            Write-Log ("t={0,5:N0}s {1,-7} {2,-22} fwd={3} avoid={4} steer={5} | {6}" -f `
                $sw.Elapsed.TotalSeconds, $action, $reason, $totalForward, $totalAvoid, $totalSteer, $camDetail)
        }
    }
}
catch {
    # Without this catch, any single unexpected error (a frame pruned between
    # listing and copying, a transient HTTP failure) terminated the whole run
    # early - a 5-minute session ended at 2.4 minutes. Log it and keep the
    # counters that were accumulated so far.
    Write-Log "ERROR: $($_.Exception.Message)"
    Write-Log "  at $($_.InvocationInfo.PositionMessage -replace "`r?`n", ' ')"
}
finally {
    Send-Cmd 'car' '3'
    Send-Cmd 'speed' '240'
    Stop-Job $reader -ErrorAction SilentlyContinue
    Remove-Job $reader -Force -ErrorAction SilentlyContinue
    Write-Log "=== END: fwd=$totalForward avoid=$totalAvoid steer=$totalSteer frames=$frameIndex ==="
    Write-Log "elapsed=$([math]::Round($sw.Elapsed.TotalMinutes,1)) min"
}
