# Bobby live camera feed analyser
#
# Streams the MJPEG feed from the ESP32 and analyses every frame in real time,
# printing what the robot's own camera logic would conclude. This is a
# diagnostic and tuning tool: it shows WHY the explorer decides "clear" or
# "blocked", which is otherwise buried in a log line.
#
# WHY A RAW SOCKET RATHER THAN curl:
#   The stream is multipart/x-mixed-replace with chunked transfer encoding and
#   no Content-Length. curl on this machine is intercepted by a proxy that
#   returns 404 for port 81, so a raw TcpClient is used instead. It also lets
#   the parser work on the byte stream directly rather than buffering whole
#   frames.
#
# WHAT IT SHOWS PER FRAME:
#   - edge density, std dev, near/far ratio (the three decision features)
#   - the left/centre/right thirds used for side awareness
#   - the verdict the explorer would reach, and which features voted for it
#   - a running success rate and the learned model's current thresholds
#
# USAGE
#   .\bobby-live-cam.ps1                      # 30 seconds, text output
#   .\bobby-live-cam.ps1 -Seconds 120         # longer
#   .\bobby-live-cam.ps1 -SaveFrames          # also write JPEGs to disk
#   .\bobby-live-cam.ps1 -Quiet               # only print changes

param(
    [string]$Ip = '192.168.254.105',
    [int]$Port = 81,
    [int]$Seconds = 30,
    [int]$MaxFps = 10,
    [switch]$SaveFrames,
    [switch]$Quiet,
    [string]$OutDir = "$env:TEMP\bobby-live"
)

$ErrorActionPreference = 'Continue'
Add-Type -AssemblyName System.Drawing
New-Item -ItemType Directory -Path $OutDir -Force | Out-Null

# ---------------------------------------------------------------------------
# Frame measurement - identical maths to bobby-cam-explore.ps1 so the numbers
# are directly comparable. If the explorer's geometry changes, this must too.
# ---------------------------------------------------------------------------
function Measure-Frame([byte[]]$jpegBytes) {
    try {
        $ms = New-Object System.IO.MemoryStream(,$jpegBytes)
        $img = [System.Drawing.Image]::FromStream($ms)
        $bmp = New-Object System.Drawing.Bitmap($img)
        $w = $bmp.Width; $h = $bmp.Height

        # Floor band: y 55-80%, middle 70% horizontally. The bottom 20% is the
        # robot's own chassis and would read as a smooth obstacle.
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

        $bmp.Dispose(); $img.Dispose(); $ms.Dispose()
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

# ---------------------------------------------------------------------------
# Load the learned model so the verdict matches what the robot would decide.
#
# The classifier is nearest-centroid over edge/std/brightness. The previous
# version derived a single edge threshold as the midpoint of clearMean and
# blockMean and then treated "edge below threshold" as blocked. Measured on
# this robot (2026-11-14) that is backwards: open floor reads edge 11.2% and
# brightness 100.7, chair legs read edge 22.7% and brightness 61.9. The floor
# has the LOWER edge, so the old rule reported open floor as blocked.
# ---------------------------------------------------------------------------
$repoRoot = Split-Path $PSScriptRoot -Parent
$seedPath = Join-Path $repoRoot 'runs\learn-seed.json'

$clearEdge = 11.2; $clearStd = 29.5; $clearMean = 100.7
$blockEdge = 22.7; $blockStd = 38.7; $blockMean = 61.9
$edgeScale = 11.5; $stdScale = 9.2; $meanScale = 38.8
$modelSource = 'measured defaults (2026-11-14)'

if (Test-Path $seedPath) {
    try {
        $m = Get-Content -Raw $seedPath | ConvertFrom-Json
        if ($null -ne $m.clearEdge -and $null -ne $m.blockEdge -and
            $m.clearN -ge 8 -and $m.blockN -ge 8) {
            $clearEdge = [double]$m.clearEdge; $clearStd = [double]$m.clearStd; $clearMean = [double]$m.clearMean
            $blockEdge = [double]$m.blockEdge; $blockStd = [double]$m.blockStd; $blockMean = [double]$m.blockMean
            if ($null -ne $m.edgeScale) { $edgeScale = [double]$m.edgeScale }
            if ($null -ne $m.stdScale) { $stdScale = [double]$m.stdScale }
            if ($null -ne $m.meanScale) { $meanScale = [double]$m.meanScale }
            $modelSource = 'learned'
        }
    }
    catch { }
}

function Get-Verdict($band) {
    $dClear = [math]::Sqrt(
        [math]::Pow(($band.EdgePct - $clearEdge) / $edgeScale, 2) +
        [math]::Pow(($band.StdDev - $clearStd) / $stdScale, 2) +
        [math]::Pow(($band.Mean - $clearMean) / $meanScale, 2))
    $dBlock = [math]::Sqrt(
        [math]::Pow(($band.EdgePct - $blockEdge) / $edgeScale, 2) +
        [math]::Pow(($band.StdDev - $blockStd) / $stdScale, 2) +
        [math]::Pow(($band.Mean - $blockMean) / $meanScale, 2))
    return [pscustomobject]@{
        Blocked = ($dBlock -lt $dClear)
        Detail  = "dC$([math]::Round($dClear,2))/dB$([math]::Round($dBlock,2))"
    }
}

# ---------------------------------------------------------------------------
# Stream reader
# ---------------------------------------------------------------------------
Write-Output "=== BOBBY LIVE CAMERA ANALYSIS ==="
Write-Output "stream: http://${Ip}:${Port}/stream"
Write-Output "model: clear(e$clearEdge/s$clearStd/m$clearMean) block(e$blockEdge/s$blockStd/m$blockMean) (source=$modelSource)"
Write-Output "duration: ${Seconds}s   max fps: $MaxFps"
if ($SaveFrames) { Write-Output "saving frames to: $OutDir" }
Write-Output ""

$client = New-Object System.Net.Sockets.TcpClient
try {
    $client.Connect($Ip, $Port)
}
catch {
    Write-Output "ABORT: cannot connect to ${Ip}:${Port} - $($_.Exception.Message)"
    exit 1
}

$stream = $client.GetStream()
$stream.ReadTimeout = 5000
$request = [System.Text.Encoding]::ASCII.GetBytes("GET /stream HTTP/1.0`r`nHost: $Ip`r`n`r`n")
$stream.Write($request, 0, $request.Length)

# Read the HTTP headers first, then the multipart body.
$headerBuf = New-Object System.Collections.Generic.List[byte]
$b = New-Object byte[] 1
$headerDone = $false
while (-not $headerDone) {
    if ($stream.Read($b, 0, 1) -le 0) { break }
    $headerBuf.Add($b[0])
    $len = $headerBuf.Count
    if ($len -ge 4 -and
        $headerBuf[$len-4] -eq 13 -and $headerBuf[$len-3] -eq 10 -and
        $headerBuf[$len-2] -eq 13 -and $headerBuf[$len-1] -eq 10) {
        $headerDone = $true
    }
}
Write-Output "connected, streaming..."
Write-Output ""

$sw = [Diagnostics.Stopwatch]::StartNew()
$frameCount = 0
$blockedCount = 0
$clearCount = 0
$lastVerdict = $null
$lastPrintAt = 0.0
$minFrameInterval = 1.0 / $MaxFps
$lastFrameAt = 0.0
$savedIndex = 0

# Accumulate the body, extracting JPEGs by their SOI/EOI markers. This avoids
# depending on the multipart boundary format, which varies between builds.
$body = New-Object System.Collections.Generic.List[byte]
$readBuf = New-Object byte[] 8192

try {
    while ($sw.Elapsed.TotalSeconds -lt $Seconds) {
        $n = 0
        try { $n = $stream.Read($readBuf, 0, $readBuf.Length) } catch { break }
        if ($n -le 0) { break }

        for ($i = 0; $i -lt $n; $i++) { $body.Add($readBuf[$i]) }

        # Extract every complete JPEG in the buffer.
        while ($true) {
            $start = -1; $end = -1
            for ($i = 0; $i -lt $body.Count - 1; $i++) {
                if ($body[$i] -eq 0xFF -and $body[$i+1] -eq 0xD8) { $start = $i; break }
            }
            if ($start -lt 0) { break }
            for ($i = $start + 2; $i -lt $body.Count - 1; $i++) {
                if ($body[$i] -eq 0xFF -and $body[$i+1] -eq 0xD9) { $end = $i + 1; break }
            }
            if ($end -lt 0) { break }

            $jpeg = $body.GetRange($start, $end - $start + 1).ToArray()
            $body.RemoveRange(0, $end + 1)

            # Rate-limit analysis so a fast stream does not saturate the CPU.
            $now = $sw.Elapsed.TotalSeconds
            if (($now - $lastFrameAt) -lt $minFrameInterval) { continue }
            $lastFrameAt = $now

            $band = Measure-Frame $jpeg
            if (-not $band) { continue }

            $frameCount++
            $verdict = Get-Verdict $band
            if ($verdict.Blocked) { $blockedCount++ } else { $clearCount++ }

            if ($SaveFrames) {
                $savedIndex++
                $path = Join-Path $OutDir ("live{0:D4}.jpg" -f $savedIndex)
                [System.IO.File]::WriteAllBytes($path, $jpeg)
            }

            # Print on every frame unless -Quiet, in which case only on change.
            $shouldPrint = (-not $Quiet) -or ($verdict.Blocked -ne $lastVerdict)
            if ($shouldPrint) {
                $state = if ($verdict.Blocked) { 'BLOCKED' } else { 'clear  ' }
                $sideL = [math]::Round($band.Mean - $band.LeftMean, 1)
                $sideR = [math]::Round($band.Mean - $band.RightMean, 1)
                Write-Output ("t={0,5:N1}s  {1}  edge={2,5}%  std={3,5}  nf={4,5}  L={5,6} R={6,6}  {7}" -f `
                    $now, $state, $band.EdgePct, $band.StdDev, $band.NearFar, $sideL, $sideR, $verdict.Detail)
            }
            $lastVerdict = $verdict.Blocked
        }

        # Guard against unbounded growth if no JPEG markers are ever found.
        if ($body.Count -gt 2000000) { $body.Clear() }
    }
}
finally {
    try { $stream.Close() } catch { }
    try { $client.Close() } catch { }
}

Write-Output ""
Write-Output "=== SUMMARY ==="
Write-Output "frames analysed: $frameCount"
if ($frameCount -gt 0) {
    $pct = [math]::Round(100.0 * $blockedCount / $frameCount, 1)
    Write-Output "clear:   $clearCount"
    Write-Output "blocked: $blockedCount  ($pct%)"
    Write-Output "elapsed: $([math]::Round($sw.Elapsed.TotalSeconds,1))s"
    Write-Output "effective fps: $([math]::Round($frameCount / $sw.Elapsed.TotalSeconds,1))"
}
else {
    Write-Output "no frames decoded - check the stream is reachable"
}
if ($SaveFrames) { Write-Output "saved $savedIndex frames to $OutDir" }
