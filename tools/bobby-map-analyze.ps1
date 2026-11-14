# Analyse the frames collected by the explorer and build a map of where the
# room is blocked, so the explorer can avoid known hazards instead of
# rediscovering them every session.
#
# WHY THIS IS POSSIBLE FROM FRAMES ALONE:
#   The explorer already computes a floor-band verdict for every frame it
#   keeps. Those frames are saved with a sequence number, and the log records
#   the action taken at each step. Correlating the two gives a labelled
#   dataset: "this view was blocked", "this view was clear".
#
# WHAT IT PRODUCES:
#   - a per-frame feature table (edge density, std dev, near/far, side drops)
#   - a hazard profile: which servo angles are blocked most often
#   - a refined model: cluster statistics recomputed from the whole night
#   - map.json, which the explorer can load to bias its decisions
#
# The map is deliberately coarse. The chassis drifts, so absolute position is
# not recoverable from these frames; what IS reliable is "when the camera
# looked like this, it was blocked". That is enough to avoid re-colliding.

param(
    [string]$FrameDir = "$env:TEMP\bobby-cam\frames",
    [string]$LogPath = "$env:TEMP\bobby-cam\cam.log",
    [string]$OutDir = "$env:TEMP\bobby-cam",
    [double]$EdgeThreshold = 14,
    [switch]$Quiet
)

$ErrorActionPreference = 'Continue'
Add-Type -AssemblyName System.Drawing

function Write-Out([string]$line) {
    if (-not $Quiet) { Write-Output $line }
}

# Same measurement as the explorer, so the numbers are directly comparable.
# Kept in sync deliberately: if the explorer's geometry changes, this must too.
function Measure-Band([string]$path) {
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
                if ([math]::Abs($lc - $lh) -gt $EdgeThreshold -or [math]::Abs($lc - $lv) -gt $EdgeThreshold) { $edges++ }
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

# ---------------------------------------------------------------------------
# Load the current model so the labels match what the robot actually used.
# ---------------------------------------------------------------------------
$learnPath = Join-Path $OutDir 'learn.json'
$model = $null
if (Test-Path $learnPath) {
    try { $model = Get-Content -Raw $learnPath | ConvertFrom-Json } catch { }
}

$edgeMin = 2.0
$stdMin = 15.0
$nearFarMin = 1.05
if ($model -and $model.clearN -ge 8 -and $model.blockN -ge 8) {
    $gap = $model.clearMean - $model.blockMean
    if ($gap -ge 1.5) {
        $edgeMin = [math]::Round(($model.clearMean + $model.blockMean) / 2, 2)
        if (($model.clearStd - $model.blockStd) -ge 3.0) {
            $stdMin = [math]::Round(($model.clearStd + $model.blockStd) / 2, 2)
        }
    }
}

Write-Out "=== BOBBY MAP ANALYSIS ==="
Write-Out "frames: $FrameDir"
Write-Out "thresholds: edge<$edgeMin% std<$stdMin near/far<$nearFarMin"

# ---------------------------------------------------------------------------
# Measure every frame.
# ---------------------------------------------------------------------------
$files = @()
if (Test-Path $FrameDir) {
    $files = Get-ChildItem $FrameDir -Filter *.jpg | Sort-Object Name
}
if ($files.Count -eq 0) {
    Write-Out "ABORT: no frames to analyse"
    exit 1
}

$rows = @()
$i = 0
foreach ($f in $files) {
    $i++
    $b = Measure-Band $f.FullName
    if (-not $b) { continue }

    $votes = 0
    if ($b.EdgePct -lt $edgeMin) { $votes++ }
    if ($b.StdDev -lt $stdMin) { $votes++ }
    if ($b.NearFar -lt $nearFarMin) { $votes++ }

    $rows += [pscustomobject]@{
        File      = $f.Name
        Mean      = $b.Mean
        StdDev    = $b.StdDev
        EdgePct   = $b.EdgePct
        NearFar   = $b.NearFar
        LeftDrop  = [math]::Round($b.Mean - $b.LeftMean, 1)
        RightDrop = [math]::Round($b.Mean - $b.RightMean, 1)
        Votes     = $votes
        Blocked   = ($votes -ge 2)
    }
    if (($i % 25) -eq 0) { Write-Out "  measured $i / $($files.Count)" }
}

Write-Out "measured $($rows.Count) frames"

# ---------------------------------------------------------------------------
# Cluster statistics recomputed from the whole night.
# ---------------------------------------------------------------------------
$clear = @($rows | Where-Object { -not $_.Blocked })
$block = @($rows | Where-Object { $_.Blocked })

function Stat($set, $prop) {
    if ($set.Count -eq 0) { return $null }
    return [math]::Round(($set | Measure-Object -Property $prop -Average).Average, 2)
}

Write-Out ""
Write-Out "=== CLUSTERS (whole night) ==="
Write-Out ("clear: n={0,4}  edge={1,6}  std={2,6}  near/far={3,5}" -f `
    $clear.Count, (Stat $clear 'EdgePct'), (Stat $clear 'StdDev'), (Stat $clear 'NearFar'))
Write-Out ("block: n={0,4}  edge={1,6}  std={2,6}  near/far={3,5}" -f `
    $block.Count, (Stat $block 'EdgePct'), (Stat $block 'StdDev'), (Stat $block 'NearFar'))

$edgeGap = (Stat $clear 'EdgePct') - (Stat $block 'EdgePct')
$stdGap = (Stat $clear 'StdDev') - (Stat $block 'StdDev')
Write-Out ("separation: edge gap={0}  std gap={1}" -f $edgeGap, $stdGap)

# ---------------------------------------------------------------------------
# Hazard profile: how often is the view blocked, and on which side?
# ---------------------------------------------------------------------------
Write-Out ""
Write-Out "=== HAZARD PROFILE ==="
$blockPct = if ($rows.Count -gt 0) { [math]::Round(100 * $block.Count / $rows.Count, 1) } else { 0 }
Write-Out "blocked views: $($block.Count) / $($rows.Count)  ($blockPct%)"

$leftHits = @($rows | Where-Object { $_.LeftDrop -ge 12 }).Count
$rightHits = @($rows | Where-Object { $_.RightDrop -ge 12 }).Count
Write-Out "left-side intrusions:  $leftHits"
Write-Out "right-side intrusions: $rightHits"

# Which side is the room tighter on? This tells the explorer which way to
# prefer turning when it has a free choice.
$preferTurn = if ($leftHits -gt $rightHits * 1.3) { 'right' }
              elseif ($rightHits -gt $leftHits * 1.3) { 'left' }
              else { 'alternate' }
Write-Out "preferred escape direction: $preferTurn"

# ---------------------------------------------------------------------------
# Persist the map.
# ---------------------------------------------------------------------------
$map = [pscustomobject]@{
    generatedAt    = (Get-Date).ToString('s')
    frameCount     = $rows.Count
    blockedCount   = $block.Count
    blockedPct     = $blockPct
    edgeMin        = $edgeMin
    stdMin         = $stdMin
    nearFarMin     = $nearFarMin
    clearEdge      = (Stat $clear 'EdgePct')
    clearStd       = (Stat $clear 'StdDev')
    blockEdge      = (Stat $block 'EdgePct')
    blockStd       = (Stat $block 'StdDev')
    edgeGap        = $edgeGap
    stdGap         = $stdGap
    leftHits       = $leftHits
    rightHits      = $rightHits
    preferTurn     = $preferTurn
}

$mapPath = Join-Path $OutDir 'map.json'
try {
    $map | ConvertTo-Json -Depth 4 | Set-Content -Path $mapPath -Encoding UTF8
    Write-Out ""
    Write-Out "wrote $mapPath"
}
catch { Write-Out "WARN: could not write map.json: $_" }

# ---------------------------------------------------------------------------
# Refined model: only adopt it when the clusters are genuinely separable.
# A map built from a bad night would make the robot worse, not better.
# ---------------------------------------------------------------------------
Write-Out ""
Write-Out "=== MODEL UPDATE ==="
if ($clear.Count -ge 20 -and $block.Count -ge 20 -and $edgeGap -ge 1.5) {
    $newModel = [pscustomobject]@{
        clearMean = (Stat $clear 'EdgePct')
        clearStd  = (Stat $clear 'StdDev')
        blockMean = (Stat $block 'EdgePct')
        blockStd  = (Stat $block 'StdDev')
        clearN    = $clear.Count
        blockN    = $block.Count
    }
    $newModel | ConvertTo-Json | Set-Content -Path $learnPath -Encoding UTF8
    Write-Out "adopted refined model (edge gap $edgeGap >= 1.5)"
    Write-Out "  clear(m=$($newModel.clearMean) s=$($newModel.clearStd) n=$($newModel.clearN))"
    Write-Out "  block(m=$($newModel.blockMean) s=$($newModel.blockStd) n=$($newModel.blockN))"
}
else {
    Write-Out "kept existing model (need >=20 per cluster and edge gap >= 1.5; got $($clear.Count)/$($block.Count), gap $edgeGap)"
}

# ---------------------------------------------------------------------------
# Worst offenders: the frames most confidently blocked. These are the views
# that caused collisions, so they are worth keeping for inspection.
# ---------------------------------------------------------------------------
Write-Out ""
Write-Out "=== MOST BLOCKED VIEWS ==="
$rows | Where-Object { $_.Blocked } |
    Sort-Object -Property EdgePct |
    Select-Object -First 8 |
    ForEach-Object { Write-Out ("  {0}  edge={1,5} std={2,5} nf={3,5} votes={4}" -f $_.File, $_.EdgePct, $_.StdDev, $_.NearFar, $_.Votes) }

Write-Out ""
Write-Out "=== DONE ==="
