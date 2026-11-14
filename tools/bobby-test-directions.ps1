# Exercise every motor direction exposed by the UI and measure whether the
# robot actually moves.
#
# Motion is detected from the camera, not the distance sensors: a turn in place
# barely changes the forward distance but changes the whole image, so frame
# difference is the only signal that covers all ten directions.
#
# For each direction the script reports:
#   diff  - mean absolute luma change between the before/after frames (0-255)
#   tof   - change in forward distance in cm (only meaningful for 1/5)
#   verdict - MOVES / weak / NO MOTION

param(
    [string]$Ip = '192.168.254.105',
    [int]$Speed = 150,
    [int]$DriveMs = 700,
    [string]$OutDir = "$env:TEMP\bobby-dirtest"
)

$ErrorActionPreference = 'Continue'
New-Item -ItemType Directory -Path $OutDir -Force | Out-Null
Add-Type -AssemblyName System.Drawing

function Send-Cmd([string]$var, [string]$val) {
    curl.exe --silent --max-time 2 -o NUL "http://$Ip/control?var=$var&val=$val" 2>$null
}

function Grab-Frame([string]$tag) {
    $p = Join-Path $OutDir "d-$tag.jpg"
    for ($i = 0; $i -lt 2; $i++) {
        curl.exe --silent --max-time 8 -o $p "http://$Ip/capture?_cb=$(Get-Random)" 2>$null
        if ((Test-Path $p) -and ((Get-Item $p).Length -gt 2000)) { return $p }
        Start-Sleep -Milliseconds 250
    }
    return $null
}

# Mean absolute luma difference over a coarse grid. Sampling every 8th pixel is
# plenty: any real chassis motion shifts the whole scene.
function Compare-Frames([string]$a, [string]$b) {
    try {
        $ia = [System.Drawing.Image]::FromFile($a)
        $ba = New-Object System.Drawing.Bitmap($ia)
        $ib = [System.Drawing.Image]::FromFile($b)
        $bb = New-Object System.Drawing.Bitmap($ib)

        $w = [math]::Min($ba.Width, $bb.Width)
        $h = [math]::Min($ba.Height, $bb.Height)
        $sum = 0.0; $n = 0
        for ($y = 0; $y -lt $h; $y += 8) {
            for ($x = 0; $x -lt $w; $x += 8) {
                $pa = $ba.GetPixel($x, $y)
                $pb = $bb.GetPixel($x, $y)
                $la = 0.299 * $pa.R + 0.587 * $pa.G + 0.114 * $pa.B
                $lb = 0.299 * $pb.R + 0.587 * $pb.G + 0.114 * $pb.B
                $sum += [math]::Abs($la - $lb); $n++
            }
        }
        $ba.Dispose(); $ia.Dispose(); $bb.Dispose(); $ib.Dispose()
        if ($n -eq 0) { return 0 }
        return [math]::Round($sum / $n, 2)
    }
    catch { return -1 }
}

$directions = @(
    @{ Val = 1;  Name = 'Forward        (W)' }
    @{ Val = 5;  Name = 'Backward       (S)' }
    @{ Val = 2;  Name = 'Side Right     (D)' }
    @{ Val = 4;  Name = 'Side Left      (A)' }
    @{ Val = 6;  Name = 'Left Up        (A+W)' }
    @{ Val = 7;  Name = 'Right Up       (D+W)' }
    @{ Val = 8;  Name = 'Left Down      (A+S)' }
    @{ Val = 9;  Name = 'Right Down     (S+D)' }
    @{ Val = 10; Name = 'Turn Right     (E)' }
    @{ Val = 15; Name = 'Turn Left      (Q)' }
)

$status = $null
try { $status = Invoke-RestMethod "http://$Ip/status" -TimeoutSec 4 }
catch { Write-Output "ABORT: cannot reach $Ip"; exit 1 }

Write-Output "=== DIRECTION TEST  speed=$Speed drive=${DriveMs}ms ==="
Write-Output "boot=$($status.bootCount) rssi=$($status.rssi)"
Write-Output ""

Send-Cmd 'servo' '90'
Send-Cmd 'speed' "$Speed"
Send-Cmd 'flash' '0'
Send-Cmd 'quality' '10'
Send-Cmd 'fps' '10'
Send-Cmd 'car' '3'
Start-Sleep -Milliseconds 900

# Baseline: two frames with the robot stationary. This is the noise floor, so
# any direction whose diff is near this value did not move.
$b1 = Grab-Frame 'base1'
Start-Sleep -Milliseconds 400
$b2 = Grab-Frame 'base2'
$noise = if ($b1 -and $b2) { Compare-Frames $b1 $b2 } else { 0 }
Write-Output ("stationary noise floor: {0}" -f $noise)
Write-Output ""

$results = @()
foreach ($d in $directions) {
    Send-Cmd 'car' '3'
    Start-Sleep -Milliseconds 350

    $before = Grab-Frame "b$($d.Val)"
    $tofBefore = $null
    try { $tofBefore = [int](Invoke-RestMethod "http://$Ip/status" -TimeoutSec 3).tofCm } catch { }

    Send-Cmd 'car' "$($d.Val)"
    Start-Sleep -Milliseconds $DriveMs
    Send-Cmd 'car' '3'
    Start-Sleep -Milliseconds 450

    $after = Grab-Frame "a$($d.Val)"
    $tofAfter = $null
    try { $tofAfter = [int](Invoke-RestMethod "http://$Ip/status" -TimeoutSec 3).tofCm } catch { }

    $diff = if ($before -and $after) { Compare-Frames $before $after } else { -1 }
    $tofDelta = if ($null -ne $tofBefore -and $null -ne $tofAfter -and $tofBefore -lt 255 -and $tofAfter -lt 255) {
        $tofAfter - $tofBefore
    } else { $null }

    # A real move is clearly above the stationary noise floor.
    $verdict = if ($diff -lt 0) { 'NO FRAME' }
               elseif ($diff -ge [math]::Max(3.0, $noise * 3)) { 'MOVES' }
               elseif ($diff -ge [math]::Max(1.5, $noise * 1.8)) { 'weak' }
               else { 'NO MOTION' }

    $results += [pscustomobject]@{
        Val = $d.Val; Name = $d.Name; Diff = $diff; TofDelta = $tofDelta; Verdict = $verdict
    }
    Write-Output ("{0,2}  {1,-22} diff={2,6}  tof={3,5}  {4}" -f `
        $d.Val, $d.Name, $diff, $(if ($null -eq $tofDelta) { 'n/a' } else { "$tofDelta" }), $verdict)

    Remove-Item $before, $after -Force -ErrorAction SilentlyContinue
}

Send-Cmd 'car' '3'
Send-Cmd 'speed' '240'

Write-Output ""
Write-Output "=== SUMMARY ==="
$results | Format-Table -AutoSize | Out-String | Write-Output
$working = @($results | Where-Object { $_.Verdict -eq 'MOVES' })
$dead = @($results | Where-Object { $_.Verdict -eq 'NO MOTION' })
Write-Output ("working: {0}/10  -> {1}" -f $working.Count, (($working | ForEach-Object { $_.Val }) -join ','))
Write-Output ("no motion: {0}/10 -> {1}" -f $dead.Count, (($dead | ForEach-Object { $_.Val }) -join ','))
