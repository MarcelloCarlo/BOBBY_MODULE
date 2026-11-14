# ---------------------------------------------------------------------------
# Sensor fusion
#
# Bobby has three forward-looking sensors with very different characteristics.
# This module combines them into a single decision, so the explorers do not
# each re-implement (and subtly disagree about) the same priority rules.
#
#   sensor      rate    strength                        weakness
#   ---------   -----   -----------------------------   ----------------------
#   camera      66 ms   detects CHANGE, wide FOV,       no absolute distance
#                       sees thin legs and chair legs
#   iToF        200 ms  absolute distance, no           narrow FOV, currently
#                       "no echo" ambiguity             absent (module dead)
#   ultrasonic  500 ms  absolute distance, cheap       255 is ambiguous, misses
#                                                       thin/absorbing objects
#
# DESIGN PRINCIPLE: trust is a function of FRESHNESS and RELIABILITY, not a
# fixed priority list. A stale reading from a good sensor is worse than a fresh
# reading from a mediocre one, because acting on old data is how the robot
# drives into something it already passed.
#
# The camera's special role is PRE-EMPTION. It runs at 66 ms while the distance
# sensors update every 200-500 ms, so it is the only sensor that can notice an
# obstacle closing during the gap. It cannot say how far away something is, but
# it can say "this is getting closer", which is enough to steer early.
#
# FAIL-SAFE RULE: when a distance sensor and the camera disagree, the DISTANCE
# sensor wins. A false "blocked" costs a detour; a false "clear" costs a
# collision. Disagreements are reported so a failing sensor is visible rather
# than silently overruled.
# ---------------------------------------------------------------------------

# Freshness windows. A reading older than this is treated as absent.
#
# These are set from the measured update rates plus margin for one dropped
# packet:
#   iToF       200 ms nominal -> 400 ms allows one miss
#   ultrasonic 500 ms nominal -> 800 ms allows one miss
#   camera     66 ms nominal  -> 300 ms allows several misses (WiFi jitter)
$script:FusionTofMaxAgeMs = 400
$script:FusionUsMaxAgeMs = 800
$script:FusionCamMaxAgeMs = 300

# Distance thresholds, in cm.
#
# These are module defaults. Callers that already expose their own thresholds
# (bobby-cam-explore.ps1 has -UltrasonicFloorCm) should pass them in via
# Set-FusionThresholds so the two do not silently disagree.
$script:FusionStopCm = 35
$script:FusionSlowCm = 60

function Set-FusionThresholds {
    <#
    .SYNOPSIS
    Override the module's distance thresholds.

    .DESCRIPTION
    Lets an explorer keep its own parameter names while still using the shared
    decision logic. Without this, the explorer's -UltrasonicFloorCm and the
    fusion module's internal StopCm would drift apart and the robot would
    behave differently depending on which code path ran.
    #>
    param(
        [Nullable[int]]$StopCm = $null,
        [Nullable[int]]$SlowCm = $null,
        [Nullable[int]]$TofMaxAgeMs = $null,
        [Nullable[int]]$UsMaxAgeMs = $null,
        [Nullable[int]]$CamMaxAgeMs = $null
    )

    if ($null -ne $StopCm) { $script:FusionStopCm = $StopCm }
    if ($null -ne $SlowCm) { $script:FusionSlowCm = $SlowCm }
    if ($null -ne $TofMaxAgeMs) { $script:FusionTofMaxAgeMs = $TofMaxAgeMs }
    if ($null -ne $UsMaxAgeMs) { $script:FusionUsMaxAgeMs = $UsMaxAgeMs }
    if ($null -ne $CamMaxAgeMs) { $script:FusionCamMaxAgeMs = $CamMaxAgeMs }
}

# A reading of 255 means "beyond range" for both distance sensors. It is NOT
# the same as "clear": soft furnishings, rope posts and pet fur absorb the
# ultrasonic echo, and the iToF reports 255 past its 2 m limit. Treating 255 as
# clear is what lets the robot drive into an absorbing obstacle.
$script:FusionBeyondRange = 255

function New-FusionReading {
    <#
    .SYNOPSIS
    Build a normalised sensor reading.

    .DESCRIPTION
    Every input is optional. A $null value or an age beyond the freshness
    window means "this sensor has nothing to contribute", which is different
    from "this sensor says clear".

    .PARAMETER Cm
    Distance in cm. 255 means beyond range. $null means no reading.

    .PARAMETER AgeMs
    How old the reading is, in milliseconds. $null means unknown.

    .PARAMETER MaxAgeMs
    Freshness window for this sensor.
    #>
    param(
        [Nullable[int]]$Cm,
        [Nullable[int]]$AgeMs,
        [int]$MaxAgeMs
    )

    $fresh = ($null -ne $Cm) -and ($null -ne $AgeMs) -and ($AgeMs -ge 0) -and ($AgeMs -lt $MaxAgeMs)
    return [pscustomobject]@{
        Cm      = $Cm
        AgeMs   = $AgeMs
        Fresh   = $fresh
        # Beyond range is a real observation, not an absence of one.
        Beyond  = $fresh -and ($Cm -eq $script:FusionBeyondRange)
        # A usable distance is fresh and not the beyond-range sentinel.
        HasDist = $fresh -and ($Cm -ne $script:FusionBeyondRange)
    }
}

function Get-FusionDecision {
    <#
    .SYNOPSIS
    Combine camera, iToF and ultrasonic into one action.

    .DESCRIPTION
    Returns an object with:
      Action   - forward | slow | probe | steer | avoid | stop
      Reason   - short machine-readable explanation, for logs
      Thought  - short human-readable label, for the LCD
      Source   - which sensor drove the decision
      Conflict - $true when a distance sensor and the camera disagreed

    Action meanings:
      forward  clear, drive normally
      slow     something is within SlowCm, reduce speed
      probe    no distance evidence at all, creep and re-measure
      steer    closing or flank intrusion, turn before it becomes a stop
      avoid    blocked, stop and escape
      stop     no usable sensor, refuse to move

    .PARAMETER Band
    Camera measurement object (EdgePct, StdDev, Mean, NearFar, LeftMean,
    RightMean), or $null if no frame is available.

    .PARAMETER BandAgeMs
    Age of the camera frame.

    .PARAMETER CamBlocked
    Result of the camera classifier for this frame.

    .PARAMETER Closing
    $true when the camera has seen the near/far ratio fall over consecutive
    frames, i.e. something is getting closer.

    .PARAMETER SideLeft
    $true when the left third of the frame looks intruded.

    .PARAMETER SideRight
    $true when the right third looks intruded.

    .PARAMETER TofCm
    iToF distance in cm, or $null when the sensor is absent.

    .PARAMETER TofAgeMs
    Age of the iToF reading.

    .PARAMETER UsCm
    Ultrasonic distance in cm, or $null when unavailable.

    .PARAMETER UsAgeMs
    Age of the ultrasonic reading.

    .PARAMETER SteerReady
    $false while a steer cooldown is active, so the robot does not spin in
    circles re-steering on the same view.
    #>
    param(
        $Band = $null,
        [Nullable[int]]$BandAgeMs = $null,
        [bool]$CamBlocked = $false,
        [bool]$Closing = $false,
        [bool]$SideLeft = $false,
        [bool]$SideRight = $false,
        [Nullable[int]]$TofCm = $null,
        [Nullable[int]]$TofAgeMs = $null,
        [Nullable[int]]$UsCm = $null,
        [Nullable[int]]$UsAgeMs = $null,
        [bool]$SteerReady = $true
    )

    $tof = New-FusionReading -Cm $TofCm -AgeMs $TofAgeMs -MaxAgeMs $script:FusionTofMaxAgeMs
    $us = New-FusionReading -Cm $UsCm -AgeMs $UsAgeMs -MaxAgeMs $script:FusionUsMaxAgeMs

    # Camera freshness is decided by the frame AGE alone. CamBlocked and
    # Closing are already derived from that frame by the caller, so requiring
    # the Band object as well would be redundant and would make the API
    # awkward for callers that only track age.
    $camFresh = ($null -ne $BandAgeMs) -and
                ($BandAgeMs -ge 0) -and
                ($BandAgeMs -lt $script:FusionCamMaxAgeMs)

    # A stale camera frame must not drive a decision. The classifier result is
    # only meaningful for the frame it was computed from.
    if (-not $camFresh) { $CamBlocked = $false; $Closing = $false }

    $action = 'forward'
    $reason = ''
    $thought = ''
    $source = ''
    $conflict = $false

    # ---- TIER 1: a fresh distance sensor below the stop threshold ----
    #
    # This is the only case that can stop the robot outright. Distance is
    # authoritative because it is an absolute measurement, and a false stop
    # costs a detour while a false go costs a collision.
    if ($tof.HasDist -and $tof.Cm -lt $script:FusionStopCm) {
        $action = 'avoid'
        $reason = "tof $($tof.Cm)cm"
        $thought = "tof $($tof.Cm)"
        $source = 'tof'
        # The camera disagreed if it thought the view was clear.
        $conflict = $camFresh -and (-not $CamBlocked)
    }
    elseif ($us.HasDist -and $us.Cm -lt $script:FusionStopCm) {
        $action = 'avoid'
        $reason = "us $($us.Cm)cm"
        $thought = "us $($us.Cm)"
        $source = 'us'
        $conflict = $camFresh -and (-not $CamBlocked)
    }

    # ---- TIER 2: camera pre-emption ----
    #
    # Nothing is inside the stop threshold yet, but the camera can see the
    # scene changing. Acting here is what buys the 200-500 ms the distance
    # sensors need to confirm.
    elseif ($camFresh -and $CamBlocked) {
        $action = 'avoid'
        $reason = "cam blocked"
        $thought = 'blocked'
        $source = 'cam'
    }
    elseif ($camFresh -and $Closing -and $SteerReady) {
        $action = 'steer'
        $reason = 'closing'
        $thought = 'closing'
        $source = 'cam'
    }

    # ---- TIER 3: flank intrusion while the front is clear ----
    #
    # The motors cannot strafe, so a brief turn is the only lateral response.
    # Both flanks tight is treated as blocked: there is no gap to thread.
    elseif ($camFresh -and $SideLeft -and $SideRight) {
        $action = 'avoid'
        $reason = 'both flanks'
        $thought = 'narrow gap'
        $source = 'cam'
    }
    elseif ($camFresh -and $SteerReady -and $SideLeft -and -not $SideRight) {
        $action = 'steer'
        $reason = 'flank left'
        $thought = 'side left'
        $source = 'cam'
    }
    elseif ($camFresh -and $SteerReady -and $SideRight -and -not $SideLeft) {
        $action = 'steer'
        $reason = 'flank right'
        $thought = 'side right'
        $source = 'cam'
    }

    # ---- TIER 4: inside the slow threshold ----
    elseif ($tof.HasDist -and $tof.Cm -lt $script:FusionSlowCm) {
        $action = 'slow'
        $reason = "tof $($tof.Cm)cm"
        $thought = "slow $($tof.Cm)"
        $source = 'tof'
    }
    elseif ($us.HasDist -and $us.Cm -lt $script:FusionSlowCm) {
        $action = 'slow'
        $reason = "us $($us.Cm)cm"
        $thought = "slow $($us.Cm)"
        $source = 'us'
    }

    # ---- TIER 5: no distance evidence at all ----
    #
    # Both sensors report beyond range, or neither is present. 255 is not
    # "clear" — it is "I cannot see anything", which is exactly what an
    # absorbing obstacle looks like. Creep and re-measure rather than driving
    # at full speed on no evidence.
    elseif (-not $tof.HasDist -and -not $us.HasDist) {
        if ($camFresh -and $CamBlocked) {
            $action = 'avoid'
            $reason = 'no distance + cam blocked'
            $thought = 'absorbing obj'
            $source = 'cam'
        }
        else {
            $action = 'probe'
            $reason = 'no distance evidence'
            $thought = 'probing'
            $source = 'none'
        }
    }

    # ---- TIER 6: clear ----
    else {
        $action = 'forward'
        if ($tof.HasDist) {
            $reason = "tof $($tof.Cm)cm"
            $thought = "clear $($tof.Cm)"
            $source = 'tof'
        }
        elseif ($us.HasDist) {
            $reason = "us $($us.Cm)cm"
            $thought = "clear $($us.Cm)"
            $source = 'us'
        }
        else {
            $reason = 'clear'
            $thought = 'clear'
            $source = 'none'
        }
    }

    return [pscustomobject]@{
        Action   = $action
        Reason   = $reason
        Thought  = $thought
        Source   = $source
        Conflict = $conflict
        # Exposed so callers can log sensor health without re-deriving it.
        TofFresh = $tof.Fresh
        UsFresh  = $us.Fresh
        CamFresh = $camFresh
    }
}

function Format-FusionStatus {
    <#
    .SYNOPSIS
    One-line sensor health summary for logs.

    .DESCRIPTION
    Shows each sensor's state compactly so a failing sensor is obvious in a
    log tail without parsing the decision reason.
    #>
    param(
        [Nullable[int]]$TofCm,
        [Nullable[int]]$TofAgeMs,
        [Nullable[int]]$UsCm,
        [Nullable[int]]$UsAgeMs,
        [Nullable[int]]$BandAgeMs
    )

    $tof = New-FusionReading -Cm $TofCm -AgeMs $TofAgeMs -MaxAgeMs $script:FusionTofMaxAgeMs
    $us = New-FusionReading -Cm $UsCm -AgeMs $UsAgeMs -MaxAgeMs $script:FusionUsMaxAgeMs

    $tofText = if (-not $tof.Fresh) { 'tof:--' }
               elseif ($tof.Beyond) { 'tof:>2m' }
               else { "tof:$($tof.Cm)cm" }

    $usText = if (-not $us.Fresh) { 'us:--' }
              elseif ($us.Beyond) { 'us:255' }
              else { "us:$($us.Cm)cm" }

    $camText = if ($null -eq $BandAgeMs) { 'cam:--' }
               elseif ($BandAgeMs -lt $script:FusionCamMaxAgeMs) { "cam:$($BandAgeMs)ms" }
               else { 'cam:stale' }

    return "$tofText $usText $camText"
}
