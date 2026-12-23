# BOBBY Module — AI Handoff

Last updated: 2026-11-13

Use this note to continue work with another AI model. The checked-out source
and current hardware state are authoritative; do not assume a compiled build
has been uploaded to either board.

> **Toolchain change (2026-12-23):** the PowerShell tools were removed. The
> Python tools in `tools/` are the only supported toolchain. Historical
> sections below reference the `.ps1` scripts they superseded; read them as
> the history of decisions that the Python tools inherited.

## Project

- Workspace/repository: `5.2_ESP32Cam_WIFI_Web` (ESP32-CAM web/camera firmware).
- ESP32 sketch: `5.2_ESP32Cam_WIFI_Web.ino` (repository root).
- Arduino sketch: `arduino/ArduinoCombo/ArduinoCombo.ino` (in this repository).
  It lives in its own subfolder because the Arduino IDE concatenates every
  `.ino` in a sketch folder — putting it beside `5.2_ESP32Cam_WIFI_Web.ino`
  would merge the two firmwares into one broken sketch.
- Shared protocol header: `BobbyProtocol.h`, installed as an Arduino library at
  `C:\Users\Vendor\Documents\Arduino\libraries\BobbyProtocol\`. Both sketches
  include it, so it is a dependency of this repository rather than a copy
  inside it. Keep the two sides in sync through that one file.
- WiFi credentials: `secrets.h` (gitignored). `secrets.example.h` is the
  committed template. See "WiFi credentials" below.
- Latest repository commit when this note was created: `fea2d6e` (`Tuned for the new ESP32`); worktree was clean.
- Do not copy Wi-Fi credentials into this note or into prompts.

## WiFi credentials

Credentials are **not** in the source. They live in `secrets.h`, which is
gitignored, and are pulled in by both `5.2_ESP32Cam_WIFI_Web.ino` and
`CameraWebServer.cpp`.

**First-time setup on a fresh clone:**

```
copy secrets.example.h secrets.h
```

Then edit `secrets.h` and fill in the real values:

| Macro | Meaning |
|---|---|
| `WIFI_STA_SSID` / `WIFI_STA_PASSWORD` | home/lab network the robot joins |
| `WIFI_AP_SSID` / `WIFI_AP_PASSWORD` | access point the robot creates (password >= 8 chars) |
| `WIFI_HOSTNAME` | mDNS / DHCP hostname |

If `secrets.h` is missing the build fails immediately with
`fatal error: secrets.h: No such file or directory` at the `#include` line, so
a fresh clone cannot silently compile with blank credentials.

**Why macros, not `const char *`:** a `const` at file scope has internal
linkage in C++, so defining one in a header included by two translation units
creates two separate copies. Macros have no linkage and cannot collide.

**This fixed a real duplication bug.** The credentials were previously
hardcoded in *both* files, with different variable names (`st_ssid` in the
`.ino`, `sta_ssid` in `CameraWebServer.cpp`). Changing the password in one
place left the other stale, and the two could disagree about which network the
robot joined.

**History was rewritten (2026-11-14).** The old credentials had been committed
in five commits. `git filter-repo` replaced them with the macro names across
all history, and `build/` (which contained compiled binaries with the strings
embedded) was purged entirely. Every commit hash changed, and the rewritten
history was force-pushed to `origin/main` and the `initial` tag.

Verification after the rewrite: all 233 refs scanned, zero matches for any of
the four credential strings; the old commits are unreachable and pruned.

Two consequences worth knowing:

- **Any other clone of this repository is now divergent.** It must be
  re-cloned, or reset with `git fetch origin && git reset --hard origin/main`.
  Pushing from an old clone would reintroduce the credentials.
- **A pre-rewrite backup bundle still exists** at
  `C:\Users\Vendor\bobby-repo-backup-20261114-182801.bundle`. It contains the
  old history *including the credentials*. Delete it once you are satisfied
  the rewrite is correct.

## Current implementation in source

- ESP32-CAM uses `useArduinoLED = true`; web flash commands go over the
  existing serial protocol as `AB 23 <value> FF` (`App_Flash = 35`).
- Arduino drives the external LED from exposed D10/PB2 through software
  pulse-density dimming in the Timer2 compare ISR. Timer2 remains in CTC mode
  for the microphone ADC sampling clock (~12.048 kHz); microphone/audio
  streaming remains enabled. Use a transistor or MOSFET for the LED load, not
  direct Uno-pin LED current.
- Camera UI has an “Auto image quality for weak Wi-Fi” switch. It is enabled
  by default and reported by `/status`. At RSSI <= -78 dBm for 3 seconds, the
  JPEG quality number is raised to at least 40 (smaller/lower-quality image);
  after RSSI >= -70 dBm for 15 seconds, the requested manual quality is
  restored. It does not intentionally disable audio or motor control.
- **Current checked-out Wi-Fi settings differ from older test notes:**
  `wifiRoamingEnabled = true` in `5.2_ESP32Cam_WIFI_Web.ino`, and
  `staTxPower = WIFI_POWER_19_5dBm` in `CameraWebServer.cpp`. Re-read these
  source values before testing or changing them. Higher TX power may increase
  current demand.

## Hardware and observations

- User moved the tiny antenna-select SMD jumper on the newer ESP32-CAM so the
  U.FL/external antenna path is selected instead of the PCB antenna.
- User reports a best RSSI around -41 dBm after the change (much stronger
  than previous readings as low as -87 dBm).
- User reports one reboot when signal first became very weak, followed by
  apparent stability at varying RSSI. This is encouraging but not yet
  confirmed by a captured before/after boot-count and reset-reason series.
- Earlier motor-control telemetry, before the antenna change, advanced boot
  count from 2 to 8 during a weak-RSSI test; recovery samples reported reset
  reason 9 (brownout). This correlated the event with brownouts but did not
  isolate motor load, Wi-Fi load, or their power/ground interaction.
- Current live firmware version on the boards is unknown. Confirm by checking
  `/status`, logs, and a controlled test; do not assume the current checkout
  has been flashed.

## Verification

- Current ESP32 sketch compiled successfully on 2026-11-13 with
  `arduino-cli compile --fqbn esp32:esp32:esp32:PSRAM=enabled "<sketch-folder>"`.
  A full `--clean` rebuild also passes: 1,091,561 B (83%) flash,
  70,260 B (21%) RAM.
- Arduino Uno sketch compiled successfully on 2026-11-13 with
  `arduino-cli compile --fqbn arduino:avr:uno "<ArduinoCombo-folder>"`:
  15,838 B (49%) flash, 936 B (45%) RAM.
- Hardware behavior (including antenna change, adaptive quality, roaming, LED
  handoff, brownout prevention, iToF readings, and LCD persistence) requires
  live testing; builds alone do not verify it.
- **Neither board has been reflashed with the LCD persistence fix.** The
  source is correct and compiles, but the running firmware still has the old
  behaviour until both sketches are uploaded.

## Optimization pass — Stage 1 complete (2026-11-13)

Safe, behavior-preserving cleanups applied and compiled:

- `app_httpd.cpp`: fixed `char *part_buf[64]` (64 pointers) to
  `char part_buf[64]` in `stream_handler`.
- `app_httpd.cpp`: removed ~35 unreachable lines after `return res;` in
  `capture_handler`, including a latent `fmt2rgb888` call that used an
  uninitialized `out_buf`.
- `app_httpd.cpp`: removed the unused `enum state` / `actstate` (written but
  never read).
- `app_httpd.cpp`: `status_handler` now uses bounded `snprintf` appends via a
  local `APPEND_JSON` macro instead of unbounded `sprintf`.
- `ArduinoCombo.ino`: added `serviceLcdRefresh()` which rate-limits the
  blocking I2C repaint to 250 ms; `RXpack_func` now calls it instead of
  `refreshLcdDisplay()` on every loop pass. Explicit refreshes on LCD mode and
  text-end packets are unchanged.

### Remaining optimization stages (not yet done)

- None. Stages 1-4 are complete.

## Optimization pass — Stage 4 complete (2026-11-13)

Stability and documentation work applied and compiled:

- **`/status` now exposes the adaptive-quality state**: added
  `weakLinkQuality` (true while the weak-signal JPEG profile is engaged)
  alongside the existing `autoquality` (feature enabled). This makes the
  adaptive behavior observable live instead of only in the log ring.
  Worst-case JSON is 202 of 256 bytes, and the `APPEND_JSON` macro clamps
  safely regardless.
- **`ROOT_CAUSE_AND_FIX.md` reconciled with the current source**: added a
  "Current configuration (read this first)" table at the top listing the
  actual values for roaming, TX power, LED owner, flash cap, stream FPS,
  adaptive quality, and antenna. Corrected the two stale claims that said
  roaming was disabled and TX power was 11 dBm, and noted that the
  roaming-off test run no longer describes the deployed configuration.

## Full optimization summary

| Stage | Focus | Result |
|---|---|---|
| 1 | Safe cleanups | `part_buf` bug fixed, dead code removed, bounded JSON, LCD repaint throttled to 250 ms |
| 2 | Resources | Stream FPS cap (default 15), log buffers shrunk (-4048 B RAM), no heap in audio/LCD paths |
| 3 | Structure | Shared `BobbyProtocol` library, dispatch table, `app_httpd.cpp` 1160 -> 416 lines |
| 4 | Stability/docs | `weakLinkQuality` in `/status`, docs reconciled with source |

Final build: ESP32 83% flash / 21% RAM, Uno 36% / 44%.

## Ultrasonic telemetry (2026-11-13)

The Arduino now reports its ultrasonic distance to the ESP32 so it can be
exposed over HTTP for an external controller (for example a local AI driver).

- Protocol: `AB 24 <cm> FF` (`kBobbyCmdUltrasonic = 36`), sent at 10 Hz from
  `sendUltrasonicTelemetry()` in `ArduinoCombo.ino`. The value byte is the
  distance in cm clamped to 255; 255 means "no echo / out of range".
- **Bug fixed along the way**: `model3_func()` previously called
  `Serial.println(UT_distance)`, emitting raw ASCII on the same 250000-baud
  link that carries audio frames and 0xAB packets. The ESP32 parser is a byte
  state machine that only understands `0xA5 0x5A` audio frames and `0xAB`
  packets, so that text corrupted the audio stream and was discarded. It is
  now sent as a proper framed packet.
- ESP32 side: the audio parser gained `TELEMETRY_READ_COMMAND`,
  `TELEMETRY_READ_VALUE`, and `TELEMETRY_READ_END` states, entered when
  `0xAB` appears where an audio sync byte was expected. Telemetry therefore
  cannot desynchronise the audio parser.
- `/status` exposes `ultrasonicCm` and `ultrasonicAgeMs`. The JSON buffer was
  raised from 256 to 320 bytes because the worst case grew to 265 bytes.
- Note: the Arduino's own obstacle-avoidance models still call `SR04()`
  directly, so telemetry adds one extra ping per 100 ms on top of whatever the
  active model is doing.

## UI: sticky feed, AI mode, Bootstrap 5 layout (2026-11-13)

The web UI was restructured for mobile use and to expose an AI control surface.

- **Sticky live feed**: `#stream-container` is `position: sticky` under the
  navbar, so the camera stays visible while the user scrolls down to the
  movement buttons. The feed controls (Open / Freeze / Stop) sit directly
  beneath the image, always within thumb reach.
- **AI mode panel**: a card with an Enable/Disable toggle, a status badge, and
  four live metrics (distance, sensor age, RSSI, JPEG quality) polled from
  `/status` once per second while AI mode is on.
- **AI mode does not lock the human out.** Both the AI and the person at the
  keyboard can drive. Safety comes from the Arduino's existing 1.2 s motion
  lease, not from disabling buttons.
- **Published control surface**: `window.bobby` exposes the full API to an
  external controller running in the page context — `drive()`, `stop()`,
  `setSpeed()`, `setServo()`, `setFlash()`, `setQuality()`, `setFramesize()`,
  `setFps()`, `setAutoQuality()`, `setModel()`, `setLcd()`, `sendLcdText()`,
  `status()`, and `capture()`. `drive()` renews the motion lease every 300 ms
  so a held direction does not time out.
- **Bug fixed**: `.hidden` was never defined in any stylesheet, so
  `classList.add('hidden')` in `camera.js` and `camera-settings.js` was a
  no-op — "Stop Live Feed" never actually hid the feed. Both now use
  Bootstrap's `d-none`.
- **Bootstrap 5.3 alignment**: layout uses native utilities (`d-flex`,
  `gap-2`, `flex-fill`, `row-cols-*`, `g-2`, `card`, `shadow-sm`, `rounded-3`,
  `bg-body-tertiary`, `text-bg-*`, `font-monospace`). `data/css/app.css` holds
  only what utilities cannot express: the sticky offset, the camera image
  sizing, the stale-metric colour, and touch-target minimum heights.
- Also corrected two mislabelled button hints: "Left Down" said `(A+D)` and
  "Backward" said `(D)`; they are `(A+S)` and `(S)`.

## Optimization pass — Stage 3 complete (2026-11-13)

Structure and readability work applied and compiled:

- **Shared protocol header**: new Arduino library
  `C:\Users\Vendor\Documents\Arduino\libraries\BobbyProtocol\` containing
  `BobbyProtocol.h` (namespace `BobbyProtocol`) and `library.properties`.
  It is now the single source of truth for the 0xAB framing bytes, motor
  direction values, App command bytes, LCD modes, and browser opcodes.
  Both sketches include it and alias the values locally, so the ESP32 and
  Arduino sides can no longer drift apart. This replaced three separate
  copies of the same constants.
- **`cmd_handler` dispatch table**: the ~230-line `if/else if (!strcmp(...))`
  chain became one small handler function per command plus a
  `kCmdTable[]` of `{name, handler}` pairs. The `car` command's 15-way
  value mapping is now a `kCarValues[]` lookup table. Adding a command is a
  one-line change.
- **`app_httpd.cpp` split**: 1160 -> 416 lines.
  - `app_httpd.cpp` keeps server setup, camera capture/stream, logs, and
    LittleFS asset serving.
  - `control_handlers.cpp` (new, 402 lines) holds `/control` dispatch and
    `/status`.
  - `app_httpd_internal.h` (new) holds the shared declarations.
- **Dead code removed**: ~360 lines of commented-out legacy HTML/JS that sat
  between `logs_handler` and `send_littlefs_file`.

Both sketches compile clean after the split (ESP32 83% flash / 21% RAM,
Uno 36% / 44%), with no duplicate symbols across the two translation units.

Note: the Arduino sketch lives outside this repository, so the shared header
is installed as an Arduino library rather than a repo file. A fresh machine
needs that library copied into its `libraries` folder.

## Optimization pass — Stage 2 complete (2026-11-13)

Resource reductions applied and compiled:

- **Stream frame-rate cap** (`app_httpd.cpp`): `stream_handler` previously
  captured frames back-to-back with no pacing. It now waits on a
  `vTaskDelay`-based deadline derived from `streamTargetFps` (default 15,
  range 1-30). This is the largest CPU/Wi-Fi/power reduction available and
  directly lowers the coincident-peak load associated with brownouts.
  Controllable via `/control?var=fps&val=N` and reported as `streamFps` in
  `/status`; a "Stream Frame Rate (FPS)" slider was added to the camera UI.
- **Log buffers** (`diagnostic_log.cpp`): `kFormattedLogSize` 512 -> 192 and
  `kLogCapacity` 48 -> 24. Longest existing log line is ~80 chars, so 192
  leaves ample headroom. Static RAM dropped 74284 -> 70236 bytes (-4048).
- **No heap in the audio task** (`5.2_ESP32Cam_WIFI_Web.ino`): replaced
  `client.readStringUntil()` / `String::startsWith()` with a fixed-buffer
  `readLineNoAlloc()` helper and `strncmp`. Removes per-header heap
  allocation and fragmentation on a long-running device.
- **No heap in the LCD Wi-Fi path**: `updateLcdStatus()` no longer builds
  `String` objects for the IP addresses; it formats the octets directly.
- Removed the now-unused `last_frame` / `streamStartUs` and the commented-out
  FPS debug block in `stream_handler`.

Note: `WiFi.softAPIP().toString()` still allocates one temporary `String` per
LCD Wi-Fi refresh; that path only runs when the LCD is in Wi-Fi mode and the
text changed, so it was left alone.

## Documentation caveat

`ROOT_CAUSE_AND_FIX.md` contains useful historical test evidence, but parts of
it predate the current Wi-Fi tuning. In particular, its statements that
roaming is disabled and TX power is reduced to 11 dBm may be stale. Compare
against the current values in `5.2_ESP32Cam_WIFI_Web.ino` and
`CameraWebServer.cpp` before using those statements as current configuration.

## iToF primary sensor (2026-11-13)

A VL53L0X time-of-flight sensor (GY-530 breakout) is now the primary distance
sensor; the HC-SR04 ultrasonic is secondary.

- **The GY-530 is a VL53L0X, not a VL53L1X.** 2 m range, 25 degree FoV. Use
  the `VL53L0X` library (1.3.1), not `VL53L1X`.
- Mounted above the ultrasonic, ~10-12 cm off the floor, level (not angled
  down). I2C on A4/A5 at 0x29; the LCD is at 0x27, so there is no conflict.
- **Timing budget must be 100 ms.** With the default 33 ms budget the shared
  I2C bus produced alternating 255/real readings because the LCD refresh
  collided with measurements. `startContinuous(100)` plus one retry on timeout
  gives 15/15 valid readings.
- Protocol: `AB 25 <cm> FF` (`kBobbyCmdToFDistance = 37`), sent at 5 Hz from
  `sendTofTelemetry()`. The VL53L0X reports 8190 mm when nothing is in range,
  so anything beyond `TOF_MAX_VALID_MM` is reported as 255 = "beyond range".
- `/status` exposes `tofCm` and `tofAgeMs`.
- **Why it matters:** the HC-SR04 returns 255 for "no echo", and rope posts,
  pet fur, and soft furnishings absorb the echo. So 255 from the ultrasonic
  does not mean clear. The VL53L0X measures reflected light and does not have
  this failure mode, which is why it is primary.
- If `init()` fails, the GY-530 sometimes ships with XSHUT pulled low; jumper
  it to 3.3V.

## Autonomous explorer (2026-11-13)

`tools/bobby_explore.py` drives the robot from the PC over HTTP, so changes
to it need no flashing. (The original PowerShell implementation was removed
in 2026-12; Python is the only supported toolchain.)

Sensor priority: iToF primary, ultrasonic secondary, camera floor-band
analysis as tie-breaker.

- **Camera geometry is critical.** The floor band is y 55-80% of the frame.
  The bottom ~20% is Bobby's own reflective black chassis and reads as a
  smooth obstacle if included.
- **Edge density is the discriminator**, not brightness: open floor has tile
  seams (3-17%), obstacles are smooth (0-0.4%). The decision is a 3-feature
  majority vote (edge density, std dev, near/far ratio).
- **Self-learning.** Two clusters (`clear`, `block`) are maintained as
  exponential moving averages and persisted to `learn.json`. Thresholds are
  derived from the midpoint between the clusters.
- **Stuck detection.** The sensors can all report clear while the robot cannot
  move (wheel on a rug edge, weak motor, low lip). Movement is inferred from a
  change in distance readings; `StuckMoveCm = 3` over `StuckBursts = 4`
  triggers a 4-level escalation ladder at speed 220.
- **Side awareness.** The floor band is split into left/centre/right thirds so
  a flank intrusion is noticed before Bobby drifts into it. The motors cannot
  strafe, so the response is a brief turn away.
- `tools/bobby_auto_learn.py` chains sessions with health checks
  (`bootCount`, `rssi`, `tofAgeMs`) and recovery, logging to `auto.log`.
- The direction-test tooling (removed with the PowerShell scripts)
  exercised all ten `car` directions and measured motion by frame
  difference, since a spin in place barely changes the forward distance.

### Bugs found and fixed in the explorer

1. **The learned model was never used for decisions.** `Test-Blocked` read
   hardcoded thresholds and `$model.*` only appeared in log lines, so
   "self-learning" was decorative. `Get-LearnedThresholds()` now derives the
   thresholds from the clusters, and rejects the model when the clusters are
   not separable (`clearMean - blockMean < 1.5`), falling back to defaults so
   a bad model self-corrects instead of driving into walls.
2. **The block cluster was polluted.** `Update-Cluster 'block'` recorded the
   band on every avoid, including avoids triggered purely by a distance
   sensor, which says nothing about what the floor looks like. This inverted
   the discriminator (`blockMean 7.0 > clearMean 4.1`). It now records only
   when the camera itself judged the band blocked.
3. **Side awareness fired constantly.** The flash LED is not centred on the
   camera, so one side of the frame is naturally darker even on open floor;
   comparing against the band mean reported a permanent intrusion. It now
   compares against a calibrated natural imbalance, plus a
   `SteerCooldownSec = 6` cooldown.
4. **`[int]$TotalHours` truncated decimals**, so `-TotalHours 0.07` became 0
   and the auto-runner exited immediately. Changed to `[double]`.

### The classifier was inverted (fixed 2026-11-14)

This was the single biggest cause of "Bobby refuses to move". Every tool
compared features against a threshold and treated *below* as blocked:

```powershell
if ($band.EdgePct -lt $edgeMin) { $score += 2.0 }   # WRONG
```

Measured on this robot (8 frames per class, servo 42, under the dining table):

| class | edge% | std | brightness | what it is |
|---|---|---|---|---|
| CLEAR | 11.2 (11.1–11.4) | 29.5 | 100.7 | open floor: bright and smooth |
| BLOCK | 22.7 (22.3–23.3) | 38.7 | 61.9 | chair legs: dark and busy |

Open floor has the **lower** edge and the **higher** brightness. The old rule
therefore labelled open floor as blocked, and the robot sat still on clear
tiles. The earlier model (`clearMean 45.4 / blockMean 12.1`) was trained at
servo 90, which pointed the camera at the ceiling — that is why its edge
relationship was the opposite of reality.

All four tools now use **nearest-centroid** over edge/std/brightness, which has
no sign assumption:

```powershell
$dClear = sqrt(((edge-clearEdge)/edgeScale)^2 + ((std-clearStd)/stdScale)^2 + ((mean-clearMean)/meanScale)^2)
$dBlock = sqrt(((edge-blockEdge)/edgeScale)^2 + ((std-blockStd)/stdScale)^2 + ((mean-blockMean)/meanScale)^2)
blocked = $dBlock -lt $dClear
```

Validated 16/16 on the labelled set with wide margins (dC ≈ 0.02 vs dB ≈ 1.7).
Scales are the observed class separations: `edgeScale 11.5`, `stdScale 9.2`,
`meanScale 38.8`.

**Model file schema.** `runs/learn-seed.json` uses unambiguous names because
`clearMean` was overloaded: in `bobby-cam-explore.ps1` it held *edge density*,
but in the seed file `Mean` means *brightness*. Reading the seed's brightness
into `clearMean` produced `EdgeMin = 81.3`, so every frame read blocked.

| field | meaning |
|---|---|
| `clearEdge` / `blockEdge` | edge density % |
| `clearStd` / `blockStd` | luminance std dev |
| `clearMean` / `blockMean` | brightness (0–255) |
| `edgeScale` / `stdScale` / `meanScale` | per-feature normalisation |

`bobby-cam-explore.ps1` keeps its internal `clearMean` = edge for compatibility
but reads and writes the unambiguous names at the file boundary.

### Other bugs fixed 2026-11-14

- **LCD line 2 was shifted one column.** `Set-Lcd` inserted `\n` at index 16,
  but the Arduino's `lcdRender()` splits at a *fixed* offset of 16 and the
  ESP32's `handleLcdTextCmd()` replaces every char outside 32–126 with a space.
  The newline became a space and pushed line 2 right. Now sends exactly 32
  printable chars with no separator.
- **A 5-minute run ended at 2.4 minutes.** The main loop had `try`/`finally`
  but no `catch`, so one `Copy-Item` race (the stream reader prunes frames
  every 20) aborted the whole session. Added the `catch` and guarded the copy
  with `Test-Path`.
- **`bobby-map-analyze.ps1` could never adopt a refined model.** Its gate
  required `edgeGap >= 1.5`, but the gap is *negative* (−11.46) because clear
  has the lower edge. Now requires a real separation in any one feature
  (`|edge| >= 1.5` or `|std| >= 3.0` or `|mean| >= 5.0`).

### Motor directions

All ten `car` values work and were verified live (frame-difference test,
stationary noise floor 1.42):

| `car` | UI | Motion |
|---|---|---|
| 1 | Forward (W) | strong |
| 2 | Side Right (D) | strong (arc) |
| 4 | Side Left (A) | strong (arc) |
| 5 | Backward (S) | strong |
| 6 | Left Up (A+W) | moderate |
| 7 | Right Up (D+W) | weak |
| 8 | Left Down (A+S) | weak |
| 9 | Right Down (S+D) | weak |
| 10 | Turn Right (E) | strong (spin) |
| 15 | Turn Left (Q) | strong (spin) |

The diagonals are the weakest actions because the chassis is mecanum but is
driven by a single direction byte through a 74HC595, so a diagonal is really
"two wheels forward, two sideways" and produces a slow crab rather than a
clean 45 degree move. The explorer uses the arcs for escape variety and the
diagonals in the stuck-escalation ladder.

## LCD persistence fix (2026-11-13)

The LCD blanked on every AI update. There were two independent causes, one on
each board, so **both sketches must be reflashed** for the fix.

- **Arduino** (`ArduinoCombo.ino`, `handleLcdPacket`): the `kCmdLcdMode`
  branch cleared `lcdStatusText`. The ESP32 sends a mode packet before every
  text update, so both lines went blank for the duration of each transfer.
  Removed the clear; `lcdRender()` already space-pads both lines, so stale
  characters cannot survive a shorter message.
- **ESP32** (`5.2_ESP32Cam_WIFI_Web.ino`): `noteLcdUserText()` set a 60 s
  timeout after which the log feed reclaimed the display. Replaced with a
  sticky `lcdUserTextHeld` flag, so AI text persists until something
  explicitly takes the display back (`lcd=logs`, or a mode change).
- **`control_handlers.cpp`**: selecting "Free text" in the dropdown now also
  claims the display. Previously it only set the mode, so the log feed
  overwrote the user's text within one 2 s push interval.

This affected every text mode (Free text, Bobby logs, AI mode), not just AI
mode. Wi-Fi and Motor mode were unaffected because they do not use the text
path.

## CRITICAL: Arduino I2C bus hang (2026-11-13)

**Symptom.** After ~42 minutes of continuous running the robot became
completely unresponsive: no motor commands, no telemetry, no audio. The ESP32
stayed healthy (122 min uptime, HTTP fine, camera fine), so from the outside
the robot looked alive.

**Diagnosis.** Both distance sensors went stale within 129 ms of each other
(`tofAgeMs` and `ultrasonicAgeMs` both froze at the same instant). Two
independent sensors cannot fail simultaneously — they share the I2C bus, so a
single bus hang explains both. Confirmed by three tests:

- Audio port 82 returned 150 bytes in 5 s instead of ~120 KB
- A 1.5 s forward burst at speed 200 produced a frame difference of 1.36,
  identical to the stationary noise floor (1.42) — the motors never moved
- `car=11` (which forces `model_var = 0`) did not recover it

**Root cause.** The AVR Wire library ships with `twi_timeout_us = 0`, which
**disables timeout checking entirely**. Its internal loops are unbounded:

```c
while (TWI_READY != twi_state) { ... }
```

Any bus disturbance (glitch, slave holding SDA low, hot-plugged sensor) spins
the Arduino in that loop forever. The whole sketch stops.

**Fix (applied).** Two layers, both in `ArduinoCombo.ino`:

1. `Wire.setWireTimeout(25000, true)` **before** `Wire.begin()`. 25 ms is far
   longer than any legitimate transaction here (the VL53L0X needs ~100 ms for a
   *measurement*, but each I2C transaction is sub-millisecond), so it cannot
   false-trigger. `reset_on_timeout = true` re-initialises the TWI hardware so
   the bus recovers instead of staying wedged.
2. `wdt_enable(WDTO_8S)` plus `wdt_reset()` at the top of `loop()`. If anything
   else ever blocks the main loop for 8 s the robot is useless anyway, so a
   reset is strictly better than hanging until someone power-cycles it.

**Watchdog side effects that had to be fixed at the same time.** Enabling the
watchdog exposed two pre-existing unbounded loops that would otherwise have
turned a hang into a reboot loop:

- `model2_func()` (Obstacle Avoidance) owns the main loop and never returns to
  `loop()`, so `wdt_reset()` there would never run. It now feeds the watchdog
  itself.
- Its inner `while (leftDistance < 25)` had no exit if the ultrasonic kept
  reporting a close reading. Bounded to 40 iterations (~24 s) and feeds the
  watchdog each pass.

**Not yet verified on hardware.** Both changes compile (15,916 B / 49% flash,
936 B / 45% RAM) but the Arduino has not been reflashed. The 8 s watchdog means
a hang now shows up as a reboot (visible as a `bootCount` change) rather than
silent death.

**Current hardware state (2026-11-13 15:08).** The Arduino is still hung from
the original fault: audio returns 150 bytes in 3 s instead of ~72 KB, and both
sensor ages are frozen at ~91 minutes. It needs a power cycle, then a reflash
with the fix above.

## Runtime I2C bus recovery (2026-11-15)

**Symptom.** With the replacement VL53L0X fitted and working, the robot later
reported `i2cScan = 0` — **neither** the LCD at 0x27 nor the ToF at 0x29
answering. The LCD went blank and `tofStatus` dropped to `0`. Ultrasonic kept
working, so the Uno itself was alive and the UART link was fine.

**Why the 2026-11-13 fix did not cover it.** `Wire.setWireTimeout(25000, true)`
resets the **AVR's own TWI peripheral**. It does not touch the slave. A slave
interrupted mid-byte holds SDA low, and no amount of peripheral resetting makes
it let go — only clocking SCL does. Worse, `i2cBusRecover()` existed but was
called **only** from `initTofWithRetry()` at startup, so a bus that wedged while
running stayed wedged until the board was reset.

**Second bug in `i2cBusRecover()`.** It began with:

```c
if (digitalRead(SDA_PIN) == HIGH) { /* nothing to recover */ return; }
```

That check is wrong for the runtime case. A slave holds SDA low only *between*
transactions; a probe that just failed leaves the line released. So the check
passed, recovery was skipped, and the bus stayed wedged. The early exit is gone
— nine clock pulses cost ~90 µs and are the documented recovery for both cases.

**Fix (applied, `ArduinoCombo.ino`).**

1. **Runtime recovery.** `sendTofStatus()` already probes both addresses every
   2 s. When `scan == 0` for **3 consecutive probes** (6 s), it calls
   `i2cBusRecover()`, with a 5 s cooldown so a permanently dead device cannot
   spin the recovery path. A single failed probe is normal while the LCD is
   mid-refresh, hence the streak requirement.
2. **LCD re-initialisation on reappearance.** A repaint is not enough after a
   power glitch: the HD44780 comes back in 8-bit mode and needs the 4-bit
   wake-up sequence, so writing characters produces garbage. When the LCD
   transitions absent → present, `lcdInitialize()` runs and the shadow buffers
   are cleared.
3. **Shadow-buffer invalidation.** `lcdRender()` only writes characters that
   differ from its shadow copy. If the display lost power, every character
   matches and nothing is written — the LCD stays blank forever. The shadow is
   now cleared on recovery so a full repaint is forced.
4. **`tofReady` tracks the bus.** Previously `tofReady` was set once in
   `setup()` and never cleared, so a missing sensor made `sendTofTelemetry()`
   burn the library's 500 ms timeout on every 200 ms pass. It is now derived
   from the live probe: false when 0x29 is absent (telemetry returns
   immediately), and re-armed via `tofSensor.init()` when 0x29 answers again.
   This is deliberately outside the recovery block, because the bus can come
   back on its own without the recovery path ever running.
5. **`Wire.setWireTimeout()` re-applied** after `Wire.begin()` inside
   `i2cBusRecover()`, so the timeout cannot be lost across a recovery.

**Status: compiled, not yet flashed.** 17,054 B / 52% flash, 947 B / 46% RAM.
The Uno has no USB connection (only COM3, the ESP32-CAM, is present), so it
needs to be flashed over its own cable.

**Note on the deeper cause.** The LCD and the ToF still share the Uno's I2C bus,
and the LCD generates up to 128 transactions per second. That contention is what
wedges the bus in the first place. Moving the LCD to the Pico removes it at the
source — that work is on branch `dev-pico-integration`. The recovery above makes
the robot survive the wedge; it does not prevent it.

## Frame numbering across sessions (2026-11-13)

`bobby-cam-explore.ps1` restarted `$frameIndex` at 0 every session, so a
multi-session run overwrote the previous session's frames and only the last
~80 survived. The 2-hour run produced 450 forward bursts but left only 80
frames. It now scans the folder and continues from the highest existing index.

## ToF failure investigation (2026-11-13 to 11-14)

The VL53L0X stopped working entirely: `tofAgeMs` stayed at `4294967295` (never
received) across many boots, and `tofStatus` reported `0` = `init()` failed.

**Why the original reporting was not enough.** `init()` returns `false` for
several unrelated causes — no device, XSHUT held low, unpowered module, and
address collision — and the caller cannot tell them apart. Knowing only
"init failed" does not say whether to reach for a soldering iron or a code
change.

**Diagnostic added.** The Arduino now probes the I2C bus every 2 s and reports
a bitmask in `/status` as `i2cScan`:

| `i2cScan` | Meaning | Action |
|---|---|---|
| `3` | LCD (0x27) and ToF (0x29) both ACK | Chip is alive; `init()` failed for another reason (XSHUT, timing, library) |
| `1` | LCD only | Nothing at 0x29 — XSHUT held low, or wiring |
| `0` | Nothing at all | I2C bus dead — check A4/A5 and pull-ups |

Protocol: `AB 26 <status> FF` (`kBobbyCmdTofStatus = 38`) and
`AB 27 <bitmask> FF` (`kBobbyCmdI2cScan = 39`), both resent every 2 s.

**Bug found in the first attempt.** `sendTofStatus()` was called only once from
`setup()`, which runs before the ESP32 finishes booting and starts its serial
parser, so the packet was lost and `tofStatus` stayed at `255` ("never
reported") forever. It is now resent periodically from `loop()`.

**Status: CLOSED — the ToF module is dead. Diagnosis abandoned; diagnostic
sketches removed.**

The VL53L0X stopped responding after 102 minutes of operation and never
recovered reliably. Extensive diagnosis followed — four diagnostic sketches, a
connected-vs-disconnected comparison, continuity tests, a second Uno, and direct
wiring — without isolating a fixable cause. The module is being treated as
failed and replaced.

**What was established along the way (useful for the replacement):**

- The chip is a genuine VL53L0X: model ID register `0xC0` reads `0xEE`, and
  `init()` succeeded repeatedly with plausible readings (67-381 mm).
- The failures are intermittent, not total: LCD 45% success, ToF 26% in the same
  log, with both devices dropping out together eleven times.
- Garbage readings (`23302 mm`, runs of `65535`) indicate corrupted I2C
  transfers rather than a dead chip.
- The board's pull-ups are 10k (`103` marking), which gives a 1694 ns rise time
  against the 1000 ns I2C limit. Two 4.7k resistors were added in parallel
  (`10k || 4.7k = 3.2k`, 542 ns) — correct engineering, but it did not fix it.
- A spare Uno and direct wiring (no breadboard, no Dupont leads) produced
  identical results, eliminating the microcontroller and the physical
  interconnect.

**Diagnostic sketches removed (2026-11-14).** Four sketches were written during
this investigation — `tof-diagnose`, `tof-hardware-check`, `tof-bus-latch` and
`tof-isolation` — and all have been deleted. They served their purpose and the
module is being replaced. The findings they produced are recorded below.

**For the replacement module:**

1. **Add 4.7k pull-ups** from SDA to VIN and SCL to VIN. The 10k on these boards
   is marginal for 5 V I2C at 100 kHz.
2. **Add a 100 nF capacitor** across VIN and GND, close to the module. The
   VL53L0X draws up to 40 mA peak during a measurement.
3. **Add strain relief** — hot glue where the header meets the board. The
   original failure began after 102 minutes of spins and reverses.
4. **Run a dedicated ground wire** from the module's GND directly to the Uno's
   GND pin, not through a breadboard rail.
5. **Do not resolder the new module** unless necessary. The rework on this one
   made the diagnosis murkier, not clearer.

**The robot runs on ultrasonic alone.** The explorer was updated so `us = 255`
(no echo) triggers a cautious `probe` rather than driving forward blind, which
was the main collision risk with no ToF to disambiguate. `tofStatus = 0` and
`i2cScan = 1` are reported honestly in `/status` and the explorer falls back
cleanly.

**Full diagnostic trail follows for reference.**

`i2cScan` was read after flashing and is stable at **`1`** across repeated polls:

```
i2cScan = 1   ->  bit 0 set   (LCD at 0x27 answers)
                  bit 1 clear (ToF at 0x29 does NOT answer)
tofStatus = 0 ->  init() failed
tofAgeMs = 4294967295 -> never received a single packet
```

**Standalone diagnostic result (2026-11-13 18:27, LCD still connected).** Ran
the (now removed) `tof-diagnose` sketch with the ToF connected directly to the
Uno. Output:

```
--- I2C bus scan ---
  ACK at 0x27   <- typical LCD backpack
  devices found: 1

--- probe 0x29 ---  result code 2 (NACK on address - nothing there)
--- model ID check skipped (no ACK) ---
--- library init() skipped (no ACK) ---
```

**Isolated re-test (18:33, LCD disconnected).** With the ToF alone on the bus:

```
--- I2C bus scan ---
  nothing responded
  devices found: 0

--- probe 0x29 ---  result code 2 (NACK on address - nothing there)
```

**Continuous-scan re-test (18:37).** Same result, reproduced live:

```
================ CHANGE DETECTED ================
  0x27 (LCD): no response
  0x29 (ToF): no response
```

Three independent runs, all consistent: nothing answers on the bus.

`Wire.endTransmission()` code **2 = NACK on address**, the definitive "no device
at that address" signal. A full 1-126 scan found nothing at all.

**What the two runs together prove.** In the first run the LCD ACKed at 0x27 on
A4/A5, so the Uno's I2C peripheral, the pull-ups and the bus are all working. In
the second run the ToF alone answered nothing. The fault is therefore confined
to the ToF's own wiring or the module itself — every other element has been
independently verified.

**Hardware check (2026-11-14 10:14).** Ran
the (now removed) `tof-hardware-check` sketch, which measures the electrical
conditions a VL53L0X needs rather than just probing the address:

```
--- idle line levels ---
  SDA: external pull-up HIGH, with internal HIGH
  SCL: external pull-up HIGH, with internal HIGH
  OK: both lines idle HIGH with external pull-ups.

--- bus recovery ---
  (not needed - bus already free)

--- address sweep (with timing) ---
  ACK at 0x27  (140 us)  <- LCD backpack
  devices found: 1
```

Every electrical condition is satisfied:

| Check | Result |
|---|---|
| SDA/SCL idle levels | HIGH with external pull-ups |
| External pull-ups present | Yes - not relying on the AVR's weak internal ones |
| Bus wedged or shorted | No - recovery was not needed |
| Uno I2C peripheral | Working - LCD ACKs in 140 us |
| Address collision | None - full sweep found only 0x27 |

**Conclusion (2026-11-14): the ToF is unreachable, and every electrical cause is
eliminated. The fault is the module's own leads or the module itself.**

Four independent diagnostic runs, all consistent:

| Time | LCD | ToF | Conclusion |
|---|---|---|---|
| 18:27 | ACK at 0x27 | NACK | Bus works, ToF absent |
| 18:33 | disconnected | NACK | Nothing on bus |
| 18:37 | disconnected | NACK | Nothing on bus |
| 10:14 | ACK at 0x27 (140 us) | NACK | All electrical checks pass |

The 18:27 and 10:14 runs are decisive: the LCD ACKed on A4/A5, proving the Uno's
I2C peripheral, pull-ups and bus all work. The ToF never answered in any run, at
any address, with XSHUT confirmed high and VIN within spec.

The module worked for 102 minutes, then stopped after the robot had been
spinning and reversing. A physical failure is consistent with that history.

**UPDATE (2026-11-14 12:08): the module now BLOCKS the bus, which is a
different and more specific fault.**

A connected-vs-disconnected comparison with the (now removed) `tof-hardware-check` sketch gave the
decisive evidence:

| | ToF **disconnected** | ToF **connected** |
|---|---|---|
| Idle levels | Both HIGH, external pull-ups | Both HIGH, external pull-ups |
| LCD at 0x27 | ACK in **140 us** | **times out** |
| Devices found | 1 | **0** |
| Verdict | Bus healthy, ToF absent | Bus blocked |

Connecting the ToF breaks the bus; disconnecting it restores it.

**Why this rules out a dead chip.** A dead chip simply does not answer. It
cannot prevent *other* devices from answering. With the ToF connected, even the
LCD stops responding.

**The timing proves it.** The sketch sets a 25 ms Wire timeout, and every probe
reports `25044 us`. A healthy NACK is ~140 us (what the LCD returns). A 25 ms
timeout means the transaction never started — a line is being held LOW.

**BREAKTHROUGH (2026-11-14 13:05): the ToF WORKS. The bus is intermittent for
ALL devices, including the LCD.**

A long continuous-scan log settled it. The ToF answered repeatedly with valid
data:

```
13:03:44  ACK at 0x27, ACK at 0x29, devices found: 2
          register 0xC0 = 0xEE  MATCHES the VL53L0X
          init() SUCCEEDED
          readings: 119, 122, 122, 121, 121 mm
```

And again at 13:03:53 (111-113 mm), 13:04:00 (374-381 mm), 13:05:20
(149, 96, 112, 242, 176 mm). The chip is alive, correctly identified, and
producing plausible distances.

**The decisive observation is the LCD column.** The LCD is a known-good device
that has worked for months, yet it flickers in the same log:

| Time | LCD | ToF |
|---|---|---|
| 12:53:28 | ACK | no |
| 12:53:43 | **no** | no |
| 12:55:09 | **no** | **ACK** |
| 13:03:44 | ACK | ACK |
| 13:04:06 | **no** | no |
| 13:05:20 | ACK | ACK |

At 12:55:09 the ToF answered while the LCD did **not**. That is impossible if
the ToF were blocking the bus. Both devices drop out independently and
together, which means the fault is the **bus itself**, not either module.

**Garbage readings confirm signal integrity.** The log also shows
`23302 mm` (23 metres, impossible for a 2 m sensor) and runs of `65535`
(0xFFFF, the library's "no reading" sentinel). A single corrupted bit in the
range register produces exactly this. That is a **signal integrity** problem,
not a dead chip.

**Revised diagnosis: marginal I2C signal integrity.** Causes, in order:

1. **Weak or missing pull-ups.** The hardware check reported external pull-ups
   present, but "present" does not mean "adequate". 10k is marginal; 4.7k is
   correct. Long or capacitive wiring needs the stronger value.
2. **Poor ground reference.** If the sensor's GND returns through a different
   path than the Uno's, the logic thresholds shift and bits misread. This is the
   most common cause of an intermittent bus that works "sometimes".
3. **Loose breadboard or Dupont contacts.** The robot vibrates; contacts that
   are merely touching will drop out.
4. **Wire length and routing.** Long unshielded leads next to motor wiring pick
   up switching noise.
5. **5 V rail sagging.** The ESP32-CAM, LCD, servo and ToF share one rail.

**RESULT OF THE 4.7k PULL-UP FIX (2026-11-14 14:43): did NOT solve it.**

The two 4.7k resistors were soldered in parallel with the board's 10k ones
(`10k || 4.7k = 3.2k`, rise time 542 ns vs the 1000 ns limit). The bus still
fails intermittently, and the failure pattern is the important finding:

| Device | ACK | No response | Success rate |
|---|---|---|---|
| LCD (0x27) | 14 | 17 | **45%** |
| ToF (0x29) | 8 | 23 | **26%** |

**Both devices fail together, repeatedly** - eleven times in one log both went
silent at the same instant. Twice, one worked while the other did not
(14:41:16 LCD only, 14:41:32 ToF only).

This rules out weak pull-ups as the root cause. If rise time were the problem,
the 3.2k fix would have improved things. It did not. The fault is **upstream of
signal integrity** - in the ground or power distribution, which both devices
share.

**UNO SWAP + DIRECT WIRING TEST (2026-11-14 15:36): identical results.**

The user tried a spare Uno **with direct wiring** (no breadboard, no shared
rails) and got the same failure rate. That eliminates nearly everything:

| Ruled out | Why |
|---|---|
| Uno's I2C peripheral | Two different boards, same result |
| Uno's firmware | Same sketch, same result |
| Uno's USB/serial path | Same result |
| Breadboard | Direct wiring, same result |
| Dupont leads | Direct wiring, same result |
| Weak pull-ups | 4.7k added, no change |

**What is left:** the 5 V supply, the ground, the sensors, and **the diagnostic
sketch itself**.

**The flaw in every test so far.** Every previous sketch probed 0x27 (LCD) and
0x29 (ToF) back to back on every pass. "Both fail together" was read as "the bus
is bad", but there is another explanation that fits the same data:

> The LCD backpack is corrupting the bus, and the ToF is an innocent bystander
> that fails because the bus is already wedged when its turn comes.

A PCF8574-based LCD backpack is a known offender - it can hold SDA low if
interrupted mid-byte, and it latches up on a glitched START. If that is
happening, **probing the LCD is what breaks the bus**, and every test did
exactly that immediately before probing the ToF. That also explains why the ToF
sits at 26% while the LCD is at 45%: the ToF is always probed *second*, after
the LCD has had a chance to wedge things.

**Next test: the (now removed) `tof-isolation` sketch.** It never addresses 0x27 - only 0x29, 200
times, with a success-rate report. Disconnect the LCD entirely for the run.

| Result | Meaning |
|---|---|
| 98% or better | The LCD backpack was corrupting the bus. ToF is fine. |
| 80-97% | LCD is not the only problem - check ground and 5 V |
| Below 80% | LCD is not the cause - fault is the ToF's power, ground, or module |

It also counts how often a failed probe left a line held low and had to be freed
by clocking, which directly measures bus corruption.

**Revised actions, in order:**

1. **Run the (now removed) `tof-isolation` sketch with the LCD disconnected.** This is the test
   that distinguishes "LCD corrupts the bus" from "ToF is faulty".
2. **Measure the ground.** Resistance from the Uno's GND pin to the ToF's GND
   pin. Should read **< 1 ohm**.
3. **Measure the 5 V rail** while the diagnostic runs. Should be steady at
   4.9-5.1 V.
4. **Add a 100 nF capacitor** across the ToF's VIN and GND, close to the module.

**Why the ToF is worse than the LCD (26% vs 45%).** The ToF is further down the
wire or on a weaker ground path. That asymmetry is a hint that the ground or
wiring to the ToF specifically is marginal, rather than the bus being uniformly
bad.

**The pull-ups were still the right thing to add.** The rise-time arithmetic was
correct (10k gives 1694 ns, exceeding the 1000 ns I2C limit), and 3.2k is the
correct value. They simply were not the root cause. Leave them in place.

**Original actions list (superseded by the above):**

1. **Add 4.7k pull-ups** from SDA to 5V and SCL to 5V, in parallel with the
   board's existing 10k ones. This is the single most likely fix.
2. **Check the ground.** Run a dedicated ground wire from the ToF's GND directly
   to the Uno's GND pin, not through a breadboard rail.
3. **Shorten and separate the I2C wires** from motor wiring.
4. **Reseat every Dupont connector**, or solder the connections.
5. **Add a 100 nF capacitor** across the ToF's VIN and GND, close to the module.

**Reference design and component values (2026-11-14).** No public GY-530
schematic exists - GitHub search returns zero repositories, and the usual
datasheet mirrors are dead links. The GY-530 is a generic Chinese breakout with
no published documentation. The closest authoritative reference is Pololu's
VL53L0X carrier, which uses the same chip:

- Schematic: `pololu.com/file/0J1188/vl53l0x-vl53l1x-vl53l3cx-vl53l4cd-time-of-flight-sensor-schematic.pdf`
- Product page: `pololu.com/product/2490`

Confirmed specifications from that documentation:

| Spec | Value |
|---|---|
| Operating voltage | 2.6 V to 5.5 V |
| Active ranging current | 20 mA typical, **40 mA peak** |
| Regulator output (VDD) | 2.8 V, ~100 mA available |
| I2C speed | up to 400 kHz |
| Default address | 0x29 |

**Important detail:** the SCL and SDA level shifters pull the lines high **to
VIN**, not to 2.8 V. With VIN = 5 V the bus idles at 5 V, which is what the
hardware check measured.

**The 40 mA peak current is why the 100 nF capacitor matters.** If the 5 V rail
is shared with the ESP32-CAM and servo, a 40 mA spike during each measurement
can sag the rail enough to corrupt the transfer - which matches the garbage
readings (`23302 mm`) seen in the log. So the pull-ups address signal integrity
and the capacitor addresses power sag; both mechanisms are plausible and both
are cheap to fix.

**The module's own pull-ups are 10k.** The two resistors marked `103` on the
GY-530 are the I2C pull-ups. `10k || 4.7k = 3.2k`, which is the correct value
for 5 V I2C at 100 kHz with robot-length wiring.

**Since no schematic exists, measure rather than assume.** With the module
unpowered, confirm each `103` resistor connects between a header pin (SDA or
SCL) and VIN. Then power it and measure SDA-to-GND and SCL-to-GND with nothing
transmitting - should read close to VIN. A significantly lower reading confirms
the pull-ups are too weak for the bus capacitance.

**The module is NOT faulty.** Do not replace it. The two spares on order are
still useful as backups, but the current module works.

**Earlier note (superseded).** An intermediate resolder appeared to fix the
sensor. That was a different, transient state; the later continuous-scan log
showed the module answering correctly while the LCD dropped out, proving the
fault is bus-level rather than module-level.

**Two spare VL53L0X modules have been ordered** as replacements/backups. They
match the current firmware, so they are drop-in — no code change needed.

**Prevent the repeat.** The original failure was vibration cracking a header
joint. Add strain relief where the header meets the board (a dab of hot glue),
or mount the module so the wires cannot tug on the pins.

**The robot remains fully usable on ultrasonic alone.** The explorer was already
updated so `us = 255` (no echo) triggers a cautious `probe` rather than driving
forward blind, which was the main collision risk with no ToF to disambiguate.
`tofStatus = 0` and `i2cScan = 1` are reported honestly in `/status` and the
explorer falls back cleanly.

**If replacing, consider:** a VL53L1X instead of a VL53L0X. It has a longer
range (4 m vs 2 m) and a narrower, more directional beam, which suits obstacle
detection better. It needs a different library (`VL53L1X`, not `VL53L0X`) and a
different init sequence, so the firmware would need a small change — but the
protocol, telemetry and explorer logic would all stay the same.

**Ruled out by measurement:**

- **XSHUT is at 3.3 V** — the chip is NOT held in reset.
- **Supply voltage** — the GY-530 breakout has an onboard regulator and level
  shifters, so VIN accepts 2.6-5.5 V and 5 V is fine. (An earlier note in this
  file wrongly said VIN must be 3.3 V.)
- **I2C bus / A4 / A5 / pull-ups** — the LCD ACKed at 0x27 on the same pins.
- **Address collision** — a full 1-126 scan found nothing, so there is no
  conflicting device.

**Decisive test (no robot needed).** Upload a bare I2C scanner to the Uno with
only the ToF connected. `found 0x29` means the chip is alive and the fault is
in the robot's wiring; nothing at 0x29 means check XSHUT and power.

This test was run — see the four diagnostic results above. It found nothing at
0x29, which is what led to the "leads or module" conclusion. Resoldering later
proved it was the module's header joints.

**Corrected failure timeline (an earlier note in this file was wrong).**
`tof 255cm` in `cam.log` is **not** a failure — the Arduino reports 255 when the
reading is beyond 2 m, which is normal facing open space. It appeared 52 times
while the sensor was working. The real failure signal is `tofAgeMs`, which is
not in `cam.log`.

The actual death was at **13:38:26**, derived from the runner's own
`iToF stale (age 112759ms)` at 13:40:19. Critically, **both sensors died within
a 20-second window**:

```
13:38:18  probe    both 255 + cam clear    <- both sensors alive
13:38:38  stop     no distance sensor      <- both dead
```

Two independent sensors — one I2C, one GPIO — cannot fail simultaneously from
their own faults. They share only the Arduino, so that event was the I2C bus
hang described above, not a ToF failure. The current `i2cScan = 1` is a
separate, newer, physical problem.

**Software mitigations added at the same time.** Two failure modes are fixable
in firmware, so both are now handled before giving up:

- **Power-up race.** The Uno boots faster than the GY-530's regulator settles,
  so the first probe can land before the module answers. `initTofWithRetry()`
  makes three attempts with a 120 ms gap.
- **Wedged bus.** A slave interrupted mid-byte can hold SDA low forever, which
  makes every transfer fail until the bus is clocked free. `i2cBusRecover()`
  bit-bangs up to nine SCL pulses, issues a STOP, then re-arms the TWI
  peripheral with `Wire.begin()`. It runs before each init attempt.

Note: `Wire.begin()` does **not** reset the I2C timeout. Verified in the AVR
library source — `twi_init()` leaves `twi_timeout_us` untouched; only
`twi_setTimeoutInMicros()` writes it. So the recovery path cannot silently
reintroduce the bus-hang bug.

**Interim operation.** The robot runs on ultrasonic alone. The explorer was
updated so `us = 255` (no echo) triggers a cautious `probe` rather than driving
forward blind, which was a real collision risk with no ToF to disambiguate.

## Servo: continuous-rotation replaced with MG90S (2026-11-13)

The original camera servo was **continuous-rotation**, not positional. Measured
directly: the same angle commanded three times, 3 s apart, produced frame
differences of **54.2** on a 0-255 luma scale, against a stationary noise floor
of **1.42**. With no servo command at all, frames 5 s apart differed by **31.6**.

Consequence: `servo=N` was a *speed*, not an angle. The camera never settled, so
`Invoke-ServoSweep` was measuring the same drifting view at every "angle", and
side-awareness fired on drift artefacts rather than real intrusions.

**Replacement: MG90S** (positional, metal gear). Code updated to match:

- **Arduino** (`ArduinoCombo.ino`): clamp changed from `1..180` to **`10..170`**.
  An MG90S driven to its mechanical stop stalls and draws stall current
  continuously, which browns out the shared 5 V rail — and this robot has
  already logged brownout resets (reason 9). Also fixed a latent bug in
  `Servo_Move()`: it wrote the angle *before* clamping, so an out-of-range value
  drove the servo to the stop for one cycle.
- **Explorer** (`bobby-cam-explore.ps1`): sweep angles changed from
  `20,45,70,95,120,145` to **`30,60,90,120,150`**, symmetric about 90 so the
  forward view is always sampled. New `-ServoCenter` parameter replaces the
  hardcoded 45.
- **All other tools** updated from 45/60 to 90.
- **Web UI** (`index.html`): slider range changed from `0..180` to `10..170`.

**Why 90 is centre:** the Arduino's own models (`model3_func`, `model4_func`)
all call `MOTORservo.write(90)` for straight ahead. The explorer previously
assumed 45 was forward, which would have aimed the camera 45 degrees off-axis
and called it "straight ahead".

**Correction (2026-11-14): the camera is mounted tilted, so 90 is NOT the
useful angle.** 90 is mechanically centred, but on this chassis it points at
the ceiling. Measured by sweeping the servo while stationary on open floor:

| servo | edge% | std | near/far | what the camera sees |
|---|---|---|---|---|
| 40 | 33.8 | 25.1 | 1.23 | floor fills the lower frame — **best** |
| 45 | 33.8 | 25.2 | 1.23 | floor fills the lower frame — **best** |
| 50 | 32.6 | 26.7 | 0.87 | floor + furniture legs |
| 55 | 30.8 | 28.3 | 1.25 | floor + furniture legs |
| 60 | 25.3 | 26.3 | 0.88 | desk and a person |
| 70 | 21.8 | 25.5 | 0.88 | desk and a person |
| 80 | 16.4 | 29.1 | 0.59 | ceiling |
| 90 | 13.2 | 23.3 | 0.68 | ceiling |

`ServoCenter` is now **42** in both explorers, and the sweep is
`@(35,40,45,50,55)`. At 90 the camera saw the ceiling, which is why the model
trained at that angle had its edge relationship inverted (see "The classifier
was inverted" above). If the camera is ever re-mounted, re-run this sweep
before trusting any learned model.

**Installation notes:**

- Mount the servo horn so `write(90)` points the camera straight ahead. If it is
  off, adjust `-ServoCenter` rather than re-mounting.
- An MG90S draws ~200 mA idle and up to 700 mA stalled. If it shares the Uno's
  5 V rail with the ESP32-CAM, add a capacitor or give it its own supply,
  otherwise brownouts will return.

## Per-motor-group speed control (2026-12-21)

Added for future use; nothing calls it yet. The existing `speed` command and
`Motor()` path are unchanged and remain the normal way to drive.

**Protocol:** `kBobbyCmdMotorGroup = 41`. The 4-byte packet carries one value
byte, but the command needs two (mask + speed), so it arrives as a **pair of
packets on the same command**: mask first, then speed. The Uno latches the
mask in `pendingGroupMask` and applies it when the speed arrives. A mask with
no speed does nothing; a speed with no mask applies to no group.

**Mask bits:**

| Bit | Group |
|---|---|
| 0x01 | front-left |
| 0x02 | front-right |
| 0x04 | rear-left |
| 0x08 | rear-right |

**HTTP:** `/control?var=motorgroup&val=<mask>,<speed>` — e.g. `val=5,180`
sets the left side (FL+RL = 0x05) to 180.

**Hardware reality:** the Uno has two PWM channels (D5 = left side, D6 =
right side), so the four groups collapse to two speeds. The full 4-bit mask
is kept so the protocol is already correct for a future board with four PWM
channels. Adding per-wheel PWM would need D3/D11, which are Timer2 pins
already used by the mic sampler ISR and the flash LED PWM.

**Uno:** `MotorGroup(mask, speed)` writes the matching PWM pin(s) only. It
does **not** touch the direction latch — the current direction byte stays
whatever the last `Motor()` call set. This is for differential-speed tricks
(arc turns, drift compensation) on top of an established direction.

**What it enables:**
- Arc turns instead of spin-then-drive
- Drift compensation for the weak right motor
- Asymmetric pivot turns during avoids
- Proper mecanum strafing (the wheels are wasted on spin turns today)

Compiles: ESP32 1,092,157 B (83%), Uno 15,878 B (49%) / 985 B RAM (48%).

## Safe resume prompt

> Read `AI_HANDOFF.md`, then inspect the current source and `git status` before
> proposing or editing anything. Treat source as authoritative over stale
> notes. Preserve existing user changes, do not expose credentials, and make
> only the requested change. Run the smallest relevant compile/test and report
> whether the boards need reflashing. Do not claim hardware behavior is fixed
> without fresh telemetry.
