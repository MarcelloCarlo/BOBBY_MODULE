# BOBBY Module — AI Handoff

Last updated: 2026-11-13

Use this note to continue work with another AI model. The checked-out source
and current hardware state are authoritative; do not assume a compiled build
has been uploaded to either board.

## Project

- Workspace/repository: `5.2_ESP32Cam_WIFI_Web` (ESP32-CAM web/camera firmware).
- ESP32 sketch: `5.2_ESP32Cam_WIFI_Web.ino`.
- Arduino sketch: `C:\Users\Vendor\Documents\Arduino\Robot APP And Web Code\Arduino Combo\ArduinoCombo\ArduinoCombo.ino`
  (outside this repository).
- Latest repository commit when this note was created: `fea2d6e` (`Tuned for the new ESP32`); worktree was clean.
- Do not copy Wi-Fi credentials into this note or into prompts.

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

`tools/bobby-cam-explore.ps1` drives the robot from the PC over HTTP. It is
PowerShell-only, so changes to it need no flashing.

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
- `tools/bobby-auto-learn.ps1` chains sessions with health checks
  (`bootCount`, `rssi`, `tofAgeMs`) and recovery, logging to `auto.log`.
- `tools/bobby-test-directions.ps1` exercises all ten `car` directions and
  measures motion by frame difference, since a spin in place barely changes
  the forward distance.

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

## Safe resume prompt

> Read `AI_HANDOFF.md`, then inspect the current source and `git status` before
> proposing or editing anything. Treat source as authoritative over stale
> notes. Preserve existing user changes, do not expose credentials, and make
> only the requested change. Run the smallest relevant compile/test and report
> whether the boards need reflashing. Do not claim hardware behavior is fixed
> without fresh telemetry.
