# ESP32-CAM Random Reboot Investigation

## Current configuration (read this first)

This document is a chronological investigation log, so older sections describe
settings that are no longer in the source. The values below reflect the
current checked-out code as of 2026-11-13:

| Setting | Current value | Where |
|---|---|---|
| Wi-Fi roaming scans | **enabled** (`wifiRoamingEnabled = true`) | `5.2_ESP32Cam_WIFI_Web.ino` |
| Radio TX power | **`WIFI_POWER_19_5dBm`** | `CameraWebServer.cpp` |
| Flash LED owner | **Arduino** (`useArduinoLED = true`), D10 via `AB 23 <val> FF` | `5.2_ESP32Cam_WIFI_Web.ino`, `ArduinoCombo.ino` |
| Flash duty cap | **none** (full 0-255 accepted) | `control_handlers.cpp` |
| Stream frame rate | **capped, default 15 FPS** (1-30) | `app_httpd_internal.h` |
| Adaptive JPEG quality | **enabled by default**, weak profile at RSSI <= -78 dBm | `5.2_ESP32Cam_WIFI_Web.ino` |
| Ultrasonic telemetry | **10 Hz**, `AB 24 <cm> FF` from Arduino, exposed as `ultrasonicCm` | `ArduinoCombo.ino`, `5.2_ESP32Cam_WIFI_Web.ino` |
| Antenna | **external U.FL** (SMD jumper moved); best observed RSSI ~-41 dBm | hardware |

`/status` reports `autoquality` (feature enabled), `weakLinkQuality` (weak
profile currently engaged), and `ultrasonicCm` / `ultrasonicAgeMs` (latest
distance in cm, and how long ago it was measured) so the adaptive behavior and
sensor state can be observed live.

## Current conclusion

Some observed resets reported `resetReason: 9`, which ESP-IDF 5.1 defines as
`ESP_RST_BROWNOUT`. This confirms a brownout reset on those boots; it does not
show whether the cause was inadequate supply/regulator margin or a workload
that exposed that margin. The 5 V and 3.3 V rails have not been measured under
load, so the electrical root cause is not confirmed. A new LED sweep correlated
with brownout resets, and the firmware now caps flash duty at 128/255. The cap
survived a short high-command test, but the restart problem cannot yet be
declared fixed.

The latest firmware has Wi-Fi roaming scans disabled, with normal reconnects
retained. No unexpected restart was observed during about 20 minutes of
status, page, camera-capture, and live-stream testing at strong Wi-Fi signal.
This is encouraging but does not exercise the weak-signal condition that
triggers roaming and is not mission-duration qualification.

## Framesize/quality guard

**Update (removed at user request):** the framesize/quality/LED guard clamps
described below were removed from the firmware at the user's explicit request,
restoring the full OV2640 ranges: framesize 0–13 (UXGA), JPEG quality 0–63,
and flash LED 0–255. The web UI sliders match. The soft-start LED ramp was
kept (it softens current steps without limiting brightness). The evidence
below documents why the guards were added; with them removed, the documented
brownout configurations (HD + quality 10 + LED 128; LED 192+ under streaming;
VGA + quality 10 sustained) are reachable again and are expected to brown out
the board on the current marginal supplies. The supply fix (bulk capacitance,
adequate 5 V source, regulator dropout) remains the actual outstanding issue.

The `/control` endpoint previously clamped camera settings to safe ranges
before applying them: frame size to VGA or smaller (`kMaxFramesize = FRAMESIZE_VGA`)
and JPEG quality to 10–63 (`kMinJpegQuality = 10`, `kMaxJpegQuality = 63`).
The web UI sliders used the same ranges, and direct HTTP requests above the
limits were clamped rather than rejected so the UI and device state stayed in
sync. This guard prevented the HD/XGA + low-quality-number configurations that
reproduced boot loops in the parameter sweep (18 resets at HD + quality 10 +
LED 128; 12 spontaneous resets at VGA + quality 12 + LED 128).

The guard is trigger avoidance, not a fix: a worst-case test at the *allowed*
configuration (VGA + quality 10 + LED 128) still browned out after about 40
seconds — with the live stream not even running. Boot count rose 2 to 6 and
the recovery reason was 9.

## Worst-case retest with live stream

After the guard-limit brownout above, the stream server on port 81 was found
hung: it accepted TCP connections but returned 0 bytes, while port 80 kept
working and `/capture` returned valid JPEGs (camera driver healthy). A reboot
restored the stream. The hang left no log evidence because the stream handler
never logged its lifecycle; the current firmware adds that logging (below).

A full worst-case retest then ran with the stream verified flowing:

- Load: VGA + quality 10 + flash LED 128 + live MJPEG stream + 5-second
  status polling + passive 115200 baud serial capture.
- Result: 66,586,842 stream bytes over about 235 seconds (~283 KB/s), 47/47
  status polls succeeded, boot count stayed 2, uptime advanced smoothly, and
  the serial capture recorded 0 characters (no ROM brownout banners).
- About 190 of those seconds were at the full LED + camera + stream load —
  the same load that browned out in about 40 seconds in the prior test
  without the stream.

The identical load passing for 190+ seconds in one run and failing at 40
seconds in another indicates the resets are stochastic coincident-peak
events, not a deterministic load threshold. This is consistent with a supply
that is marginal under coincident Wi-Fi TX + camera + LED current peaks, but
the rails remain unmeasured.

## Stream lifecycle logging

`stream_handler` now records stream connections in the diagnostic log ring:
"Stream client connected" on entry and "Stream ended after N frames (res=E)"
on exit, where the `esp_err_t` code distinguishes client disconnects
(`ESP_ERR_HTTPD_RESP_SEND`, 0xB006) from other failures. If the port-81 hang
recurs, `/logs` will now show whether the worker is stuck (a connect entry
with no matching end entry) instead of failing silently. The stream server
already inherits 5-second `recv_wait_timeout`/`send_wait_timeout` defaults
from `HTTPD_DEFAULT_CONFIG()`, so no timeout changes were needed.

## Reset-during-flash anomalies

Two routine resets initiated by the PC (an esptool `--after hard_reset` and
an Arduino upload's RTS reset) each came back with boot count reset to 2 and
reset reason 9. A plain external reset should preserve the RTC-noinit boot
counter and report reason 1 or 2. The invalidated RTC magic and brownout
reason on both events suggest the board also glitched during those reset
sequences — further marginal-supply evidence, though the interpretation is
not certain.

## Arduino-powered robot test (2026-11-12)

The board was moved from PC USB power to the robot's Arduino 5 V rail for a
real-time test, with a Wi-Fi monitor polling `/status` every 5 seconds and
`/logs` every 30 seconds throughout the transition.

- Before disconnect: stable at boot count 2, RSSI about -60 dBm.
- During the transition (about 15:04:43): the board entered a brownout boot
  loop — 13 resets in about 20 seconds (boot 2 to 15), then a second loop of
  4 more (15 to 19).
- The looping continued in waves: boot 19 to 34 (15:09), 34 to 56 (15:10),
  56 to 67 (15:11), 67 to 76 (15:12), 76 to 80 (15:13). In total the boot
  count rose from 2 to 80 — 78 brownout resets, every sampled recovery
  reporting reason 9.
- After about 15:14 the board stabilized at boot 80 and has held (uptime
  advancing, stream client connected, RSSI -57 to -77 dBm, channel roamed
  6 to 10/11).
- The stream lifecycle logging captured a stream client connect during the
  stable phase; no unmatched connect-without-end signature appeared.

Interpretation: the Arduino's 5 V rail cannot supply the ESP32-CAM's boot and
Wi-Fi association surge. The board eventually boots through, then loops again
under load — the same stochastic coincident-peak signature seen on PC USB
power, now reproduced on a second, independent supply. This is the strongest
evidence yet that the supply is the root cause, though rails remain unmeasured.
A bulk capacitor (470-1000 µF) across the ESP32-CAM's 5 V and GND is the
next mitigation to test.

## Single 220 µF capacitor test (2026-11-12)

With the board still on the Arduino 5 V rail, a single 220 µF electrolytic
was the available bulk capacitance (470–1000 µF was not on hand). A watch
polling `/status` every 5 seconds and `/logs` every 30 seconds ran from about
15:26 to 15:37.

- Power-up at about 15:25: one brownout reset, then stable — versus 13
  resets in the first 20 seconds of the bare-rail power-up in the prior test.
- Wave 1 at 15:28:08: boot count 2 to 4 (2 resets), with the stream client
  connected.
- Wave 2 at 15:29:43: boot count 4 to 9 (5 resets, 4 of them rapid — a
  boot-loop signature), again with the stream client connected.
- From 15:29:43 to the end of the watch at 15:37:43: 8 minutes stable at
  boot count 9, uptime reaching 477 seconds, stream client connected
  throughout, RSSI -58 to -62 dBm.
- Total: 7 brownout resets in the first ~5 minutes, every sampled recovery
  reporting reason 9. RSSI stayed good (-58 to -69) across the whole watch,
  ruling out weak-signal TX current as the trigger for the waves.
- The boot counter climbed continuously 2 to 9 and was never scrubbed after
  the ~15:25 power-up, so the physical configuration was constant through
  all 7 resets.

Interpretation: the single 220 µF reduced the power-up brownout loop from 13
resets to 1 and lengthened the stable windows between reset waves, but did
not eliminate runtime brownouts under streaming load. This is consistent
with the capacitor absorbing short transient dips while the rail remains
unable to supply coincident Wi-Fi TX + camera peaks. One caveat: whether the
capacitor was already wired in at the 15:25 power-up was not confirmed, so
the power-up comparison is provisional. Next steps: parallel a second 220 µF
(440 µF total, lower ESR) and re-run the same watch; measure the 5 V rail
under load; and identify the board's regulator to determine its dropout
headroom.

## Reboot-related firmware changes

- Startup now aborts if LittleFS mounting or camera initialization fails;
  network and audio services do not start after either failure.
- Brownout detection remains enabled so resets are not hidden.
- `/status` reports boot count, reset reason, and uptime.
- The flash LED command previously clamped its PWM duty to 128/255; that cap
  has been removed at the user's request and the full 0–255 range is now
  accepted (the soft-start ramp is retained). See the framesize/quality guard
  section for the brownout evidence behind the original cap.
- Serial is initialized before the startup banner. The banner has one call in
  `setup()` and prints once per boot. An unexpected reboot will also print it
  once again, preserving evidence of that reboot.
- Wi-Fi roaming scans were disabled during the earlier brownout
  investigation. **The current checked-out source has
  `wifiRoamingEnabled = true`** in `5.2_ESP32Cam_WIFI_Web.ino`; normal
  reconnect attempts remain enabled as well. Re-read that constant before
  interpreting any older test result below.
- Radio TX power was reduced to `WIFI_POWER_11dBm` as a diagnostic load
  reduction. **The current checked-out source has
  `staTxPower = WIFI_POWER_19_5dBm`** in `CameraWebServer.cpp`. Higher TX
  power increases current demand, which matters for the brownout work.
- The stream handler logs stream connections and disconnections to the
  diagnostic log ring, so a hung stream worker is visible in `/logs`.

The startup banner's source placement is verified, but the serial monitor did
not capture its text during the latest tests.

## Reset evidence

- In an earlier five-minute page/status/camera-capture run, boot count rose
  from 1 to 4; every sampled boot reported reason 9. This is the clearest
  reproduced evidence of brownout resets under the integrated workload.
- A later status-only watch, polling about every two seconds, reported boot
  count 4 and later 7, with reason 9 after recovery and long connectivity
  gaps. The reset reason for each intermediate boot was not captured.
- A separate five-minute page/status/capture test returned 127 successful and
  10 failed requests; boot count rose 1 to 4, with reason 9 in both sampled
  groups.
- Earlier watchdog, stack, lwIP, and illegal-instruction logs are not tied to
  one proven cause; some backtraces did not match the locally built firmware.

## Latest deployed test

The test build was compiled with Arduino CLI 1.5.1 and ESP32 core 3.0.7 for
ESP32 Dev Module with PSRAM enabled. It was uploaded to COM3 and the flash
hashes were verified.

At RSSI roughly -55 to -63 dBm:

- Five-minute status watch: 60/60 successful requests; uptime advanced from
  50,932 ms to 347,468 ms.
- Ten-minute page/camera-capture watch: the page and three assets returned
  HTTP 200; 120/120 status requests and 60/60 captures succeeded. Uptime
  advanced from 420,985 ms to 1,019,495 ms.
- Five-minute live-stream watch: 65,506,447 bytes received; 60/60 status
  requests succeeded; uptime advanced from 149,358 ms to 445,015 ms.

No uptime decrease, boot-count change, or HTTP failure occurred within those
workload windows. The first post-flash status reported reason 9. After the
workload tests, a deliberate RTS reset attempt caused a brief station outage;
the endpoint recovered at about 26.6 seconds uptime and still reported reason
9, while boot count was unchanged. It is unclear whether this was caused by
the reset attempt or a coincident brownout. The unchanged counter means uptime
must also be monitored when looking for restarts.

## LED-load reproduction and mitigation

- In the latest LED ramp, requests for brightness 0 through 192 returned
  HTTP 200. The status request immediately after setting 192 timed out. On
  recovery, boot count had risen from 10 to 16 and the reset reason was 9.
  Six startup-banner captures matched those boot-count increments. Values
  193–255 were not tested.
- This is a strong correlation between LED load and brownout resets, but it
  does not prove that brightness 192 alone caused all six resets. Supply rails
  were not measured.
- The firmware now clamps all `flash` requests to 0–128, including direct
  requests above the web slider limit. The updated firmware and LittleFS page
  were flashed and hash-verified. Requests for 0, 64, 128, 192, 255, and -1
  succeeded; while 255 was requested, the capped LED was held for about
  60 seconds with no boot-count or uptime discontinuity. A post-flash baseline
  still reported reset reason 9, so this is not yet mission-duration
  qualification.
- Several status polls timed out before the first post-flash baseline; three
  startup-banner markers were captured during that interval, but there was no
  telemetry baseline to determine whether they represented additional boots.
  After the first successful baseline, a two-minute status watch had 56/56
  successful polls with no boot-count or uptime discontinuity.
- A follow-up test held the LED at the 128 cap while capturing at quality 10
  for frame sizes 0–11, then sweeping quality 10–63 at VGA. The first 54
  captures succeeded (697,057 JPEG bytes total); the capture at quality 52
  timed out. Telemetry then showed boot count 13→21, reset reason 9, and eight
  startup-banner captures. The quality setting itself returned HTTP 200.
  Settings were restored to frame size 11 / quality 12 and the LED was turned
  off. A 60-second idle recovery watch had 29/29 successful status polls and
  no further resets.
- The 128 cap therefore did not prevent brownouts during sustained camera
  captures with the LED on. This test does not isolate whether the camera
  workload, LED load, or marginal supply is the dominant cause; the rails
  remain unmeasured.
- A temporary full-range build raised both the firmware clamp and UI maximum
  to 255. With the 640x480 live stream active, commands for 160, 192, 224, and
  255 returned HTTP 200 without an immediate status discontinuity. During a
  sustained 255 hold, status checks passed through 10 seconds; the next status
  poll and LED-off request timed out. On recovery, boot count had advanced
  4→8 and reset reason was 9. The serial monitor captured four startup banners
  with reported reset reasons 9, 9, 5, and 9. After the LED-off command
  succeeded, status remained available for 20 seconds. The 128 cap has been
  restored; this test strongly associates full LED duty with resets under live
  streaming, but the power rails remain unmeasured.

## Remaining suspects and next verification

The earlier ESP32 comparison sketch shares the main camera and AP+STA
settings, while the integrated sketch adds Wi-Fi roaming, an audio task/UART
parser, and LittleFS-backed UI assets. These are isolation candidates, not
confirmed causes.

The roaming-off run had strong RSSI, so it did not test the original
weak-signal scan condition and cannot establish that roaming caused the
historical resets. Note that the current source has roaming enabled again, so
that run no longer describes the deployed configuration. The audio service and
LittleFS asset path remain enabled; neither was isolated in the latest run.
Prior camera configuration is not an obvious differentiator: both sketches use
explicit SCCB pins and the same initialization pattern.

To establish a fix:

1. Measure the ESP32-CAM's 5 V input and 3.3 V rail during camera/Wi-Fi load,
   ideally with a scope or a meter that captures brief dips. Keep motor power
   separate and grounds common.
2. Compare roaming enabled and disabled under the same weak-signal conditions
   and workload. Change no other feature between those builds.
3. If resets persist with stable rails, isolate the port-82 audio task next,
   preserving the rest of the workload.
4. Require no uptime decreases, brownout reset reasons, or station outages
   over a test duration matching the robot's intended mission.

## Flash LED moved to the Arduino (2026-11-12)

The ESP32 supply rail cannot sustain the flash LED: reboots consistently
occurred at flash duty above ~100/255 even with 2x220 uF of added bulk
capacitance, so the LED load was moved off the ESP32 entirely.

Implementation (both sketches recompiled, pending upload):

- ESP32 (`5.2_ESP32Cam_WIFI_Web.ino`): `extern const bool useArduinoLED = true;`
  selects which board drives the LED. The web flash handler in `app_httpd.cpp`
  now branches on it: when true it sends `AB 23 <val> FF` (App_Flash = 35) to
  the Arduino via the existing robot serial link instead of driving the local
  LED; when false the original soft-start ramp on the onboard LED is kept.
  The startup dim blink stays local (negligible current).
- Arduino (`ArduinoCombo.ino`): `App_Flash = 35` handled in `RXpack_func` as an
  early-continue check before the shared `val`/`active_source` assignment, so
  brightness values never leak into the motor path. `setFlashLed()` sets the
  requested 0-255 brightness for software pulse-density PWM on exposed pin
  D10 (PB2). Timer2 remains in its original CTC mode, and its compare
  interrupt applies the PWM while triggering ADC samples at ~12.048 kHz.
  This avoids D3 (not exposed by the Uno Cam Shield V01), avoids Timer1
  hardware PWM conflicts with Servo.h, and does not use Timer2's output pins.
- Web UI: flash slider restored to 0-255 since the Arduino rail can sustain
  the full range (LittleFS reflash required for this to reach the board).

Wiring: the external flash LED must be driven through a transistor (e.g.
2N2222 with ~1 kOhm base resistor) or logic MOSFET from the Arduino 5 V rail;
an Uno pin must not source LED current directly (20 mA recommended, 40 mA
absolute max). The ESP32-CAM onboard flash LED stays dark in Arduino mode.

Compatibility: old ESP32 firmware + new Arduino firmware is safe (unknown
Model bytes are silently ignored). New ESP32 firmware + old Arduino firmware
silently drops flash commands, so both boards need this upload.

## Weak-RSSI brownout observation (2026-11-13)

In a later run, the user observed a reboot when RSSI became weak. The startup
log about 0.5 seconds after the event reported boot count 14 and reset reason
9 (`ESP_RST_BROWNOUT`). This confirms the reset was a brownout, not merely a
Wi-Fi disconnect. It correlates the reported reboot with weak signal in that
event, but does not by itself prove that Wi-Fi retransmissions or radio load
caused the supply dip.

Roaming scans remain disabled in the current sketch; normal reconnect attempts
remain enabled. To isolate the weak-signal effect, repeat the same camera,
stream, and LED workload near the AP and at weak RSSI, and capture boot count,
uptime, RSSI, and reset reason. Measuring the ESP32-CAM 5 V input and 3.3 V
rail during the weak-signal event is needed to confirm the electrical dip.

## Live motor-control telemetry (2026-11-13)

During a live `/status` watch on the Station IP while the user exercised the
motors, the initial sample at 00:19:25 showed boot count 2, RSSI -67 dBm,
channel 6, and reset reason 9 from the previous boot. RSSI varied during the
test and reached -87 dBm. `/status` then timed out repeatedly. At 00:23:16,
the first recovery sample reported boot count 5, reset reason 9, uptime
12.9 seconds, RSSI -87 dBm, and channel 11. A follow-up status request timed
out; the next successful sample reported boot count 8, reset reason 9, uptime
17.2 seconds, RSSI -63 dBm, and channel 2.

The boot counter therefore advanced by six during this test window, and the
reported reset reason was brownout. This strongly associates the event window
with repeated brownout boots while motor controls were being exercised and
RSSI was varying down to -87 dBm. It does not isolate whether motor load,
weak-signal radio activity, a supply/ground interaction, or their coincidence
triggered the rail dip. Roaming scans were disabled, but the station channel
changed during recovery. The `/status` timeouts are consistent with the
reboot/disconnect intervals but do not reveal the exact moment or cause of
each reset. Repeat with motors idle versus active at the same weak RSSI, and
then at strong RSSI, holding all other loads fixed; rail measurements during
the motor and radio peaks are still required.

## Adaptive image quality at weak RSSI

The ESP32 sketch now has an adaptive JPEG-quality profile while leaving the
microphone/audio feed enabled. If connected RSSI stays at or below -78 dBm
for 3 seconds, it raises the JPEG quality number to at least 30 (higher
numbers mean smaller, lower-quality JPEGs). After RSSI stays at or above
-70 dBm for 15 seconds, it restores the web UI's requested quality. User
quality changes made while the weak-link profile is active are retained and
restored when signal recovers. A checked-by-default "Auto image quality for
weak Wi-Fi" switch in the camera UI enables/disables this behavior; disabling
it restores the currently selected manual quality. The switch state is
reported in `/status` and resets to enabled at boot. Roaming remains disabled;
this feature only changes camera JPEG quality, not mic/audio or motor control.
Adaptive transitions are written to the Bobby logs. This reduces image
bandwidth but cannot prevent a brownout caused by inadequate power delivery;
verify it under the same motor/weak-signal workload.
