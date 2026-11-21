# BOBBY — Wiring Reference

Complete pin map for all three boards. Every value here is taken from the
firmware source, not from a datasheet, so it matches what the code actually
drives.

**Last verified:** 2026-11-20 against the checked-out source.

---

## Board summary

| Board | Role | Firmware |
|---|---|---|
| **ESP32-S3-CAM** (GOOUUU V1.5, ESP32-S3-WROOM-1 N16R8) | Camera, WiFi, HTTP server, sensor fusion | `5.2_ESP32Cam_WIFI_Web.ino` |
| **Arduino Uno** | Motors, servo, ultrasonic, iToF, flash LED | `arduino/ArduinoCombo/ArduinoCombo.ino` |
| **Raspberry Pi Pico H** | LCD, microphone, (future: iToF ×2) | `pico/bobby_pico/bobby_pico.ino` |

> **The ESP32-CAM was replaced by an ESP32-S3-CAM on 2026-11-20** after the
> original board was destroyed by a miswire (ESP GND to UNO VCC). The S3 is not
> a drop-in replacement: the camera pinout, the UNO UART pins and the onboard
> LED all changed. See the ESP32-S3-CAM section below.

---

## Inter-board links

### ESP32-S3 ↔ Uno — UART0, 250000 baud

| ESP32-S3 | Pin | Direction | Uno | Notes |
|---|---|---|---|---|
| GPIO43 (TX0) | 40 | → | D0 (RX) | 3.3 V → 5 V, works directly |
| GPIO44 (RX0) | 39 | ← | D1 (TX) | 5 V → 3.3 V — **needs a divider** |
| GND | 21 | — | GND | Mandatory |

Protocol: `0xAB <cmd> <val> 0xFF`, 4 bytes, no CRC.

> **Unplug the UNO's D1 lead while flashing the S3.** GPIO44 is shared with the
> CH343 USB bridge's TX. With USB connected and the UNO's TX also connected,
> two push-pull outputs drive the same line. Pull D1 (one wire) before flashing,
> reconnect after. GPIO43 has no such problem — one driver, two listeners.

> **GPIO44 is not 5 V tolerant.** The Uno's TX is 5 V. Use a divider
> (e.g. 10 kΩ / 20 kΩ) or a level shifter. The S3's TX → Uno RX needs nothing,
> because 3.3 V clears the Uno's 0.6 × VCC threshold.

### ESP32-S3 ↔ Pico — UART2, 1000000 baud

| ESP32-S3 | Pin | Direction | Pico | Notes |
|---|---|---|---|---|
| GPIO13 (RX2) | 34 | ← | GP0 (TX) | 3.3 V ↔ 3.3 V, direct |
| GPIO14 (TX2) | 35 | → | GP1 (RX) | 3.3 V ↔ 3.3 V, direct |
| GND | — | — | GND | Mandatory |

Protocol: `0xAC <cmd> <len> <payload…> <crc8> 0xFE`, CRC-8/ATM.

> **GPIO26–GPIO37 must not be used.** On the N16R8 these are the octal PSRAM
> and SPI flash bus. Driving them corrupts PSRAM, and because the camera
> framebuffer lives in PSRAM the failure cascades into a panic and bootloop.
> This was confirmed empirically on the previous board, where GPIO16/17 were
> the PSRAM lines.

> **The Pico link is not currently wired.** It is on branch
> `dev-pico-integration` and needs re-verification against the S3 pin map
> before reconnecting.

---

## Arduino Uno

### Motors — 74HC595 shift register + shared PWM

| Uno pin | Signal | Connects to |
|---|---|---|
| D9 | Servo PWM | MG90S signal (via `Servo` library, Timer1) |
| D5 | PWM1 | Motor driver speed (Timer0) |
| D6 | PWM2 | Motor driver speed (Timer0) |
| D2 | SHCP | 74HC595 shift clock |
| D4 | STCP | 74HC595 latch clock |
| D8 | DATA | 74HC595 serial data |
| D7 | EN | Motor driver enable (active LOW) |

Direction is a single byte shifted into the 74HC595. Speed is one value
written to both PWM pins — there is no independent left/right control, so the
robot cannot truly strafe despite the mecanum wheels.

### Sensors

| Uno pin | Signal | Connects to |
|---|---|---|
| D12 | Trig | HC-SR04 trigger |
| D13 | Echo | HC-SR04 echo |
| A3 | ADC | Electret microphone (via Timer2-triggered ADC) |
| A4 | SDA | I2C — LCD **and** iToF share this bus |
| A5 | SCL | I2C — LCD **and** iToF share this bus |

I2C addresses: **LCD 0x27**, **iToF 0x29**.

> The LCD generates up to 128 I2C transactions per second (32 chars × 4 writes
> per refresh, every 250 ms). This is why the iToF timing budget is 100 ms and
> why `Wire.setWireTimeout(25000, true)` exists.

### Line tracking (present in code, not currently used)

| Uno pin | Signal |
|---|---|
| A0 | Right line sensor |
| A1 | Centre line sensor |
| A2 | Left line sensor |

### Outputs

| Uno pin | Signal | Notes |
|---|---|---|
| D10 | Flash LED PWM | Software PWM in the Timer2 ISR, because Timer1 is the servo and Timer2's output pins are unavailable |

### Reserved / unavailable

| Pin | Reason |
|---|---|
| D0, D1 | UART0 — the ESP32 link |
| D3, D11 | Free (were considered for the rear iToF XSHUT) |

---

## ESP32-S3-CAM (GOOUUU V1.5)

Board: **ESP32-S3-WROOM-1 N16R8** — 16 MB flash, 8 MB octal PSRAM, OV2640 camera.
Pinout source: the board's own documentation, which states the camera pinout is
identical to `CAMERA_MODEL_ESP32S3_EYE` in the Arduino core's `camera_pins.h`.

### Camera — fixed internal wiring, do not reassign

| GPIO | Signal |
|---|---|
| — | PWDN (not connected, -1) |
| — | RESET (not connected, -1) |
| 15 | XCLK |
| 4 | SIOD (SCCB data) |
| 5 | SIOC (SCCB clock) |
| 16 | Y9 (D7) |
| 17 | Y8 (D6) |
| 18 | Y7 (D5) |
| 12 | Y6 (D4) |
| 10 | Y5 (D3) |
| 8 | Y4 (D2) |
| 9 | Y3 (D1) |
| 11 | Y2 (D0) |
| 6 | VSYNC |
| 7 | HREF |
| 13 | PCLK |

### Other

| GPIO | Signal | Notes |
|---|---|---|
| 48 | RGB NeoPixel | Addressable, driven by `neopixelWrite()` — **not** `ledcWrite()` |
| 43 | UART0 TX | Uno link (pin 40) **and** CH343 USB ("TTL" port) |
| 44 | UART0 RX | Uno link (pin 39) **and** CH343 USB ("TTL" port) — two drivers, see note |
| 19, 20 | USB D-/D+ | Native USB ("OTG" port) |
| 38, 39, 40 | SD card | SDMMC 1-bit |
| 1, 2 | I²C QWIIC | SDA / SCL, exposed on the QWIIC header |
| 3 | Switch | Boot-mode switch |
| 45 | Shutter | Shutter button |
| 46 | Shutter | Shutter button |

### Pins that must NOT be used

| GPIO | Reason |
|---|---|
| **26–37** | **Octal PSRAM + SPI flash bus on N16R8.** Driving these corrupts PSRAM; the camera framebuffer lives in PSRAM, so the failure cascades into a panic and bootloop |
| 22–25 | Do not exist on the S3 |
| 33, 34 | Missing on this package |
| 0 | Boot strapping |
| 3 | Boot-mode switch |
| 45, 46 | Strapping / shutter button |

### Board options (required)

```
esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,PartitionScheme=default_8MB,CDCOnBoot=default
```

`PSRAM=opi` is mandatory — the N16R8 uses **octal** PSRAM. `PSRAM=enabled`
(QSPI) reports 0 MB and the camera fails to allocate a framebuffer.

`CDCOnBoot=default` keeps `Serial` on UART0, which is the CH343 "TTL" port — the
same cable used for flashing. With `CDCOnBoot=cdc`, `Serial` moves to the native
USB port and you see no logs unless you open a second COM port.

### Camera: XCLK must be 20 MHz, not 16 MHz

**This is the one setting that silently breaks the camera.** The OV3660 on this
board does not produce frames at 16 MHz: `esp_camera_init()` succeeds, but every
`esp_camera_fb_get()` returns NULL and the driver logs:

```
E (44860) gdma: gdma_disconnect(238): no peripheral is connected to the channel
```

Measured with a config sweep on the real board:

| frame_size | fb_count | grab_mode | XCLK | Result |
|---|---|---|---|---|
| QVGA | 1 | WHEN_EMPTY | **20 MHz** | **5/5 frames** |
| VGA | 1 | WHEN_EMPTY | 16 MHz | 0/5 |
| VGA | 2 | LATEST | 16 MHz | 0/5 |
| VGA | 2 | WHEN_EMPTY | 16 MHz | 0/5 |
| VGA | 1 | LATEST | 16 MHz | 0/5 |
| VGA | 2 | LATEST | **20 MHz** | **5/5 frames** |

Every 16 MHz trial failed; every 20 MHz trial worked. The old ESP32-CAM used
16 MHz, which is why the value was carried over — it is wrong for this board.

### The sensor is an OV3660, not an OV2640

The product listing says OV2640, but the sensor reports **PID 0x3660**. This
matters for resolution limits and for any OV2640-specific register writes. The
driver auto-detects it, so no code change is needed, but do not assume OV2640
behaviour when tuning exposure or gain.

### UART0 sharing with the USB bridge

GPIO43/44 are UART0, which is also the CH343 USB bridge on the "TTL" port. The
UNO link uses the same two pins, so:

- **GPIO43 (TX0)** — one driver (the ESP32), two listeners (CH343 and UNO). Safe.
- **GPIO44 (RX0)** — two drivers (CH343 TX and UNO TX). **Contention when USB is
  plugged in and the UNO's D1 is connected.**

Pull the UNO's **D1** lead before flashing. One wire, not the whole connector.

---

## Raspberry Pi Pico H

| Pico pin | Physical pin | Signal | Connects to |
|---|---|---|---|
| GP0 | 1 | UART1 TX | ESP32 GPIO13 |
| GP1 | 2 | UART1 RX | ESP32 GPIO14 |
| GND | 3 | Ground | ESP32 GND |
| GP26 / ADC0 | 31 | Microphone | Mic module OUT |
| 3V3 | 36 | 3.3 V out | Mic module VCC |
| GND | 38 | Ground | Mic module GND |

### Microphone wiring

**If it is a module** (MAX9814 / MAX4466 / KY-038) — direct connection works:

```
Module VCC → Pico 3V3 (pin 36)
Module GND → Pico GND (pin 38)
Module OUT → Pico GP26 (pin 31)
```

**If it is a bare electret capsule** — it needs a bias network:

```
3V3 ──[ 2.2k–10k ]──┬──[ 100nF ]── GP26
                    │
                 [ capsule ]
                    │
                   GND
```

Without the bias resistor the capsule does nothing and the ADC reads a rail.

> **Do not feed the Pico's ADC more than 3.3 V.** The Uno runs at 5 V; the Pico
> does not. Power the mic module from 3V3, not 5 V, or add a divider.

### Power

**Do not power the Pico from the ESP32's 3.3 V pin.** The ESP32-CAM's regulator
is already marginal — the robot logs `resetReason 9` (brownout). Give the Pico
its own supply: USB, or VSYS from a separate 5 V source.

---

## Power distribution

| Rail | Feeds | Notes |
|---|---|---|
| 5 V (motor battery) | Uno VIN, motor driver VM | Separate from logic where possible |
| 5 V (logic) | ESP32-CAM 5 V, LCD backlight | |
| 3.3 V (ESP32 onboard) | ESP32 only | Marginal — do not add load |
| 3.3 V (Pico onboard) | Pico + mic module | From Pico's own supply |

**Known issue:** `resetReason 9` (brownout) appears in the boot log. The ESP32
regulator cannot sustain camera + WiFi TX + flash LED simultaneously. A bulk
capacitor (470 µF–1000 µF) across the 5 V rail near the ESP32 is the standard
mitigation and has not yet been fitted.

---

## Quick reference — all pins at a glance

```
UNO                          ESP32-S3-CAM              PICO
───                          ────────────              ────
D0  UART RX ← S3 GPIO43      GPIO4  camera SIOD        GP0  UART TX → S3 GPIO13
D1  UART TX → S3 GPIO44      GPIO5  camera SIOC        GP1  UART RX ← S3 GPIO14
D2  74HC595 SHCP             GPIO6  camera VSYNC       GND  common
D3  free                     GPIO7  camera HREF        GP4  I2C SDA → LCD
D4  74HC595 STCP             GPIO8  camera Y4          GP5  I2C SCL → LCD
D5  Motor PWM1               GPIO9  camera Y3          GP26 Mic ADC
D6  Motor PWM2               GPIO10 camera Y5          3V3  Mic VCC, LCD VCC
D7  Motor EN                 GPIO11 camera Y2
D8  74HC595 DATA             GPIO12 camera Y6
D9  Servo                    GPIO13 camera PCLK / UART2 RX
D10 Flash LED                GPIO14 UART2 TX → Pico GP1
D11 free                     GPIO15 camera XCLK
D12 HC-SR04 Trig             GPIO16 camera Y9
D13 HC-SR04 Echo             GPIO17 camera Y8
A0  Line right               GPIO18 camera Y7
A1  Line centre              GPIO19 USB D-
A2  Line left                GPIO20 USB D+
A3  Microphone               GPIO21 free
A4  I2C SDA (iToF)           GPIO26-37 PSRAM/FLASH - DO NOT USE
A5  I2C SCL (iToF)           GPIO38-40 SD card
                             GPIO42 free
                             GPIO43 UART0 TX → Uno D0  (pin 40)
                             GPIO44 UART0 RX ← Uno D1  (pin 39)
                             GPIO47 free
                             GPIO48 RGB NeoPixel
```

---

## Verification status

| Subsystem | Status |
|---|---|
| ESP32-S3 ↔ Uno UART | **Untested** — UART0 (GPIO43/44), flashed 2026-11-20 |
| ESP32-S3 ↔ Pico UART | **Not wired** — on branch `dev-pico-integration` |
| Camera (S3) | **Working** — OV3660, VGA, 20 MHz XCLK, 43 frames streamed |
| Web server (port 80) | **Working** — `/status`, `/capture`, `/logs` all 200 |
| Stream server (port 81) | **Working** — ~100 KB/s |
| LittleFS | **Working** — 1.5 MB image flashed at 0x670000 |
| HC-SR04 | Working |
| LCD | Working |
| iToF | **Replaced** — VL53LDK (VL53L4CD) fitted 2026-11-15; firmware switched to the VL53L4CD library |
| Microphone (Uno) | **Faulty** — reads flat 248–250 |
| Microphone (Pico) | **Working** — level 55–88, varies with sound |
| Motors | Working |
| Servo | Working (clamp 10–170) |
