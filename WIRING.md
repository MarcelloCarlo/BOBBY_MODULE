# BOBBY — Wiring Reference

Complete pin map for all three boards. Every value here is taken from the
firmware source, not from a datasheet, so it matches what the code actually
drives.

**Last verified:** 2026-11-15 against the checked-out source.

---

## Board summary

| Board | Role | Firmware |
|---|---|---|
| **ESP32-CAM** (AI-Thinker clone, ME Electronics) | Camera, WiFi, HTTP server, sensor fusion | `5.2_ESP32Cam_WIFI_Web.ino` |
| **Arduino Uno** | Motors, servo, ultrasonic, iToF, flash LED | `arduino/ArduinoCombo/ArduinoCombo.ino` |
| **Raspberry Pi Pico H** | LCD, microphone, (future: iToF ×2) | `pico/bobby_pico/bobby_pico.ino` |

> **The LCD moved from the Uno to the Pico.** The Uno's LCD driver generated up
> to 128 I2C transactions per second on the bus the iToF shares, which is why
> the iToF timing budget had to be raised to 100 ms. The Pico buffers the whole
> 32-character frame and only rewrites changed characters, so a static display
> costs zero I2C traffic. The Uno's LCD code is still present and still works —
> the ESP32 falls back to it automatically when no Pico answers.

---

## Inter-board links

### ESP32 ↔ Uno — UART0, 250000 baud

| ESP32 | Direction | Uno | Notes |
|---|---|---|---|
| GPIO1 (TX0) | → | D0 (RX) | 5 V ↔ 3.3 V — **needs level shifting** |
| GPIO3 (RX0) | ← | D1 (TX) | 5 V ↔ 3.3 V — **needs level shifting** |
| GND | — | GND | Mandatory |

Protocol: `0xAB <cmd> <val> 0xFF`, 4 bytes, no CRC.

> **Caution:** UART0 is also the ESP32's USB/flash port. Disconnect the Uno's
> TX line while flashing the ESP32, or the Uno will fight the programmer.

### ESP32 ↔ Pico — UART2, 1000000 baud

| ESP32 | Direction | Pico | Notes |
|---|---|---|---|
| GPIO13 (RX2) | ← | GP0 (TX) | 3.3 V ↔ 3.3 V, direct |
| GPIO14 (TX2) | → | GP1 (RX) | 3.3 V ↔ 3.3 V, direct |
| GND | — | GND | Mandatory |

Protocol: `0xAC <cmd> <len> <payload…> <crc8> 0xFE`, CRC-8/ATM.

> **GPIO16 and GPIO17 must not be used.** This board has PSRAM, and those are
> its data lines. Driving GPIO16 as a UART RX corrupts the PSRAM interface; the
> camera framebuffer is allocated in PSRAM, so the failure cascades into a
> panic and bootloop. This was confirmed empirically — the first Pico attempt
> used GPIO16 and bootlooped with no Pico attached.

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
| A4 | SDA | I2C — iToF (LCD moved to the Pico) |
| A5 | SCL | I2C — iToF (LCD moved to the Pico) |

I2C address: **iToF 0x29**. The LCD's 0x27 is now on the Pico's bus.

> The Uno's LCD driver is still compiled in and still works — the ESP32 falls
> back to it when no Pico answers. When it is active it generates up to 128 I2C
> transactions per second (32 chars × 4 writes per refresh, every 250 ms),
> which is why the iToF timing budget is 100 ms and why
> `Wire.setWireTimeout(25000, true)` exists. With the LCD on the Pico that
> traffic disappears from this bus.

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

## ESP32-CAM

### Camera — fixed internal wiring, do not reassign

| GPIO | Signal |
|---|---|
| 32 | PWDN |
| 0 | XCLK |
| 26 | SIOD (SCCB data) |
| 27 | SIOC (SCCB clock) |
| 35 | Y9 |
| 34 | Y8 |
| 39 | Y7 |
| 36 | Y6 |
| 21 | Y5 |
| 19 | Y4 |
| 18 | Y3 |
| 5 | Y2 |
| 25 | VSYNC |
| 23 | HREF |
| 22 | PCLK |

### Other

| GPIO | Signal | Notes |
|---|---|---|
| 4 | Flash LED | `ledcAttach(4, 5000, 8)` — 8-bit PWM at 5 kHz |
| 1 | UART0 TX | Uno link + USB |
| 3 | UART0 RX | Uno link + USB |
| 13 | UART2 RX | Pico link |
| 14 | UART2 TX | Pico link |

### Pins that must NOT be used

| GPIO | Reason |
|---|---|
| **16, 17** | **PSRAM data lines on this board** — confirmed present (`/status` reports quality 12, the `psramFound()` branch) |
| 6–11 | SPI flash |
| 0 | Boot strapping |
| 2 | Strapping, must be LOW at boot |
| 12 | Strapping (MTDI), must be LOW at boot |
| 15 | Strapping, must be HIGH at boot |
| 33 | Free, kept as a spare |

---

## Raspberry Pi Pico H

| Pico pin | Physical pin | Signal | Connects to |
|---|---|---|---|
| GP0 | 1 | UART1 TX | ESP32 GPIO13 |
| GP1 | 2 | UART1 RX | ESP32 GPIO14 |
| GND | 3 | Ground | ESP32 GND |
| GP4 | 6 | I2C0 SDA | LCD backpack SDA |
| GP5 | 7 | I2C0 SCL | LCD backpack SCL |
| GP26 / ADC0 | 31 | Microphone | Mic module OUT |
| 3V3 | 36 | 3.3 V out | Mic module VCC |
| GND | 38 | Ground | Mic module GND, LCD GND |

### LCD wiring

```
LCD backpack VCC → Pico 3V3 (pin 36)
LCD backpack GND → Pico GND (pin 38)
LCD backpack SDA → Pico GP4 (pin 6)
LCD backpack SCL → Pico GP5 (pin 7)
```

I2C address **0x27**, 100 kHz. The backpack bit mapping is P0=RS, P1=RW,
P2=E, P3=backlight, P4–P7=data.

> **Do not power the LCD backpack from 5 V while it is on the Pico's I2C bus.**
> The PCF8574 backpack has pull-up resistors from SDA/SCL to its own VCC. At
> 5 V those pull-ups put 5 V on GP4/GP5, and the RP2040's GPIOs are **not 5 V
> tolerant** — the absolute maximum is 3.3 V + 0.3 V. Either keep the backpack
> on 3V3, or level-shift SDA/SCL, or desolder the backpack's pull-ups and
> enable the Pico's internal ones with `pinMode(4, INPUT_PULLUP)` and
> `pinMode(5, INPUT_PULLUP)`.

> **Contrast at 3.3 V.** The HD44780 contrast divider expects ~5 V on VCC. At
> 3.3 V the display can look washed out or dark depending on where the trimpot
> sits. Turn the trimpot while watching the display; if it cannot reach a
> readable setting, the backpack needs 5 V plus level shifting (above).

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
| 5 V (logic) | ESP32-CAM 5 V | |
| 3.3 V (ESP32 onboard) | ESP32 only | Marginal — do not add load |
| 3.3 V (Pico onboard) | Pico + mic module + LCD backpack | From Pico's own supply |

**Known issue:** `resetReason 9` (brownout) appears in the boot log. The ESP32
regulator cannot sustain camera + WiFi TX + flash LED simultaneously. A bulk
capacitor (470 µF–1000 µF) across the 5 V rail near the ESP32 is the standard
mitigation and has not yet been fitted.

---

## Quick reference — all pins at a glance

```
UNO                          ESP32-CAM                 PICO
───                          ─────────                 ────
D0  UART RX ← ESP32 GPIO1    GPIO0  XCLK               GP0  UART TX → ESP32 GPIO13
D1  UART TX → ESP32 GPIO3    GPIO1  UART0 TX → Uno D0  GP1  UART RX ← ESP32 GPIO14
D2  74HC595 SHCP             GPIO3  UART0 RX ← Uno D1  GND  common
D3  free                     GPIO4  Flash LED          GP4  I2C SDA → LCD
D4  74HC595 STCP             GPIO5  camera Y2          GP5  I2C SCL → LCD
D5  Motor PWM1               GPIO13 UART2 RX ← Pico    GP26 Mic ADC
D6  Motor PWM2               GPIO14 UART2 TX → Pico    3V3  Mic VCC, LCD VCC
D7  Motor EN                 GPIO16 PSRAM - DO NOT USE
D8  74HC595 DATA             GPIO17 PSRAM - DO NOT USE
D9  Servo                    GPIO18 camera Y3
D10 Flash LED                GPIO19 camera Y4
D11 free                     GPIO21 camera Y5
D12 HC-SR04 Trig             GPIO22 camera PCLK
D13 HC-SR04 Echo             GPIO23 camera HREF
A0  Line right               GPIO25 camera VSYNC
A1  Line centre              GPIO26 camera SIOD
A2  Line left                GPIO27 camera SIOC
A3  Microphone               GPIO32 camera PWDN
A4  I2C SDA (iToF)           GPIO33 free (spare)
A5  I2C SCL (iToF)           GPIO34 camera Y8
                             GPIO35 camera Y9
                             GPIO36 camera Y6
                             GPIO39 camera Y7
```

---

## Verification status

| Subsystem | Status |
|---|---|
| ESP32 ↔ Uno UART | Working |
| ESP32 ↔ Pico UART | **Working** — 669 packets, 0 CRC errors |
| Camera | Working (VGA, quality 12) |
| HC-SR04 | Working |
| LCD | **Working on the Pico** — Uno fallback retained |
| iToF | **Dead** — module failed 2026-11-13, replacement on order |
| Microphone (Uno) | **Faulty** — reads flat 248–250 |
| Microphone (Pico) | **Working** — level 55–88, varies with sound |
| Motors | Working |
| Servo | Working (clamp 10–170) |
