# BOBBY — ESP32-CAM Robot

WiFi-controlled robot: ESP32-CAM (camera + web server), Arduino Uno (motors,
sensors), optional Raspberry Pi Pico (LCD, mic). Everything is driven over
HTTP — no USB tether needed after flashing.

## Quick start (Python tools)

### 1. Requirements

- Python 3.9+ (3.12 tested)
- Any machine on the same network as the robot — Windows, Linux, or macOS
- The robot's IP (default `192.168.254.105`; check your router or the LCD)

### 2. Install dependencies

```powershell
python -m pip install requests pillow numpy
```

Optional, but recommended — adds two lighting-tolerant features to the
obstacle classifier (Canny edge density + Otsu bimodality):

```powershell
python -m pip install opencv-python
```

The scripts auto-detect OpenCV: with it, the classifier gets 5 features;
without it, it falls back to the original 3 and still works.

### 3. Verify the robot is reachable

```powershell
python -c "import requests; print(requests.get('http://192.168.254.105/status', timeout=4).json())"
```

You should see JSON with `ultrasonicCm`, `tofCm`, `rssi`, and friends.

### 4. Run a learning session

One 10-minute exploration session:

```powershell
python tools/bobby_explore.py --ip 192.168.254.105 --duration-min 10 --speed 150
```

Chained sessions with health checks and auto-recovery (recommended):

```powershell
python tools/bobby_auto_learn.py --ip 192.168.254.105 --total-hours 2 --speed 150
```

Stop with `Ctrl+C` — the robot is commanded to stop in the cleanup path.

## Conservative settings for new motors

The replacement motors are faster than the originals. Until they're broken in:

```powershell
python tools/bobby_auto_learn.py `
  --speed 150 `
  --burst-ms 250 `
  --spin-ms 450 `
  --reverse-ms 350 `
  --ultrasonic-floor-cm 50 `
  --slow-approach-cm 80 `
  --sweep-every-moves 4
```

| Parameter | Meaning |
|---|---|
| `--speed 150` | Motor PWM (0-255). 150 is gentle; 240 is the old default |
| `--burst-ms 250` | Forward pulse length before re-checking sensors |
| `--ultrasonic-floor-cm 50` | Hard stop distance |
| `--slow-approach-cm 80` | Inside this range the burst is halved |
| `--sweep-every-moves 4` | Servo floor-check frequency |

## Seeding from previous learning

The model (`learn.json`) is what the robot learned about *your room*. To
continue from a previous run's model:

```powershell
python tools/bobby_auto_learn.py --speed 150 `
  --seed-model runs/2026-12-21-2154/learn.json
```

Without `--seed-model`, a fresh run folder starts from scratch. The model
format is shared with the PowerShell tools, so a model trained by either
tool works with the other.

## What the robot does while learning

The decision ladder, in priority order:

```mermaid
graph TD
    A[tof < 50cm] -->|primary sensor| B[avoid]
    C[us < 50cm] -->|secondary| B
    D[camera says blocked] -->|veto: absorbing obstacles| B
    E[both 255 + cam clear] -->|no echo is not clear| F[probe: creep]
    G[tof absent + us 255] --> F
    H[else] --> I[forward]
    I -->|side intruded| J[steer away]
    I -->|no movement x4| K[unstuck: escalating escapes]
```

The camera classifier is nearest-centroid over learned features:

| Feature | Clear floor | Blocked |
|---|---|---|
| edge density | low (smooth) | high (busy) |
| std dev | low | high |
| brightness | bright | dark |
| canny % *(OpenCV)* | low | higher |
| bimodality *(OpenCV)* | low (one population) | high (silhouette splits histogram) |

Every avoid/confirm updates the clusters, so the robot adapts to the actual
room and lighting rather than fixed thresholds.

## Run artifacts

Each run writes to `runs/<date>-<time>/` (gitignored):

```
runs/2026-12-21-2154/
  auto.log      runner log: sessions, health checks, recovery
  cam.log       explorer log: every action and model snapshot
  learn.json    the learned model — seed future runs from this
  frames/       saved JPEGs (one per 15 s + every avoid)
```

See [runs/README.md](runs/README.md) for the full layout and log format.

## PowerShell equivalents

The original tools still work and are the reference implementation:

```powershell
powershell -ExecutionPolicy Bypass -File tools/bobby-auto-learn.ps1 -Speed 150
```

| Python | PowerShell | Notes |
|---|---|---|
| `bobby_explore.py` | `bobby-cam-explore.ps1` | Same decision ladder, same model format |
| `bobby_auto_learn.py` | `bobby-auto-learn.ps1` | Same health checks + speed-drift detection |

The Python versions add OpenCV features and run cross-platform; the
PowerShell versions need no installs on Windows. Both can share `learn.json`
files.

## Firmware

| Board | Sketch | Flash with |
|---|---|---|
| ESP32-CAM (AI-Thinker) | `5.2_ESP32Cam_WIFI_Web.ino` | `esp32:esp32:esp32:PSRAM=enabled` |
| Arduino Uno | `arduino/ArduinoCombo/ArduinoCombo.ino` | `arduino:avr:uno` |
| Raspberry Pi Pico *(optional)* | `pico/bobby_pico/bobby_pico.ino` | `arduino:mbed_rp2040:pico` |

See [WIRING.md](WIRING.md) for the full pin map and power notes, and
[AI_HANDOFF.md](AI_HANDOFF.md) for the project history and design decisions.

## Troubleshooting

**Robot unreachable** — check it's powered and on the same network. The
status endpoint is the single source of truth:

```powershell
curl http://192.168.254.105/status
```

**`tofStatus: 2`** — the iToF is timing out (intermittent bus issue). The
runtime bus recovery in the Uno firmware keeps retrying; the explorer falls
back to ultrasonic + camera meanwhile.

**`motorSpeed` missing from `/status`** — the Uno firmware predates the
speed echo. Reflash both boards to get it.

**Robot reboots mid-run (brownout)** — the 5V rail sags under motor stall.
The runner detects the reboot and re-applies settings. Long-term fix: bulk
capacitance (470-1000 µF) across the ESP32's 5V/GND.

**Avoid-loop (many avoids, no forward)** — usually a low battery: the rail
sags, motors weaken, the robot barely moves between avoids. Charge first.
