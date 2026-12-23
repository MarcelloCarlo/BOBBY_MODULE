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

Linux / macOS:

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
```

Windows:

```powershell
py -m venv .venv
.venv\Scripts\activate
python -m pip install -r requirements.txt
```

OpenCV is included because it enables additional lighting-tolerant classifier
features (Canny edge density + Otsu bimodality) and YOLO object detection.
Without OpenCV, exploration falls back to the basic classifier.

Use `.venv/bin/python` (Linux/macOS) or `.venv\Scripts\python` (Windows) if
you do not activate the environment. The tools auto-detect the platform:
the runner launches the correct venv interpreter, the supervisor uses
`ps`/`taskkill` appropriately, and the venv site-packages path resolves
for both layouts.

### Optional: local LLM interventions

Install [Ollama](https://ollama.com/download) and pull the model:

```sh
ollama pull moondream        # text + vision: strategy, greetings, scene description (1.7 GB)
```

The supervisor and intervention agent use `moondream` by default — a
single 1.7 GB model handling both text and vision. Run the
supervisor with `--llm` to hand off a stuck-robot intervention to the local
model.

**Vision (optional):** `--llm-vision <model>` sends camera frames and the
rendered map to a local vision-language model for periodic scene
descriptions. The model must support images via Ollama's `/api/generate`
endpoint. Note: `gemma3`'s vision path is broken in current Ollama builds
(template bug — garbled output); a working VLM (e.g. `qwen3-vl:30b`) can be
pulled if vision is wanted. Without it, the flag is simply omitted and the
explorer relies on the OpenCV/YOLO pipeline, which handles all realtime
perception.

For ongoing strategy advice during exploration, add
`--llm-strategy moondream`. The LLM receives measured scene and sensor
summaries, not raw camera frames. Add `--conservative` to reject its
aggressive strategy and retain cautious thresholds.

For greeting variety, add `--llm-greetings moondream`: the local model
writes a fresh line when Bobby meets a person or pet, falling back to the
canned pool when Ollama is unreachable or slow.

For periodic scene understanding, add `--llm-vision <vlm-tag>`: a local
vision-language model describes the current camera frame every ~45 s
("a person is sitting ahead", "the path is clear"). The description is
logged and fed into the strategy advisor's context. Vision inference
uses the `/api/generate` endpoint with the image inline. Expect ~50 s per
frame on an integrated GPU. Requires a VLM with working image support
(see the note above about `gemma3`'s vision bug).

### 3. Verify the robot is reachable

```bash
python -c "import requests; print(requests.get('http://192.168.254.105/status', timeout=4).json())"
```

You should see JSON with `ultrasonicCm`, `tofCm`, `rssi`, and friends.

## Live run setup (recommended)

A live run is three processes working together: the **runner** chains
exploration sessions, the **supervisor** watches for stuck situations and
hands off to the **local LLM** when the scripted escapes cannot solve them.
Start them in this order.

### 1. Start the runner

```bash
# Linux / macOS
python tools/bobby_auto_learn.py --ip 192.168.254.105 \
  --total-hours 0.5 \
  --session-minutes 10 \
  --speed 150 \
  --burst-ms 150 \
  --spin-ms 450 \
  --reverse-ms 300 \
  --ultrasonic-floor-cm 60 \
  --slow-approach-cm 100 \
  --sweep-every-moves 4 \
  --seed-model runs/2026-12-22-2358/learn.json \
  --llm-strategy moondream
```

| Parameter | Meaning |
|---|---|
| `--total-hours 0.5` | Total run length (30 min here) |
| `--session-minutes 10` | Each session runs this long, then restarts fresh |
| `--speed 150` | Motor PWM floor — never go below 150 (motors stall) |
| `--burst-ms 150` | Forward pulse length before re-checking sensors |
| `--ultrasonic-floor-cm 60` | Hard stop distance (turn away earlier = fewer collisions) |
| `--slow-approach-cm 100` | Inside this range the burst is halved |
| `--seed-model` | Continue learning from a previous run's model |
| `--llm-strategy` | Enable the LLM strategy advisor (needs Ollama) |

The run folder is created as `runs/<date>-<time>/` — note its name for the
supervisor.

### 2. Start the supervisor

In a second terminal:

```bash
python tools/bobby_supervisor.py --run-dir runs/2026-12-22-2358 \
  --ip 192.168.254.105 \
  --speed 150 \
  --servo 42 \
  --llm --llm-model moondream
```

The supervisor watches the run's log and `/status`. On a trigger
(avoid-loop, no-progress, blind sensors, reboot storm, corner-orbit) it
stops the robot, kills the runner, writes `INTERVENTION.md` with the
evidence, and — with `--llm` — hands off to the local LLM agent instead of
waiting for a human.

### 3. Local LLM (Ollama) — install once

The LLM layer needs [Ollama](https://ollama.com) running locally.

**Install:**

| Platform | Command |
|---|---|
| macOS / Linux | `curl -fsSL https://ollama.com/install.sh \| sh` |
| Windows | `winget install Ollama.Ollama` (or download the installer from [ollama.com](https://ollama.com)) |

**Pull the models** (same on every platform):

```bash
ollama pull moondream        # text: strategy, greetings, interventions
# (optional) pull a working VLM for --llm-vision if wanted
```

**Keep the model permanently loaded** (no cold-start delay on
interventions). Set the environment variable before the Ollama service
starts:

```bash
# Linux (systemd service)
sudo systemctl edit ollama
# add:
#   [Service]
#   Environment="OLLAMA_KEEP_ALIVE=-1"
# then: sudo systemctl restart ollama

# macOS (launchd) — set it in your shell profile or via launchctl:
launchctl setenv OLLAMA_KEEP_ALIVE -1
# then restart the Ollama app
```

**Verify it's serving** (same on every platform):

```bash
curl http://localhost:11434/api/version
```

The LLM is used at two timescales:
- **Strategy advisor** (every ~20 s): picks the behavior mode — explore,
  cautious, aggressive, leave_area, wait — which shifts decision-ladder
  parameters. The scripted reflexes keep realtime control of the wheels.
- **Intervention agent** (on supervisor trigger): reads the evidence
  (status, measured frame features, log tail), decides an escape plan,
  executes it over HTTP, verifies clearance improved, retries once if not,
  and restarts the run.

Both degrade gracefully: without Ollama the explorer runs computed-only
strategies and the supervisor writes `INTERVENTION.md` for a human instead.

The LLM is used at two timescales:
- **Strategy advisor** (every ~20 s): picks the behavior mode — explore,
  cautious, aggressive, leave_area, wait — which shifts decision-ladder
  parameters. The scripted reflexes keep realtime control of the wheels.
- **Intervention agent** (on supervisor trigger): reads the evidence
  (status, measured frame features, log tail), decides an escape plan,
  executes it over HTTP, verifies clearance improved, retries once if not,
  and restarts the run.

Both degrade gracefully: without Ollama the explorer runs computed-only
strategies and the supervisor writes `INTERVENTION.md` for a human instead.

### 4. Watch the run

```bash
tail -f runs/2026-12-22-2358/cam.log
```

Key log lines to look for:

| Log line | Meaning |
|---|---|
| `STARTUP SURVEY: rotating full circle` | Pre-run map of every heading |
| `initial strategy: <word>` | LLM-verified starting mode |
| `STRATEGY: a -> b` | Strategy changed with the situation |
| `CRUISE tight: creeping through gap` | Continuous traversal in tight spaces |
| `CRUISE: open corridor, driving through` | Long-distance traversal |
| `MOTOR PROTECTION: cooldown` | Stalled chassis; driver cooling |
| `SWEEP ESCAPE: best heading at Ndeg` | Rotate-and-analyze escape |
| `LLM reason: ...` | The local model's escape decision |

The LCD shows `AI MODE: <state>` on row 1 and the forward/avoid counters
(or a greeting) on row 2.

### 5. Stop everything

`Ctrl+C` the runner and supervisor. The cleanup path commands the robot to
stop. If the robot is unresponsive, stop it directly:

```bash
curl "http://192.168.254.105/control?var=car&val=3"
```

## Conservative settings for new motors

The replacement motors are faster than the originals. Until they're broken in:

```bash
# Linux / macOS
python tools/bobby_auto_learn.py \
  --speed 150 \
  --burst-ms 250 \
  --spin-ms 450 \
  --reverse-ms 350 \
  --ultrasonic-floor-cm 50 \
  --slow-approach-cm 80 \
  --sweep-every-moves 4 \
  --conservative
```

| Parameter | Meaning |
|---|---|
| `--speed 150` | Motor PWM (0-255). 150 is gentle; 240 is the old default |
| `--burst-ms 250` | Forward pulse length before re-checking sensors |
| `--ultrasonic-floor-cm 50` | Hard stop distance |
| `--slow-approach-cm 80` | Inside this range the burst is halved |
| `--sweep-every-moves 4` | Servo floor-check frequency |
| `--conservative` | Reject aggressive local-LLM strategies |

## Seeding from previous learning

The model (`learn.json`) is what the robot learned about *your room*. To
continue from a previous run's model:

```bash
python tools/bobby_auto_learn.py --speed 150 \
  --seed-model runs/2026-12-21-2154/learn.json
```

Without `--seed-model`, a fresh run folder starts from scratch. The model
format is portable across machines and runs.

### Portable model snapshots

Curated snapshots live in [models/](models/) (committed to the repo), so a
fresh clone on any machine starts with the accumulated learning:

```bash
python tools/bobby_auto_learn.py --speed 150 \
  --seed-model models/learn-2026-12-22-tile-floor.json
```

See [models/README.md](models/README.md) for how the snapshots transfer
between machines and rooms (short answer: the startup rebase re-anchors
the lighting-dependent parts automatically).

The runner seeds from `models/learn-2026-12-22-tile-floor.json` by default;
pass `--seed-model ""` to start from a blank model.

### Merging snapshots

Consolidate every snapshot and run model into one, weighted by sample
count (a 2,000-sample live run dominates an 8-sample hand baseline):

```bash
python tools/bobby_merge_models.py                    # models/ + runs/
python tools/bobby_merge_models.py models/*.json --out models/learn-merged.json
```

Seed the next run from the merged model exactly like any other snapshot.
A healthy run also snapshots its model into `models/` automatically
(many forwards, few escapes, well-separated clusters).

## What the robot does while learning

The decision ladder, in priority order:

```mermaid
graph TD
    A[motor cooldown active] -->|stalled: driver cooling| B[cooldown: camera analysis only]
    C[LLM strategy: wait] -->|person/pet present| D[wait]
    E[tof < floor] -->|primary sensor| F[avoid]
    G[us < floor] -->|secondary| F
    H[camera says blocked] -->|veto: absorbing obstacles| F
    I[both 255 + cam clear] -->|no echo is not clear| J[probe: creep]
    K[tof absent + us 255] --> J
    L[else] --> M[forward]
    M -->|front wide open| N[cruise: continuous traversal]
    M -->|one flank shadowed| O[tight cruise: creep through gap]
    M -->|side intruded| P[steer away]
    M -->|no movement x4| Q[unstuck: escalating escapes]
    F -->|6 refused reverses| R[corner escape: turn search]
    R -->|4 turns fail| S[sweep escape: full-circle analysis]
```

Before the first move, a **startup survey** rotates a full circle analyzing
every heading (sensors + camera), seeds the model with confirmed obstacle
samples, sets the initial strategy, and aims the first move at the most
open direction.

The camera classifier is nearest-centroid over learned features:

| Feature | Clear floor | Blocked |
|---|---|---|
| edge density | low (smooth) | high (busy) |
| std dev | low | high |
| brightness | bright | dark |
| canny % *(OpenCV)* | low | higher |
| bimodality *(OpenCV)* | low (one population) | high (silhouette splits histogram) |

Additional OpenCV layers active during live runs:

- **Gap finding** — contour analysis of the floor band classifies a blockage
  as a *wall* (full-width, turn away) or a *partial obstacle with a gap*
  (steer into the largest clear span instead of turning blindly).
- **Shadow-aware flanks** — a flank brightness drop alone is ambiguous; a
  shadow is dark *and smooth*, a real obstacle is dark *and busy*. Flank
  edge density at ≤0.7× the band's own means shadow: the reverse is
  allowed instead of refused.
- **Time-to-contact braking** — optical-flow divergence plus a close
  distance reading brakes the cruise before contact, independent of the
  flaky ToF.
- **CAMShift subject tracking** — after greeting a person/pet, the subject
  is followed for a few frames (~1 ms/frame) without re-running YOLO.
- **Occupancy map** — visual odometry integrates a running pose; every
  valid distance reading casts a ray (free cells along it, occupied at the
  endpoint). Rendered to `map.png` at run end: black=wall, white=free,
  gray=unknown, red=robot, green=start.
- **Coverage-biased exploration** — the world is divided into 1 m
  sectors; turn decisions (avoid arcs, corner escapes) prefer the side
  whose sector is less visited, so the robot systematically covers the
  room instead of re-covering familiar ground. The bias is soft: safety
  decisions always win.
- **Return to home** (`--return-home`) — after the run, the robot
  dead-reckons back to its start pose (turn to bearing, drive the
  estimated distance in obstacle-checked bursts), then verifies arrival
  with SIFT against `home.jpg` captured at startup. The local LLM
  verifies the plan before execution when configured.

Every avoid/confirm updates the clusters, so the robot adapts to the actual
room and lighting rather than fixed thresholds. A stale model (learned in a
different lighting) is automatically re-based onto the calibration floor at
startup; when the clusters converge (visually homogeneous scene), camera
vetoes are suppressed and the distance sensors rule.

## Safety systems

| System | Trigger | Response |
|---|---|---|
| Motor stall protection | 3 commanded maneuvers with no movement | 20 s no-motor cooldown; camera analysis continues |
| Rear safety | Flank shadowed + front clear | Reverse refused (rear is unobserved) |
| Pulsed reverses | Always | 300 ms pulses with stops — no momentum buildup |
| Speed floor | Always | Never below 150 (motors stall below it) |
| Stuck-ToF detector | 10 identical ToF readings while us varies | ToF ignored, us + camera rule |
| Separation gate | Model clusters converged | Camera vetoes suppressed |
| Moving-obstacle wait | ≥8% band motion while stationary | Wait 3 s (person/pet will move on) |
| Supervisor | Avoid-loop, no-progress, blind, reboot storm, corner-orbit | Stop, evidence, LLM intervention |

Floor/obstacle features and YOLOv8n live-entity detection are processed on
every captured perception frame. Greeting cooldowns prevent repeating the
same greeting while a person or animal remains in view. Only selected frames
are saved to the run folder; the full stream is analyzed live.

Before any chassis movement, every explorer session—including each session
started by auto-learn—stops the robot and sweeps the camera across five
floor-viewing angles (35, 40, 45, 50, 55). It logs the measured features, then
performs the heading survey; if all five floor frames cannot be captured, the
session aborts before moving.

## Run artifacts

Each run writes to `runs/<date>-<time>/` (gitignored):

```
runs/2026-12-22-2358/
  auto.log             runner log: sessions, health checks, recovery
  cam.log              explorer log: every action and model snapshot
  learn.json           the learned model — seed future runs from this
  frames/              saved JPEGs (one per 15 s + every avoid)
  INTERVENTION.md      supervisor evidence when a trigger fired
  LLM-INTERVENTION.md  the local LLM's escape decision record
```

See [runs/README.md](runs/README.md) for the full layout and log format.

## Keeping the history compact

The learning data (`learn.json`) is tiny (~0.3 KB per run), but saved frames
bloat quickly. Prune old runs while keeping every learning snapshot:

```bash
python tools/bobby_compact.py             # dry run: shows what would happen
python tools/bobby_compact.py --apply     # execute
```

Runs older than 3 days get frames pruned; older than 14 days get zipped.
`learn.json`, logs, and intervention evidence are always kept. Safe to
schedule weekly.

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

```bash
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
