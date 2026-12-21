#!/usr/bin/env python3
"""Bobby camera-first explorer — Python port of bobby-cam-explore.ps1.

Drives the robot over HTTP using the camera as the primary obstacle sensor,
with the iToF and ultrasonic as distance evidence and a self-learning
nearest-centroid classifier for the floor-band analysis.

The decision ladder (identical to the PowerShell original):
  tof < floor            -> avoid   (primary distance sensor)
  us  < floor            -> avoid   (secondary)
  camera says blocked    -> avoid   (camera veto — absorbing obstacles)
  both 255 + cam clear   -> probe  (creep, "no echo" is not "clear")
  tof absent + us 255    -> probe
  else                   -> forward (with side-awareness steering)
  no movement x N        -> unstuck (escalating escapes)

OpenCV integration (optional, auto-detected):
  When cv2 is importable two extra features are computed per frame and fed
  into the same nearest-centroid classifier as additional dimensions:
    canny_pct   — Canny edge density. Structural edges (chair legs, box
                  corners) survive lighting changes that wash out the raw
                  luma-gradient edge metric.
    bimodality  — Otsu between-class variance / total variance, 0..1. An
                  obstacle silhouette splits the band's histogram into two
                  bright/dark populations (high bimodality); open floor is
                  one population (low). Scale-invariant, so it works in both
                  the dark LED-lit runs and daylight.
  Both are logged every status line so their thresholds can be tuned from
  real data. The classifier only uses them once the model has centroids for
  them (same pattern as brightness), so old learn.json files keep working.

Usage:
  python bobby_explore.py --ip 192.168.254.105 --duration-min 10 --speed 150

Dependencies: requests, pillow, numpy  (pip install requests pillow numpy)
Optional:     opencv-python            (pip install opencv-python)
"""

import argparse
import json
import math
import random
import re
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import requests
from PIL import Image

try:
    import cv2

    HAS_CV2 = True
except ImportError:
    HAS_CV2 = False

# ---------------------------------------------------------------------------
# Nearest-centroid scales. These normalise the features so a difference in
# one does not dominate the distance. The first three were measured on this
# robot 2026-11-14; the OpenCV pair are normalised to a comparable spread
# (canny_pct typically 0-15, bimodality 0-1) so they contribute roughly the
# same per-unit weight as the originals.
# ---------------------------------------------------------------------------
EDGE_SCALE = 11.5
STD_SCALE = 9.2
MEAN_SCALE = 38.8
CANNY_SCALE = 6.0
BIMODAL_SCALE = 0.25

# Exponential moving average for cluster updates: newer samples matter more,
# but a single odd frame does not thrash the model.
ALPHA = 0.25


class Bobby:
    """HTTP interface to the robot."""

    def __init__(self, ip, timeout=3):
        self.base = f"http://{ip}"
        self.timeout = timeout

    def send_cmd(self, var, val):
        """Fire-and-forget control command. Errors are swallowed: the explorer
        tolerates a dropped command better than it tolerates a crash."""
        try:
            requests.get(
                f"{self.base}/control",
                params={"var": var, "val": str(val)},
                timeout=2,
            )
        except requests.RequestException:
            pass

    def get_status(self):
        try:
            r = requests.get(f"{self.base}/status", timeout=self.timeout)
            r.raise_for_status()
            return r.json()
        except (requests.RequestException, ValueError):
            return None

    def grab_frame(self, path):
        """Download a capture to `path`. Retries once: the first capture
        after a servo move can time out while the camera settles."""
        for _ in range(2):
            try:
                r = requests.get(
                    f"{self.base}/capture",
                    params={"_cb": random.randint(0, 2**31)},
                    timeout=8,
                )
                if r.status_code == 200 and len(r.content) > 2000:
                    Path(path).write_bytes(r.content)
                    return True
            except requests.RequestException:
                pass
            time.sleep(0.25)
        return False


def measure_floor_band(path):
    """Measure the floor band of a captured frame.

    Geometry: y 55-80% of the frame, middle 70% horizontally. The bottom ~20%
    is Bobby's own reflective black chassis, which is smooth and would be
    misread as an obstacle, so the window stops at 80% height.

    Returns a dict of features, or None if the image is unreadable.
    """
    try:
        img = Image.open(path).convert("RGB")
    except Exception:
        return None

    a = np.asarray(img, dtype=np.float32)
    h, w = a.shape[0], a.shape[1]

    # Luma via the ITU-R BT.601 weights, same as the PowerShell original.
    luma = 0.299 * a[:, :, 0] + 0.587 * a[:, :, 1] + 0.114 * a[:, :, 2]

    y0, y1 = int(h * 0.55), int(h * 0.80)
    x0, x1 = int(w * 0.15), int(w * 0.85)
    near_y = int(h * 0.74)
    far_y = int(h * 0.57)

    band = luma[y0:y1, x0:x1]
    if band.size == 0:
        return None

    mean = float(band.mean())
    std = float(math.sqrt(max(0.0, float(band.var()))))

    # Near/far ratio: an obstacle filling the near field drops this below 1.
    near = luma[near_y:y1, x0:x1]
    far = luma[y0:far_y, x0:x1]
    near_avg = float(near.mean()) if near.size else 0.0
    far_avg = float(far.mean()) if far.size else 1.0
    near_far = near_avg / (far_avg + 1.0)

    # Side thirds for side awareness.
    third = band.shape[1] // 3
    left_avg = float(band[:, :third].mean()) if third > 0 else 0.0
    right_avg = float(band[:, 2 * third:].mean()) if third > 0 else 0.0

    # Edge density: luma gradient above a threshold, horizontal AND vertical.
    # Tile seams run diagonally in this room, so a horizontal-only check
    # misses them and the floor reads as a smooth obstacle.
    # Sample every 4th pixel, matching the original's stride.
    sub = luma[y0:y1:4, x0:x1:4]
    if sub.shape[0] < 2 or sub.shape[1] < 2:
        return None
    dh = np.abs(np.diff(sub, axis=1))
    dv = np.abs(np.diff(sub, axis=0))
    # diff shrinks each axis by 1; compare the overlapping region.
    edges = int(np.count_nonzero((dh[:-1, :] > 14) | (dv[:, :-1] > 14)))
    edge_n = int(dh[:-1, :].size)
    if edge_n == 0:
        return None
    edge_pct = 100.0 * edges / edge_n

    result = {
        "mean": round(mean, 1),
        "std": round(std, 1),
        "edge_pct": round(edge_pct, 1),
        "near_far": round(near_far, 2),
        "left_mean": round(left_avg, 1),
        "right_mean": round(right_avg, 1),
    }

    # ---- OpenCV features (optional) ----
    # Two lighting-tolerant additions to the same feature vector:
    #
    # canny_pct: Canny edge density over the band. Structural edges (chair
    #   legs, box corners, table edges) produce strong gradients that survive
    #   brightness changes, whereas the luma-gradient metric above washes out
    #   when the LED reflects off a glossy floor.
    #
    # bimodality: Otsu's between-class variance divided by total variance,
    #   normalised to 0..1. An obstacle silhouette splits the band's
    #   histogram into two populations (bright floor + dark object) giving a
    #   high value; open floor is one population giving a low value. Because
    #   it is a RATIO it is scale-invariant — the same scene reads the same
    #   bimodality in daylight and under the LED.
    if HAS_CV2:
        band_u8 = np.clip(band, 0, 255).astype(np.uint8)
        canny = cv2.Canny(band_u8, 50, 150)
        result["canny_pct"] = round(100.0 * np.count_nonzero(canny) / canny.size, 1)

        counts = np.bincount(band_u8.ravel(), minlength=256).astype(np.float64)
        total = counts.sum()
        if total > 0:
            probs = counts / total
            values = np.arange(256, dtype=np.float64)
            w0 = np.cumsum(probs)
            mu = np.cumsum(probs * values)
            total_mean = mu[-1]
            denom = w0 * (1.0 - w0)
            safe = denom > 1e-12
            between = np.zeros_like(values)
            between[safe] = (total_mean * w0[safe] - mu[safe]) ** 2 / denom[safe]
            best_between = float(between.max())
            total_var = float(((values - total_mean) ** 2 * probs).sum())
            result["bimodality"] = round(best_between / total_var, 3) if total_var > 0 else 0.0
        else:
            result["bimodality"] = 0.0

    return result


class Model:
    """Self-learning nearest-centroid classifier.

    Two clusters: what "clear floor" looks like and what "blocked" looks like.
    Each observation nudges the matching cluster via an EMA, so the robot
    adapts to the actual room rather than a guessed constant.

    Field naming follows the learn.json convention: clearEdge/blockEdge are
    EDGE density, clearMean/blockMean are BRIGHTNESS. The in-memory names
    mirror the file so there is no translation step.
    """

    def __init__(self):
        self.clear_edge = None
        self.clear_std = None
        self.clear_bright = None
        self.block_edge = None
        self.block_std = None
        self.block_bright = None
        # OpenCV feature centroids. Optional: models written before the
        # OpenCV integration do not have them, in which case the classifier
        # falls back to edge/std/brightness — same pattern as brightness
        # itself in the pre-2026-11-14 models.
        self.clear_canny = None
        self.block_canny = None
        self.clear_bimod = None
        self.block_bimod = None
        self.clear_n = 0
        self.block_n = 0

    @property
    def ready(self):
        return self.clear_n >= 8 and self.block_n >= 8

    def load(self, path):
        # utf-8-sig: learn.json files written by the PowerShell tools carry a
        # UTF-8 BOM, which plain utf-8 decoding rejects.
        with open(path, "r", encoding="utf-8-sig") as f:
            saved = json.load(f)
        # The seed file uses explicit clearEdge/blockEdge names because
        # clearMean/blockMean are ambiguous between tools. See the PowerShell
        # original for the full history of that confusion.
        if saved.get("clearEdge") is not None:
            self.clear_edge = saved["clearEdge"]
            self.block_edge = saved["blockEdge"]
            self.clear_bright = saved.get("clearMean")
            self.block_bright = saved.get("blockMean")
        else:
            self.clear_edge = saved.get("clearMean")
            self.block_edge = saved.get("blockMean")
            self.clear_bright = saved.get("clearBright")
            self.block_bright = saved.get("blockBright")
        self.clear_std = saved.get("clearStd")
        self.block_std = saved.get("blockStd")
        self.clear_canny = saved.get("clearCanny")
        self.block_canny = saved.get("blockCanny")
        self.clear_bimod = saved.get("clearBimod")
        self.block_bimod = saved.get("blockBimod")
        self.clear_n = int(saved.get("clearN", 0))
        self.block_n = int(saved.get("blockN", 0))

    def save(self, path, servo):
        out = {
            "clearEdge": self.clear_edge,
            "clearStd": self.clear_std,
            "clearMean": self.clear_bright,
            "blockEdge": self.block_edge,
            "blockStd": self.block_std,
            "blockMean": self.block_bright,
            "clearCanny": self.clear_canny,
            "blockCanny": self.block_canny,
            "clearBimod": self.clear_bimod,
            "blockBimod": self.block_bimod,
            "clearN": self.clear_n,
            "blockN": self.block_n,
            "edgeScale": EDGE_SCALE,
            "stdScale": STD_SCALE,
            "meanScale": MEAN_SCALE,
            "cannyScale": CANNY_SCALE,
            "bimodScale": BIMODAL_SCALE,
            "servo": servo,
            "measuredAt": datetime.now().strftime("%Y-%m-%d"),
        }
        with open(path, "w", encoding="utf-8") as f:
            json.dump(out, f, indent=2)

    def update(self, kind, edge, std, bright, canny=None, bimod=None):
        if kind == "clear":
            if self.clear_edge is None:
                self.clear_edge, self.clear_std = edge, std
                if bright is not None:
                    self.clear_bright = bright
                if canny is not None:
                    self.clear_canny = canny
                if bimod is not None:
                    self.clear_bimod = bimod
            else:
                self.clear_edge = round((1 - ALPHA) * self.clear_edge + ALPHA * edge, 1)
                self.clear_std = round((1 - ALPHA) * self.clear_std + ALPHA * std, 1)
                if bright is not None:
                    if self.clear_bright is None:
                        self.clear_bright = bright
                    else:
                        self.clear_bright = round(
                            (1 - ALPHA) * self.clear_bright + ALPHA * bright, 1
                        )
                if canny is not None:
                    if self.clear_canny is None:
                        self.clear_canny = canny
                    else:
                        self.clear_canny = round(
                            (1 - ALPHA) * self.clear_canny + ALPHA * canny, 1
                        )
                if bimod is not None:
                    if self.clear_bimod is None:
                        self.clear_bimod = bimod
                    else:
                        self.clear_bimod = round(
                            (1 - ALPHA) * self.clear_bimod + ALPHA * bimod, 3
                        )
            self.clear_n += 1
        else:
            if self.block_edge is None:
                self.block_edge, self.block_std = edge, std
                if bright is not None:
                    self.block_bright = bright
                if canny is not None:
                    self.block_canny = canny
                if bimod is not None:
                    self.block_bimod = bimod
            else:
                self.block_edge = round((1 - ALPHA) * self.block_edge + ALPHA * edge, 1)
                self.block_std = round((1 - ALPHA) * self.block_std + ALPHA * std, 1)
                if bright is not None:
                    if self.block_bright is None:
                        self.block_bright = bright
                    else:
                        self.block_bright = round(
                            (1 - ALPHA) * self.block_bright + ALPHA * bright, 1
                        )
                if canny is not None:
                    if self.block_canny is None:
                        self.block_canny = canny
                    else:
                        self.block_canny = round(
                            (1 - ALPHA) * self.block_canny + ALPHA * canny, 1
                        )
                if bimod is not None:
                    if self.block_bimod is None:
                        self.block_bimod = bimod
                    else:
                        self.block_bimod = round(
                            (1 - ALPHA) * self.block_bimod + ALPHA * bimod, 3
                        )
            self.block_n += 1

    def blocked(self, band):
        """Nearest-centroid vote. Returns True when the band looks blocked.

        The previous hardcoded rule assumed open floor has HIGHER edge/std
        than an obstacle; measured on this robot that is backwards (open
        floor is bright and smooth, obstacles are dark and busy). Comparing
        distances to the two centroids removes the sign assumption entirely.
        """
        if self.clear_edge is None or self.block_edge is None:
            return True  # no model: be cautious

        d_clear = ((band["edge_pct"] - self.clear_edge) / EDGE_SCALE) ** 2
        d_block = ((band["edge_pct"] - self.block_edge) / EDGE_SCALE) ** 2
        d_clear += ((band["std"] - self.clear_std) / STD_SCALE) ** 2
        d_block += ((band["std"] - self.block_std) / STD_SCALE) ** 2

        if self.clear_bright is not None and self.block_bright is not None:
            d_clear += ((band["mean"] - self.clear_bright) / MEAN_SCALE) ** 2
            d_block += ((band["mean"] - self.block_bright) / MEAN_SCALE) ** 2

        # OpenCV features participate only when BOTH the model has centroids
        # for them AND the frame provided them. A model trained before the
        # integration, or a machine without cv2, silently falls back to the
        # three-feature classifier — which still separates the classes.
        if (
            self.clear_canny is not None
            and self.block_canny is not None
            and "canny_pct" in band
        ):
            d_clear += ((band["canny_pct"] - self.clear_canny) / CANNY_SCALE) ** 2
            d_block += ((band["canny_pct"] - self.block_canny) / CANNY_SCALE) ** 2
        if (
            self.clear_bimod is not None
            and self.block_bimod is not None
            and "bimodality" in band
        ):
            d_clear += ((band["bimodality"] - self.clear_bimod) / BIMODAL_SCALE) ** 2
            d_block += ((band["bimodality"] - self.block_bimod) / BIMODAL_SCALE) ** 2

        return math.sqrt(d_block) < math.sqrt(d_clear)


def age_ms(value):
    """Sensor ages are uint32 with 0xFFFFFFFF for 'never received'. Anything
    that large is treated as no reading; callers only compare against
    1000/1500 ms so the exact value above that is irrelevant."""
    if value is None:
        return -1
    n = float(value)
    if n < 0 or n > 2**31 - 1:
        return -1
    return int(n)


def main():
    p = argparse.ArgumentParser(description="Bobby camera-first explorer")
    p.add_argument("--ip", default="192.168.254.105")
    p.add_argument("--duration-min", type=int, default=20)
    p.add_argument("--speed", type=int, default=150)
    p.add_argument("--burst-ms", type=int, default=300)
    p.add_argument("--spin-ms", type=int, default=500)
    p.add_argument("--reverse-ms", type=int, default=400)
    p.add_argument("--frame-every-sec", type=int, default=15)
    p.add_argument("--lcd-every-sec", type=int, default=45)
    p.add_argument("--dark-scene-mean", type=float, default=60.0)
    p.add_argument("--ultrasonic-floor-cm", type=int, default=45)
    p.add_argument("--slow-approach-cm", type=int, default=80)
    p.add_argument("--sweep-every-moves", type=int, default=4)
    # MEASURED on this robot (2026-11-14): only 40-45 sees the floor filling
    # the measurement window. 60+ points at furniture or the ceiling, which
    # reads as "blocked" and stops the robot moving. 90 is mechanically
    # centred but points at the ceiling here.
    p.add_argument("--servo-center", type=int, default=42)
    p.add_argument("--side-drop-threshold", type=float, default=12.0)
    p.add_argument("--steer-cooldown-sec", type=int, default=6)
    p.add_argument("--stuck-move-cm", type=int, default=3)
    p.add_argument("--stuck-bursts", type=int, default=4)
    p.add_argument("--reset-model", action="store_true")
    p.add_argument("--seed-model", default="")
    p.add_argument("--out-dir", default="")
    args = p.parse_args()

    out_dir = Path(args.out_dir) if args.out_dir else Path.cwd() / "bobby-cam"
    out_dir.mkdir(parents=True, exist_ok=True)
    frame_dir = out_dir / "frames"
    frame_dir.mkdir(exist_ok=True)
    log_path = out_dir / "cam.log"
    learn_path = out_dir / "learn.json"

    def log(line):
        entry = f"{datetime.now().strftime('%H:%M:%S')}  {line}"
        print(entry, flush=True)
        with open(log_path, "a", encoding="utf-8") as f:
            f.write(entry + "\n")

    bobby = Bobby(args.ip)

    def send(var, val):
        bobby.send_cmd(var, val)

    def grab(tag):
        path = out_dir / f"tmp-{tag}.jpg"
        return path if bobby.grab_frame(path) else None

    # ---- model load / seed ----
    model = Model()
    if args.reset_model and learn_path.exists():
        learn_path.unlink()
        log("learn.json cleared (--reset-model)")
    if not learn_path.exists() and args.seed_model and Path(args.seed_model).exists():
        try:
            import shutil

            shutil.copy(args.seed_model, learn_path)
            log(f"seeded model from {args.seed_model}")
        except OSError:
            log(f"WARN: could not seed from {args.seed_model}")
    if learn_path.exists():
        try:
            model.load(learn_path)
            log(
                f"loaded learned model: clear(e={model.clear_edge} s={model.clear_std} "
                f"b={model.clear_bright} n={model.clear_n}) "
                f"block(e={model.block_edge} s={model.block_std} "
                f"b={model.block_bright} n={model.block_n})"
            )
        except (OSError, ValueError, KeyError):
            log("WARN: learn.json unreadable; starting fresh")

    def save_model():
        try:
            model.save(learn_path, args.servo_center)
        except OSError:
            log("WARN: could not save learn.json")

    # ---- setup ----
    log("=== CAMERA-FIRST EXPLORER (python) START ===")
    log(
        f"duration={args.duration_min}min speed={args.speed} "
        f"burst={args.burst_ms}ms slowApproach={args.slow_approach_cm}cm "
        f"opencv={'on' if HAS_CV2 else 'off'}"
    )

    send("servo", args.servo_center)
    send("speed", args.speed)
    send("flash", 0)
    send("quality", 10)
    send("fps", 10)
    send("lcd", "text")
    time.sleep(0.8)

    start = bobby.get_status()
    if start is None:
        log(f"ABORT: cannot reach {args.ip}")
        sys.exit(1)
    log(f"connected: rssi={start.get('rssi')} ultrasonic={start.get('ultrasonicCm')}cm")

    # ---- adaptive lighting ----
    def measure_ambient():
        f = grab("amb")
        if not f:
            return None
        m = measure_floor_band(f)
        f.unlink(missing_ok=True)
        return m

    ambient = measure_ambient()
    if ambient is None:
        log("ABORT: camera not responding")
        sys.exit(1)
    log(f"ambient (LED off): mean={ambient['mean']} std={ambient['std']}")

    flash_level = 0
    if ambient["mean"] < args.dark_scene_mean:
        for level in (80, 140, 200):
            send("flash", level)
            time.sleep(0.7)
            probe = measure_ambient()
            if probe:
                log(f"  LED {level} -> mean={probe['mean']} std={probe['std']}")
                if probe["mean"] >= args.dark_scene_mean:
                    flash_level = level
                    break
            flash_level = level
        log(f"scene was dark; using LED at {flash_level}")
    else:
        log("scene is bright enough; LED stays off")

    # ---- calibration ----
    samples = []
    for i in range(6):
        f = grab(f"cal{i}")
        if f:
            m = measure_floor_band(f)
            if m:
                samples.append(m)
            f.unlink(missing_ok=True)
        if len(samples) >= 3:
            break
        time.sleep(0.4)
    if not samples:
        log("ABORT: could not calibrate camera after 6 attempts")
        send("car", 3)
        sys.exit(1)

    base_edge = round(sum(s["edge_pct"] for s in samples) / len(samples), 1)
    base_std = round(sum(s["std"] for s in samples) / len(samples), 1)
    base_near_far = round(sum(s["near_far"] for s in samples) / len(samples), 2)
    log(f"calibrated floor band: edge={base_edge}% std={base_std} near/far={base_near_far}")
    log("  (samples: " + " ".join(
        f"e{s['edge_pct']}/s{s['std']}/n{s['near_far']}" for s in samples) + ")")
    log(
        "classifier: nearest-centroid over edge/std/brightness "
        f"(model={'learned' if model.ready else 'default'})"
    )

    # Side-awareness baseline: the flash LED is off-centre, so one side is
    # naturally darker. Only a departure from THAT is an intrusion.
    base_left_drop = round(
        sum(s["mean"] - s["left_mean"] for s in samples) / len(samples), 1
    )
    base_right_drop = round(
        sum(s["mean"] - s["right_mean"] for s in samples) / len(samples), 1
    )
    log(
        f"side baseline: leftDrop={base_left_drop} rightDrop={base_right_drop} "
        "(natural LED imbalance)"
    )

    # ---- main loop state ----
    limit_sec = args.duration_min * 60
    start_time = time.monotonic()

    # Continue frame numbering from whatever exists, so multi-session runs
    # do not overwrite earlier frames.
    frame_index = 0
    existing = list(frame_dir.glob("f*.jpg"))
    if existing:
        for e in existing:
            m = re.match(r"^f(\d+)$", e.stem)
            if m:
                frame_index = max(frame_index, int(m.group(1)))
        log(f"continuing frame numbering from f{frame_index + 1:04d} ({len(existing)} existing)")

    last_frame_at = 0.0
    last_lcd_at = -999.0
    last_log_at = -999.0
    total_forward = total_avoid = total_steer = 0
    total_unstuck = total_blind = total_rear_blocked = 0
    total_corner_escapes = 0
    last_corner_escape_at = -999
    stuck_streak = 0
    last_move_tof = None
    last_move_us = None
    last_steer_at = -999.0
    us_history = []
    last_good_us = -1
    us_stale_reuse = 0
    last_lcd_state = ""
    last_lcd_thought = ""

    def set_lcd(state, thought):
        row1 = ("AI MODE  " + state)[:16].ljust(16)
        row2 = thought[:15]
        try:
            requests.get(
                f"{bobby.base}/control",
                params={"var": "lcdtext", "val": row1 + "\n" + row2},
                timeout=3,
            )
        except requests.RequestException:
            pass

    def set_lcd_if_changed(state, thought):
        nonlocal last_lcd_state, last_lcd_thought
        if state == last_lcd_state and thought == last_lcd_thought:
            return
        set_lcd(state, thought)
        last_lcd_state, last_lcd_thought = state, thought

    def servo_sweep():
        """Sweep the camera across the floor-viewing band and report which
        angles are blocked. Inspects the scene without moving the chassis, so
        it is immune to motor drift."""
        angles = [35, 40, 45, 50, 55]
        results = []
        for a in angles:
            send("servo", a)
            time.sleep(0.55)  # MG90S travel + auto-exposure settle
            f = grab(f"sweep{a}")
            if f:
                band = measure_floor_band(f)
                if band:
                    results.append(
                        {
                            "angle": a,
                            "blocked": model.blocked(band),
                            "edge": band["edge_pct"],
                            "std": band["std"],
                            "near_far": band["near_far"],
                        }
                    )
                f.unlink(missing_ok=True)
        send("servo", args.servo_center)
        time.sleep(0.4)
        return results

    def rear_safe(side_left, side_right, front_cm):
        """Allow a short reverse when the front is close (backing away from a
        known hazard); refuse when the front is clear AND a flank is intruded,
        because then the reverse is blind into an unknown."""
        if front_cm is not None and 0 <= front_cm < args.ultrasonic_floor_cm:
            return True
        if side_left or side_right:
            return False
        return True

    def safe_reverse(ms, side_left, side_right, front_cm):
        if not rear_safe(side_left, side_right, front_cm):
            log("  rear unsafe (flank intruded, front clear); skipping reverse")
            return False
        send("car", 5)
        time.sleep(ms / 1000.0)
        send("car", 3)
        time.sleep(0.2)
        return True

    try:
        while time.monotonic() - start_time < limit_sec:
            elapsed = time.monotonic() - start_time

            # ---- PERCEIVE ----
            frame = grab("live")
            band = measure_floor_band(frame) if frame else None
            status = bobby.get_status()

            us_cm = int(status.get("ultrasonicCm", -1)) if status else -1
            us_age = age_ms(status.get("ultrasonicAgeMs")) if status else -1
            tof_cm = int(status.get("tofCm", -1)) if status else -1
            tof_age = age_ms(status.get("tofAgeMs")) if status else -1

            cam_blocked = False
            cam_detail = "no frame"
            if band:
                cam_blocked = model.blocked(band)
                cam_detail = f"e{band['edge_pct']}/s{band['std']}/n{band['near_far']}"

            # ---- SENSOR VALIDITY ----
            tof_valid = tof_cm >= 0 and 0 <= tof_age < 1000
            tof_present = tof_age >= 0 and tof_age < 1000
            # When the ToF is absent the ultrasonic is the ONLY sensor, so its
            # age window widens and the last good reading is retained.
            us_age_limit = 1500 if tof_present else 4000
            us_valid = 0 <= us_cm < 255 and 0 <= us_age < us_age_limit
            if us_valid:
                us_history.append(us_cm)
                if len(us_history) > 3:
                    us_history = us_history[-3:]
                last_good_us = us_cm
            us_median = (
                sorted(us_history)[len(us_history) // 2] if us_history else -1
            )
            if not us_valid and not tof_present and last_good_us >= 0:
                us_median = last_good_us
                us_valid = True
                us_stale_reuse += 1

            # ---- SIDE AWARENESS ----
            side_left = side_right = False
            side_detail = ""
            if band:
                left_drop = (band["mean"] - band["left_mean"]) - base_left_drop
                right_drop = (band["mean"] - band["right_mean"]) - base_right_drop
                side_left = left_drop >= args.side_drop_threshold
                side_right = right_drop >= args.side_drop_threshold
                if side_left or side_right:
                    side_detail = ("L" if side_left else "") + ("R" if side_right else "")

            # ---- DECIDE ----
            front_cm = -1
            if tof_valid and tof_cm < 255:
                front_cm = tof_cm
            elif us_valid and us_median < 255:
                front_cm = us_median

            if not tof_valid and not us_valid:
                action, reason, thought = "stop", "no distance sensor", "sensors blind"
            elif tof_valid and tof_cm < args.ultrasonic_floor_cm:
                action, reason, thought = "avoid", f"tof {tof_cm}cm", f"tof {tof_cm}cm"
            elif us_valid and us_median < args.ultrasonic_floor_cm:
                action, reason, thought = "avoid", f"us {us_median}cm", f"us {us_median}cm"
            elif cam_blocked:
                # CAMERA VETO: both distance sensors report clear but the
                # floor band looks blocked. Absorbing obstacles (rope posts,
                # pet fur) swallow the ultrasonic echo and sit under the ToF's
                # range gate; the camera is the only sensor that sees them.
                action, reason, thought = "avoid", f"cam veto {cam_detail}", "cam blocked"
            elif tof_valid and tof_cm == 255 and us_cm == 255:
                action, reason, thought = "probe", "both 255 + cam clear", "probing"
            elif not tof_valid and us_cm == 255:
                action, reason, thought = "probe", "us 255 + cam clear", "probing"
            else:
                action = "forward"
                reason = f"tof {tof_cm}cm" if tof_valid else f"us {us_median}cm"
                thought = f"clear {tof_cm}cm" if tof_valid and tof_cm < 255 else "clear"

                steer_ready = (elapsed - last_steer_at) >= args.steer_cooldown_sec
                if steer_ready and side_left and not side_right:
                    action, reason, thought = "steerRight", f"side L {side_detail}", "side left"
                elif steer_ready and side_right and not side_left:
                    action, reason, thought = "steerLeft", f"side R {side_detail}", "side right"
                elif side_left and side_right:
                    action, reason, thought = "avoid", f"both sides {side_detail}", "narrow gap"

            # ---- SLOW APPROACH ----
            if action == "forward" and 0 <= front_cm < args.slow_approach_cm:
                thought = f"slow {front_cm}cm"

            # ---- FREQUENT FLOOR CHECK ----
            if (
                action == "forward"
                and total_forward > 0
                and total_forward % args.sweep_every_moves == 0
            ):
                set_lcd_if_changed("SCAN   ", "floor check")
                sweep = servo_sweep()
                blocked_angles = [s for s in sweep if s["blocked"]]
                sweep_text = " ".join(
                    f"X{s['angle']}" if s["blocked"] else str(s["angle"]) for s in sweep
                )
                log(f"  floor check: {sweep_text}")
                if len(blocked_angles) >= 3:
                    action, reason, thought = "avoid", (
                        f"sweep {len(blocked_angles)}/{len(sweep)} blocked"
                    ), "view blocked"
                elif blocked_angles:
                    thought = f"side {blocked_angles[0]['angle']}"

            # ---- STUCK DETECTION ----
            if action in ("forward", "probe"):
                if last_move_tof is not None and tof_valid and tof_cm < 255:
                    if abs(tof_cm - last_move_tof) >= args.stuck_move_cm:
                        stuck_streak = 0
                    else:
                        stuck_streak += 1
                elif last_move_us is not None and us_valid:
                    if abs(us_median - last_move_us) >= args.stuck_move_cm:
                        stuck_streak = 0
                    else:
                        stuck_streak += 1
                if stuck_streak >= args.stuck_bursts:
                    action, reason, thought = "unstuck", f"no movement x{stuck_streak}", "stuck!"

            # ---- ACT ----
            if action in ("forward", "probe"):
                set_lcd_if_changed("PROBE  " if action == "probe" else "EXPLORE", thought)
                burst = args.burst_ms * 0.5 if action == "probe" else args.burst_ms
                if action == "forward" and 0 <= front_cm < args.slow_approach_cm:
                    burst *= 0.5
                if tof_valid and tof_cm < 255:
                    last_move_tof = tof_cm
                if us_valid:
                    last_move_us = us_median

                send("car", 1)
                time.sleep(burst / 1000.0)
                send("car", 3)
                time.sleep(0.2)
                total_forward += 1

                # LEARN: after driving, look again. A still-healthy band is a
                # confirmed "clear" example.
                after = grab("after")
                if after:
                    after_band = measure_floor_band(after)
                    if after_band:
                        kind = "block" if model.blocked(after_band) else "clear"
                        model.update(
                            kind,
                            after_band["edge_pct"],
                            after_band["std"],
                            after_band["mean"],
                            after_band.get("canny_pct"),
                            after_band.get("bimodality"),
                        )
                    after.unlink(missing_ok=True)

            elif action == "unstuck":
                set_lcd_if_changed("UNSTUCK", thought)
                log(f"  UNSTUCK: no movement for {stuck_streak} bursts, escalating")
                total_unstuck += 1
                level = total_unstuck % 4
                send("speed", 180)
                if level == 0:
                    safe_reverse(600, side_left, side_right, tof_cm)
                    send("car", 1)
                    time.sleep(0.6)
                    send("car", 3)
                elif level == 1:
                    send("car", 15)
                    time.sleep(0.7)
                    send("car", 3)
                    time.sleep(0.2)
                    send("car", 10)
                    time.sleep(0.7)
                    send("car", 3)
                elif level == 2:
                    for diag in ("6", "7", "8", "9"):
                        send("car", diag)
                        time.sleep(0.55)
                        send("car", 3)
                        time.sleep(0.15)
                else:
                    safe_reverse(900, side_left, side_right, tof_cm)
                    send("car", 15)
                    time.sleep(0.9)
                    send("car", 3)
                send("speed", args.speed)
                time.sleep(0.3)
                stuck_streak = 0
                last_move_tof = None
                last_move_us = None

            elif action == "stop":
                set_lcd_if_changed("BLIND  ", thought)
                send("car", 3)
                time.sleep(0.4)
                total_blind += 1

            elif action in ("steerRight", "steerLeft"):
                set_lcd_if_changed("STEER  ", thought)
                turn = "10" if action == "steerRight" else "15"
                send("car", turn)
                time.sleep(args.spin_ms * 0.6 / 1000.0)
                send("car", 3)
                time.sleep(0.25)
                send("car", 1)
                time.sleep(args.burst_ms / 1000.0)
                send("car", 3)
                time.sleep(0.2)
                total_forward += 1
                total_steer += 1
                last_steer_at = elapsed

            else:  # avoid
                set_lcd_if_changed("AVOID  ", thought)
                send("car", 3)
                time.sleep(0.2)

                # LEARN: only record a blocked example when the CAMERA judged
                # this band blocked. An avoid triggered by a distance sensor
                # says nothing about the floor band, and recording it anyway
                # is what polluted the block cluster until the discriminator
                # inverted.
                if band and cam_blocked:
                    model.update(
                        "block",
                        band["edge_pct"],
                        band["std"],
                        band["mean"],
                        band.get("canny_pct"),
                        band.get("bimodality"),
                    )

                reversed_ok = safe_reverse(args.reverse_ms, side_left, side_right, tof_cm)
                if not reversed_ok:
                    total_rear_blocked += 1
                time.sleep(0.25)

                # Corner-trap detection. When the rear is repeatedly unsafe
                # the robot is boxed in: every avoid turns a little, but not
                # enough to bring clear floor into view, so the next
                # iteration hits the same wall. The escape is a full
                # maneuver: back out first (the front is close, so reversing
                # is backing AWAY from the visible hazard and is safe even
                # when the flanks are intruded), then a long turn that
                # alternates direction each escape so the robot cannot orbit
                # the same corner forever.
                #
                # The turn uses the per-motor-group command for an
                # asymmetric pivot when the firmware supports it: outer
                # wheels fast, inner wheels slow turns tighter than a
                # symmetric spin at the same speed.
                corner_trapped = total_rear_blocked >= 6 and (total_avoid - last_corner_escape_at) >= 6
                if corner_trapped:
                    log(
                        f"  CORNER TRAP: {total_rear_blocked} refused reverses; "
                        f"executing decisive escape"
                    )
                    # Back out: front is close, so this is away from the
                    # visible hazard. Bounded and slow.
                    send("car", 5)
                    time.sleep(0.9)
                    send("car", 3)
                    time.sleep(0.3)

                    # Long turn, alternating direction per escape.
                    turn = "2" if total_corner_escapes % 2 == 0 else "4"
                    if status is not None and status.get("motorSpeed") is not None:
                        # Asymmetric pivot: left/right at different speeds.
                        if turn == "2":
                            send("motorgroup", "5,200")   # left fast
                            send("motorgroup", "10,90")   # right slow
                        else:
                            send("motorgroup", "5,90")    # left slow
                            send("motorgroup", "10,200")  # right fast
                    send("car", turn)
                    time.sleep(args.spin_ms * 4.0 / 1000.0)
                    send("car", 3)
                    if status is not None and status.get("motorSpeed") is not None:
                        send("motorgroup", "15,255")  # restore symmetric
                    time.sleep(0.4)
                    last_corner_escape_at = total_avoid
                    total_corner_escapes += 1
                else:
                    # Alternate turn direction and arc/spin so a corner is not
                    # always taken the same way.
                    use_arc = total_avoid % 2 == 1
                    if use_arc:
                        arc = "2" if total_avoid % 4 == 1 else "4"
                        send("car", arc)
                        time.sleep(args.spin_ms * 1.4 / 1000.0)
                    else:
                        send("car", 15)
                        time.sleep(args.spin_ms / 1000.0)
                    send("car", 3)
                    time.sleep(0.35)
                total_avoid += 1

            save_model()

            # ---- keep the interesting frames ----
            if frame and (elapsed - last_frame_at >= args.frame_every_sec or action == "avoid"):
                last_frame_at = elapsed
                frame_index += 1
                keep = frame_dir / f"f{frame_index:04d}.jpg"
                frame.rename(keep)
            elif frame:
                frame.unlink(missing_ok=True)

            if elapsed - last_lcd_at >= args.lcd_every_sec:
                last_lcd_at = elapsed
                state = "EXPLORE" if action == "forward" else "AVOID  "
                set_lcd(state, f"f{total_forward} a{total_avoid}")

            if elapsed - last_log_at >= 20:
                last_log_at = elapsed
                if model.ready:
                    cv_part = ""
                    if model.clear_canny is not None and model.block_canny is not None:
                        cv_part = (
                            f" c{model.clear_canny}/{model.block_canny}"
                            f" b{model.clear_bimod}/{model.block_bimod}"
                        )
                    learned = (
                        f"clear(e{model.clear_edge}/s{model.clear_std}/b{model.clear_bright}) "
                        f"block(e{model.block_edge}/s{model.block_std}/b{model.block_bright}) "
                        f"model=learned{cv_part}"
                    )
                else:
                    learned = f"learning ({model.clear_n} clear / {model.block_n} block)"
                log(
                    f"t={elapsed:5.0f}s {action:<8} {reason:<24} "
                    f"fwd={total_forward} avoid={total_avoid} steer={total_steer} "
                    f"stuck={total_unstuck} blind={total_blind} rearX={total_rear_blocked} "
                    f"corner={total_corner_escapes} usReuse={us_stale_reuse} | {learned}"
                )

    except KeyboardInterrupt:
        log("interrupted by user")
    finally:
        send("car", 3)
        send("speed", 240)
        set_lcd("DONE   ", "run complete")
        save_model()
        log(
            f"=== END: fwd={total_forward} avoid={total_avoid} steer={total_steer} "
            f"stuck={total_unstuck} blind={total_blind} rearX={total_rear_blocked} "
            f"corner={total_corner_escapes} usReuse={us_stale_reuse} frames={frame_index} ==="
        )
        log(
            f"learned: clear(m={model.clear_bright} s={model.clear_std} n={model.clear_n}) "
            f"block(m={model.block_bright} s={model.block_std} n={model.block_n})"
        )
        log(f"elapsed={time.monotonic() - start_time:.1f}s")


if __name__ == "__main__":
    main()
