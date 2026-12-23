#!/usr/bin/env python3
"""Bobby camera-first explorer.

Drives the robot over HTTP using the camera as the primary obstacle sensor,
with the iToF and ultrasonic as distance evidence and a self-learning
nearest-centroid classifier for the floor-band analysis.

The decision ladder:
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
import shutil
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
# Live object detection (YOLOv8n via cv2.dnn).
#
# Detects people and animals in the camera view and greets them on the LCD
# with a randomised message. Runs on the FULL frame (not the floor band)
# because faces and bodies appear in the upper half of the image.
#
# The model is YOLOv8n at 320x320 input: ~30 ms/frame on this CPU after
# warmup, ~12 MB ONNX. Only the greeting-worthy classes are kept; furniture
# detections are ignored.
#
# Greetings fire at most once per GREETING_COOLDOWN_SEC per class, so a
# person standing in view does not spam the LCD every cycle.
# ---------------------------------------------------------------------------
YOLO_INPUT = 320
GREETING_CONFIDENCE = 0.5
GREETING_COOLDOWN_SEC = 45.0
# Run YOLO on every captured perception frame. The per-class greeting
# cooldown prevents repeat announcements while keeping detection current.
GREETING_EVERY_N_CYCLES = 1

# COCO class ids this build cares about.
GREETING_CLASSES = {
    0: "person",
    15: "bird",
    16: "cat",
    17: "dog",
    18: "horse",
    19: "sheep",
    20: "cow",
    21: "elephant",
    22: "bear",
    23: "zebra",
    24: "giraffe",
}

GREETINGS = {
    "person": [
        "Hi human!",
        "Hello there!",
        "Oh hi!",
        "Beep! Hello!",
        "Hi friend!",
        "Nice to see you",
        "Greetings!",
        "Well hello!",
    ],
    "cat": [
        "Oh, a cat!",
        "Meow! Hi cat",
        "A kitty! Hello",
        "Hi cat!",
        "What a cat!",
        "Purr... hello",
    ],
    "dog": [
        "Oh, a dog!",
        "Woof! Hi dog",
        "Hi dog!",
        "Good dog!",
        "A doggo! Hi",
        "Such a good boy",
    ],
    "bird": [
        "Oh, a bird!",
        "Tweet! Hi bird",
        "Hi bird!",
        "A birdie! Hi",
    ],
    # Generic animal greeting for the rest (horse, sheep, cow, ...).
    "_animal": [
        "Oh, an animal!",
        "Hello, creature",
        "Hi animal!",
        "Beep! An animal",
    ],
}


def greeting_for(class_name):
    """Pick a random greeting for a detected class."""
    import random as _random

    pool = GREETINGS.get(class_name, GREETINGS["_animal"])
    return _random.choice(pool)


class GreetingGenerator:
    """Generates fresh greeting lines with the local LLM (Ollama).

    The canned pools never run out, but a robot that says the same eight
    lines forever feels scripted. When Ollama is reachable, this asks the
    local model for a short, friendly line for the detected class and
    falls back to the canned pool on any failure (offline, slow, or an
    over-long answer). The LCD is 16 chars per row, so anything longer is
    truncated by set_lcd_greeting anyway; we cap the request here to keep
    latency bounded.
    """

    def __init__(self, model, log):
        self.model = model
        self.log = log
        self.available = False
        try:
            import requests as _r

            _r.get("http://localhost:11434/api/version", timeout=3)
            self.available = True
        except Exception:
            pass  # offline: canned greetings still work

    def generate(self, class_name):
        """Return an LLM greeting line, or None to use the canned pool."""
        if not self.available:
            return None
        try:
            import json as _json

            import requests as _r

            prompt = (
                f"Write one short, warm greeting a small robot would say to a "
                f"{class_name} it sees. Maximum 16 characters. Reply with the "
                f"greeting text only, no quotes, no explanation."
            )
            if self.model.startswith("qwen3"):
                prompt += "\n/no_think"
            r = _r.post(
                "http://localhost:11434/api/generate",
                json={
                    "model": self.model,
                    "prompt": prompt,
                    "stream": False,
                    "keep_alive": -1,
                    "think": False,
                    # Schema-constrained JSON: without it the model spends
                    # its token budget thinking and num_predict truncates
                    # before any greeting text appears (measured 2026-12-23:
                    # plain text returned "Hmm, the user wants..." then cut).
                    "format": {
                        "type": "object",
                        "properties": {"greeting": {"type": "string"}},
                        "required": ["greeting"],
                    },
                    "options": {"temperature": 0.9, "num_predict": 48},
                },
                timeout=8,
            )
            r.raise_for_status()
            parsed = _json.loads(r.json().get("response", ""))
            text = str(parsed.get("greeting", "")).strip().strip('"').strip()
            # Reject unusable answers: empty, over-long, or meta-commentary.
            if not text or len(text) > 40 or "\n" in text:
                return None
            return text[:16]
        except Exception:
            return None


class ObjectGreeter:
    """Runs YOLOv8n on captured frames and greets people/animals.

    Falls back gracefully: without cv2, without the model file, or on any
    inference error, detect() returns an empty list and the explorer carries
    on with the rest of its perception.
    """

    def __init__(self, model_path, log, greeting_generator=None):
        self.log = log
        self.net = None
        self.greeting_generator = greeting_generator
        self.last_greet_at = {}  # class name -> monotonic time
        if not HAS_CV2:
            return
        try:
            self.net = cv2.dnn.readNetFromONNX(str(model_path))
        except cv2.error as e:
            log(f"WARN: object detection unavailable ({e})")

    @property
    def available(self):
        return self.net is not None

    def detect(self, image_path, confidence=None):
        """Return [(class_name, confidence, (x1,y1,x2,y2)), ...] for hits.

        The box is in full-frame pixel coordinates, used by the look-up
        behavior to decide whether the subject is above the floor band
        (worth looking up at) and where horizontally.

        `confidence` overrides GREETING_CONFIDENCE. The ultrasonic-triggered
        look-up passes a lower floor (0.35): when the ultrasonic has already
        confirmed something solid is physically close, a partial leg or paw
        scoring below the normal 0.5 threshold is still real evidence, and
        rejecting it would make the robot ignore the very subject standing
        in front of it.
        """
        if self.net is None:
            return []
        conf_floor = confidence if confidence is not None else GREETING_CONFIDENCE
        try:
            img = cv2.imread(str(image_path))
            if img is None:
                return []
            h, w = img.shape[:2]
            blob = cv2.dnn.blobFromImage(
                img, 1 / 255.0, (YOLO_INPUT, YOLO_INPUT), swapRB=True, crop=False
            )
            self.net.setInput(blob)
            out = self.net.forward()[0]  # (84, N)
            boxes = out[:4, :]
            scores = out[4:, :]
            class_ids = scores.argmax(axis=0)
            confidences = scores[class_ids, np.arange(scores.shape[1])]

            hits = []
            for i in np.where(confidences > conf_floor)[0]:
                cls = int(class_ids[i])
                if cls not in GREETING_CLASSES:
                    continue
                # Ignore tiny detections: below 4% of frame area they are
                # usually noise at the image edge, not a real subject.
                cx, cy, bw, bh = boxes[:, i]
                if (bw * bh) / (YOLO_INPUT * YOLO_INPUT) < 0.04:
                    continue
                # Convert to full-frame pixel box.
                x1 = int((cx - bw / 2) / YOLO_INPUT * w)
                y1 = int((cy - bh / 2) / YOLO_INPUT * h)
                x2 = int((cx + bw / 2) / YOLO_INPUT * w)
                y2 = int((cy + bh / 2) / YOLO_INPUT * h)
                hits.append((GREETING_CLASSES[cls], float(confidences[i]), (x1, y1, x2, y2)))
            return hits
        except (cv2.error, ValueError):
            return []

    def maybe_greet(self, hits, now, set_lcd_greeting):
        """Fire a greeting if the class is off cooldown. Returns the class.

        `hits` items are (class_name, confidence, box) 3-tuples from detect();
        the box is unused here but must be unpacked to match. The greeting is
        rendered via set_lcd_greeting, which puts it on the LOWER row and
        leaves the state display on top.
        """
        for class_name, conf, _box in hits:
            last = self.last_greet_at.get(class_name, -1e9)
            if now - last < GREETING_COOLDOWN_SEC:
                continue
            self.last_greet_at[class_name] = now
            message = None
            source = "canned"
            if self.greeting_generator is not None:
                message = self.greeting_generator.generate(class_name)
                if message is not None:
                    source = "llm"
            if message is None:
                message = greeting_for(class_name)
            set_lcd_greeting(message)
            self.log(f"  GREET: {class_name} ({conf:.2f}) -> \"{message}\" [{source}]")
            return class_name
        return None

# ---------------------------------------------------------------------------
# Trap detection (OpenCV Tier-2 features).
#
# Two mechanisms that together stop the corner-orbit failure mode:
#
# 1. FRAME-DIFFERENCE LEARNING GATE: only feed frames into the classifier
#    when the scene actually changed, which means the robot moved. During a
#    trap the robot sees near-identical frames of the same wall dozens of
#    times; learning from all of them drags the block centroid over the
#    scene's real features until the classifier calls everything blocked.
#
# 2. ORB PLACE RECOGNITION: detect when the current view matches a recent
#    view. A high match ratio against an older frame means the robot is
#    looking at the same thing — orbiting, not exploring. That signal both
#    gates learning (redundant) and escalates the escape sooner.
# ---------------------------------------------------------------------------
LEARNING_DIFF_MIN = 8.0     # mean abs pixel diff below this = same scene
PLACE_MATCH_RATIO = 0.4     # matched-descriptor fraction = "seen before"
PLACE_HISTORY = 10           # frames of history to compare against


def frame_difference(prev_path, curr_path):
    """Mean absolute pixel difference between two grayscale frames.

    Returns 1.0 (assume different) when either frame is unreadable, so a
    capture failure can never block learning entirely.
    """
    if not HAS_CV2 or prev_path is None or curr_path is None:
        return 1.0
    try:
        a = cv2.imread(str(prev_path), cv2.IMREAD_GRAYSCALE)
        b = cv2.imread(str(curr_path), cv2.IMREAD_GRAYSCALE)
        if a is None or b is None or a.shape != b.shape:
            return 1.0
        return float(cv2.absdiff(a, b).mean())
    except cv2.error:
        return 1.0


class PlaceRecognizer:
    """Detects when the robot keeps seeing the same scene.

    ORB features are extracted each cycle and matched against the last
    PLACE_HISTORY views. A high match count against an older frame means the
    robot is looking at the same thing — it is orbiting, not exploring.

    Falls back to frame-difference-only when cv2 is unavailable: a very low
    diff against the previous frame is a weaker but usable same-scene signal.
    """

    def __init__(self, log):
        self.log = log
        self.history = []  # [(descriptors, timestamp)]
        self.prev_path = None
        if HAS_CV2:
            self.orb = cv2.ORB_create(nfeatures=200)
            self.bf = cv2.BFMatcher(cv2.NORM_HAMMING)

    def seen_before(self, frame_path):
        """Returns (seen_before: bool, match_ratio: float)."""
        if not HAS_CV2:
            # Fallback: raw frame difference against the previous frame.
            diff = frame_difference(self.prev_path, frame_path)
            self.prev_path = frame_path
            return diff < LEARNING_DIFF_MIN * 0.5, 1.0 - diff / 20.0

        try:
            img = cv2.imread(str(frame_path), cv2.IMREAD_GRAYSCALE)
            if img is None:
                return False, 0.0
            kp, des = self.orb.detectAndCompute(img, None)
            if des is None or len(des) < 10:
                return False, 0.0

            best_ratio = 0.0
            # Compare only against frames at least SKIP_RECENT entries back.
            # Matching the immediately-previous frames is expected (the
            # robot moves slowly); an orbit shows up as matching views from
            # several maneuvers ago. The original time-based filter was
            # wrong: at the ~2 s cycle rate every history frame was younger
            # than the 6 s window, so nothing ever matched.
            SKIP_RECENT = 3
            comparable = self.history[:-SKIP_RECENT] if len(self.history) > SKIP_RECENT else []
            for old_des, _old_time in comparable:
                matches = self.bf.match(des, old_des)
                good = [m for m in matches if m.distance < 40]
                ratio = len(good) / len(des)
                best_ratio = max(best_ratio, ratio)

            self.history.append((des, time.monotonic()))
            if len(self.history) > PLACE_HISTORY:
                self.history.pop(0)

            return best_ratio > PLACE_MATCH_RATIO, best_ratio
        except cv2.error:
            return False, 0.0


# ---------------------------------------------------------------------------
# TIER-3 OPENCV FEATURES (2026-12-22)
#
# 1. VISUAL ODOMETRY (goodFeaturesToTrack + calcOpticalFlowPyrLK): estimate
#    the robot's actual rotation between consecutive frames. Commands are
#    open-loop today — a stalled motor or a wedged wheel makes the escape
#    turns silently fail, and the robot re-detects the same wall. The flow
#    angle field gives the real turn; a commanded turn that produced no
#    rotation is a stall, and the escape retries instead of assuming.
#
# 2. CLAHE PREPROCESSING: the 0942 model converged because a dark corner
#    made wall and floor identical in brightness. CLAHE equalizes local
#    contrast before feature extraction, so edge/std stay discriminative in
#    shadows and LED hotspots. Applied inside measure_floor_band.
#
# 3. DISTANCE-TRANSFORM ESCAPE DIRECTION: build the obstacle mask from the
#    floor band, compute the clearance field, and pick the turn direction
#    with the most open space BEFORE moving. Replaces blind alternating
#    turns in the corner escape's first attempt.
#
# 4. BACKGROUND SUBTRACTION (MOG2): separate MOVING obstacles (people, pets)
#    from static ones. A moving obstacle may clear itself — worth a short
#    wait instead of an immediate evade; also a stronger greeting trigger
#    than YOLO alone.
#
# 5. HOUGH WALL DIRECTION: detect the dominant line orientation (walls, tile
#    seams). Escaping a parallel-wall corridor is easier when the robot
#    knows which way the walls run — turn to face the opening.
# ---------------------------------------------------------------------------
# Optical-flow parameters. The band is VGA downscaled to 320x240 for flow;
# 200 corners is plenty at that resolution and keeps LK fast (~5 ms).
FLOW_CORNERS = 200
FLOW_MIN_MOVEMENT_PX = 1.5   # below this per-frame motion = stationary

# Motor stall protection: consecutive commanded-but-not-moving cycles that
# trigger a no-motor cooldown. The cooldown length gives the L293D time to
# shed the stall heat; camera/servo analysis continues during it.
MOTOR_STALL_LIMIT = 3
MOTOR_COOLDOWN_SEC = 20.0


class VisualOdometer:
    """Rotation estimation from the optical-flow angle field.

    The camera looks down at the floor from the chassis, so chassis rotation
    appears as horizontal flow across the whole band. The median flow angle
    (atan2 of the mean optical-flow vector) approximates the turn direction
    and magnitude between two frames.

    Usage: call update() with each live frame path; call turn_since() after
    a maneuver to read the accumulated rotation in degrees (positive =
    clockwise/right).
    """

    def __init__(self, log):
        self.log = log
        self.prev_gray = None
        self.accumulated_deg = 0.0
        self.last_flow_mag = 0.0
        # Dense-flow state: forward translation (cm), divergence, and the
        # raw vertical flow for the LLM summary.
        self.forward_cm = 0.0
        self.last_forward_flow = 0.0
        self.last_divergence = 0.0
        if HAS_CV2:
            self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))

    def _load(self, path):
        try:
            img = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
            if img is None:
                return None
            # Downscale for speed; CLAHE first so shadows do not kill the
            # corners the tracker needs.
            img = self.clahe.apply(img)
            h, w = img.shape
            if w > 320:
                scale = 320.0 / w
                img = cv2.resize(img, (320, int(h * scale)))
            return img
        except cv2.error:
            return None

    def update(self, frame_path):
        """Feed the current frame; returns (rotation_deg, moved: bool) for
        the transition since the previous frame, or (0, False) when flow is
        unavailable."""
        if not HAS_CV2 or frame_path is None:
            return 0.0, False
        gray = self._load(frame_path)
        if gray is None:
            return 0.0, False
        try:
            # DENSE FLOW (Farneback): a per-pixel field gives translation
            # (forward speed), rotation, and divergence (time-to-contact)
            # that sparse corners cannot. Runs at ~15 ms on the 320px frame.
            if self.prev_gray is None:
                self.prev_gray = gray
                return 0.0, False
            flow = cv2.calcOpticalFlowFarneback(
                self.prev_gray, gray, None,
                pyr_scale=0.5, levels=3, winsize=15,
                iterations=3, poly_n=5, poly_sigma=1.2, flags=0,
            )
            self.prev_gray = gray
            h, w = flow.shape[:2]
            fx = flow[:, :, 0]
            fy = flow[:, :, 1]

            # Rotation: horizontal flow at the frame edges is mostly
            # rotation; the center is mostly translation. Use the mean of
            # the outer 20% columns, minus the global mean (translation).
            edge = int(w * 0.2)
            edge_fx = fx[:, :edge].mean() if edge > 0 else 0.0
            edge_fx_r = fx[:, -edge:].mean() if edge > 0 else 0.0
            mean_fx = float(fx.mean())
            # Rotation shows as OPPOSITE horizontal flow on left vs right
            # edges; translation shows the SAME. rot_flow = (right - left)/2.
            rot_flow = (edge_fx_r - edge_fx) / 2.0
            # Translation = the common component.
            trans_flow = mean_fx
            # 1 px ~ 0.5 deg (measured calibration for turn verification).
            rot_deg = rot_flow * 0.5
            self.accumulated_deg += rot_deg

            # Forward translation: the camera looks down at the floor, so
            # driving forward makes the floor texture flow DOWNWARD in the
            # image (near field moves faster). Vertical flow in the lower
            # half is the forward-motion signal.
            lower_fy = float(fy[int(h * 0.5):, :].mean())
            # Positive fy = downward = moving forward (floor slides toward
            # the bottom of the frame). ~0.4 px per cm at this scale.
            self.forward_cm += lower_fy * 0.4
            self.last_forward_flow = lower_fy

            # Time-to-contact: flow DIVERGENCE in the lower band. When the
            # floor texture expands rapidly (large positive divergence), an
            # obstacle is approaching or the robot is accelerating toward
            # something. High divergence + close sensor = brake.
            lower = flow[int(h * 0.5):, :, :]
            div = float((lower[:, :, 0] + lower[:, :, 1]).mean())
            self.last_divergence = div

            mag = math.hypot(trans_flow, lower_fy)
            self.last_flow_mag = mag
            return rot_deg, mag >= FLOW_MIN_MOVEMENT_PX
        except cv2.error:
            self.prev_gray = None
            return 0.0, False

    def reset(self):
        self.accumulated_deg = 0.0

    def turn_since(self):
        return self.accumulated_deg


class EscapePlanner:
    """Distance-transform escape direction from the floor-band mask.

    Builds a binary obstacle mask from the band's backprojection (or Otsu
    fallback), computes the distance transform (clearance to the nearest
    obstacle at every pixel), and compares the left and right halves. The
    side with more clearance is the better first turn direction.
    """

    def __init__(self, log):
        self.log = log

    def plan(self, frame_path, floor_hist=None):
        """Returns (direction: 'L'|'R'|None, detail: str)."""
        if not HAS_CV2 or frame_path is None:
            return None, "no cv2"
        try:
            img = cv2.imread(str(frame_path), cv2.IMREAD_GRAYSCALE)
            if img is None:
                return None, "unreadable"
            h, w = img.shape
            band = img[int(h * 0.55):int(h * 0.80), int(w * 0.15):int(w * 0.85)]
            if band.size == 0:
                return None, "empty band"
            band_u8 = np.clip(band, 0, 255).astype(np.uint8)

            # Obstacle mask: backprojection when the histogram discriminates,
            # Otsu-inverse otherwise (same fallback as measure_floor_band).
            mask = None
            if floor_hist is not None and floor_hist.ready and floor_hist.discriminates:
                band_bgr = cv2.cvtColor(
                    cv2.imread(str(frame_path)), cv2.COLOR_BGR2RGB
                )
                band_bgr = np.clip(
                    band_bgr[int(h * 0.55):int(h * 0.80),
                             int(w * 0.15):int(w * 0.85)],
                    0, 255,
                ).astype(np.uint8)
                backproj = floor_hist.backproject(band_bgr)
                if backproj is not None:
                    mask = (backproj < BACKPROJ_FLOOR_THRESHOLD).astype(np.uint8)
            if mask is None:
                _, otsu = cv2.threshold(
                    band_u8, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU
                )
                mask = (otsu > 0).astype(np.uint8)

            # Clearance field: distance from every pixel to the nearest
            # obstacle pixel. Higher = more open.
            dist = cv2.distanceTransform(1 - mask, cv2.DIST_L2, 3)
            mid = dist.shape[1] // 2
            left_clear = float(dist[:, :mid].mean())
            right_clear = float(dist[:, mid:].mean())
            if abs(left_clear - right_clear) < 0.5:
                return None, f"balanced L{left_clear:.1f} R{right_clear:.1f}"
            if left_clear > right_clear:
                return "L", f"L{left_clear:.1f} > R{right_clear:.1f}"
            return "R", f"R{right_clear:.1f} > L{left_clear:.1f}"
        except cv2.error:
            return None, "cv2 error"


class MotionDetector:
    """MOG2 background subtraction over the floor band.

    Distinguishes MOVING obstacles (people, pets) from static ones. A moving
    obstacle may clear itself, so the avoid logic can wait briefly instead
    of evading; motion in the band is also a greeting trigger independent of
    YOLO's confidence.
    """

    def __init__(self, log, history=30):
        self.log = log
        self.ready = False
        self.motion_pct = 0.0
        if HAS_CV2:
            self.mog = cv2.createBackgroundSubtractorMOG2(
                history=history, varThreshold=25, detectShadows=False
            )
            self.frames = 0

    def update(self, frame_path):
        """Feed a frame; returns motion percentage of the band (0-100)."""
        if not HAS_CV2 or frame_path is None:
            return 0.0
        try:
            img = cv2.imread(str(frame_path), cv2.IMREAD_GRAYSCALE)
            if img is None:
                return 0.0
            h, w = img.shape
            band = img[int(h * 0.40):int(h * 0.85), :]  # wide band: bodies move
            band = cv2.GaussianBlur(band, (5, 5), 0)
            fg = self.mog.apply(band)
            self.frames += 1
            if self.frames < 5:  # let the background model settle
                return 0.0
            self.ready = True
            self.motion_pct = round(
                100.0 * np.count_nonzero(fg > 0) / fg.size, 1
            )
            return self.motion_pct
        except cv2.error:
            return 0.0


class WallOrientation:
    """Dominant line orientation via probabilistic Hough transform.

    Walls and tile seams produce strong straight lines. When the robot is
    inside a parallel-wall corridor, turning ALONG the dominant line
    direction faces the opening instead of the wall.
    """

    def __init__(self, log):
        self.log = log
        self.dominant_angle_deg = None

    def update(self, frame_path):
        """Returns the dominant line angle in degrees (0 = horizontal),
        or None when no coherent structure is visible."""
        if not HAS_CV2 or frame_path is None:
            return None
        try:
            img = cv2.imread(str(frame_path), cv2.IMREAD_GRAYSCALE)
            if img is None:
                return None
            h, w = img.shape
            band = img[int(h * 0.55):int(h * 0.80), int(w * 0.15):int(w * 0.85)]
            edges = cv2.Canny(band, 50, 150)
            lines = cv2.HoughLinesP(
                edges, 1, math.pi / 180, threshold=30,
                minLineLength=int(band.shape[1] * 0.25), maxLineGap=10,
            )
            if lines is None or len(lines) < 3:
                self.dominant_angle_deg = None
                return None
            angles = []
            for line in lines:
                x1, y1, x2, y2 = line.reshape(-1)[:4]
                ang = math.degrees(math.atan2(float(y2) - float(y1), float(x2) - float(x1)))
                # Fold to 0-90: a line at 10 deg and one at 170 deg are the
                # same orientation.
                ang = ang % 180.0
                if ang > 90.0:
                    ang -= 180.0
                angles.append(abs(ang))
            # Dominant orientation: circular mean of the folded angles.
            self.dominant_angle_deg = round(
                sum(angles) / len(angles), 1
            )
            return self.dominant_angle_deg
        except cv2.error:
            return None


# ---------------------------------------------------------------------------
# BOBBY'S PHYSICAL DIMENSIONS (measured 2026-12-23).
# L: rear to front chassis tip = 24 cm. W: outermost left wheel to outermost
# right wheel = 17 cm. H: floor to the top of the ESP32 camera bracket = 14 cm.
# These drive the map footprint, gap drivability, and clearance margins.
# ---------------------------------------------------------------------------
ROBOT_LENGTH_CM = 24.0
ROBOT_WIDTH_CM = 17.0
ROBOT_HEIGHT_CM = 14.0

# Minimum gap width (fraction of band width) worth steering into. The band
# spans ~70% of the frame width; a drivable gap must fit the robot's 17 cm
# wheel span with margin. Narrower gaps are tile seams or shadow edges.
GAP_MIN_WIDTH_FRAC = 0.12
# A full-width blockage is a wall: no gap exists, so the only escape is a
# turn. Below this fraction of blocked columns, a gap dominates the view.
GAP_WALL_FRAC = 0.85
# Time-to-contact braking: optical-flow divergence in the lower band. When
# the floor texture expands fast (approaching something) AND a distance
# sensor confirms something close, brake instead of cruising into it. The
# divergence is in px/frame; 6 px/frame is a fast approach at this scale.
TTC_DIVERGENCE_BRAKE = 6.0
# Only brake on divergence when the front is already this close (cm). Far
# away, high divergence is just acceleration, not danger.
TTC_BRAKE_RANGE_CM = 120
# Gap-steer cooldown: one gap-steer per window. A gap-steer needs ~2s to
# take effect (turn + drive + re-perceive); steering again immediately
# re-reads the same pre-steer frame and thrashes (measured 1150 run: 163
# gap-steers vs 209 forwards dominated the action mix).
GAP_STEER_COOLDOWN_SEC = 6.0


class GapFinder:
    """Contour-based gap finding in the floor band.

    Answers the question the distance transform cannot: is the blockage a
    WALL (full-width, turn away) or a PARTIAL obstacle with a drivable gap
    (steer into the gap)? The corner-trap failure mode is exactly this
    confusion — the robot sees 'blocked' and turns blindly when a gap was
    open the whole time.

    Method: build the obstacle mask (backprojection when the histogram
    discriminates, Otsu-inverse otherwise — same fallback as
    measure_floor_band), find contours, and measure the LARGEST
    obstacle-free column span. A wide clear span on one side means a
    drivable gap; a full-width obstacle means a wall.
    """

    def __init__(self, log):
        self.log = log

    def analyze(self, frame_path, floor_hist=None):
        """Returns (kind, detail) where kind is 'gap' or 'wall' or None.

        'gap': (side, width_frac) — side is 'L' or 'R' (which half the gap
        center sits in), width_frac the gap's width as a fraction of the
        band. 'wall': (None, blocked_frac). None: frame unusable.
        """
        if not HAS_CV2 or frame_path is None:
            return None
        try:
            img = cv2.imread(str(frame_path), cv2.IMREAD_GRAYSCALE)
            if img is None:
                return None
            h, w = img.shape
            y0, y1 = int(h * 0.55), int(h * 0.80)
            x0, x1 = int(w * 0.15), int(w * 0.85)
            band = img[y0:y1, x0:x1]
            if band.size == 0:
                return None

            # Obstacle mask: True where an obstacle is (not floor).
            mask = None
            if floor_hist is not None and floor_hist.ready and floor_hist.discriminates:
                bgr = cv2.imread(str(frame_path))
                if bgr is not None:
                    band_bgr = np.clip(
                        bgr[y0:y1, x0:x1], 0, 255
                    ).astype(np.uint8)
                    backproj = floor_hist.backproject(bgr_bgr)
                    if backproj is not None:
                        mask = (backproj < BACKPROJ_FLOOR_THRESHOLD).astype(np.uint8)
            if mask is None:
                _, otsu = cv2.threshold(
                    band, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU
                )
                mask = (otsu > 0).astype(np.uint8)

            # Column occupancy: a column is blocked when a substantial
            # fraction of its pixels are obstacle. Sparse noise in a clear
            # column must not read as a wall.
            col_blocked_frac = mask.mean(axis=0)
            blocked_cols = col_blocked_frac > 0.35
            blocked_frac = float(blocked_cols.mean())

            if blocked_frac >= GAP_WALL_FRAC:
                return ("wall", (None, blocked_frac))

            # Find the largest contiguous run of clear columns = the gap.
            best_len = best_start = 0
            run_len = run_start = 0
            for i, b in enumerate(blocked_cols):
                if not b:
                    if run_len == 0:
                        run_start = i
                    run_len += 1
                    if run_len > best_len:
                        best_len, best_start = run_len, run_start
                else:
                    run_len = 0
            width_frac = best_len / len(blocked_cols)
            if width_frac < GAP_MIN_WIDTH_FRAC:
                return None  # no drivable gap; not a wall either
            center = (best_start + best_len / 2.0) / len(blocked_cols)
            side = "L" if center < 0.5 else "R"
            # Estimated physical width: the bird's-eye band spans ~80 cm
            # (FloorMapper calibration), so width_frac * 80 cm is the gap's
            # approximate real width. The robot needs its 17 cm wheel span
            # plus margin to actually pass.
            est_cm = round(width_frac * 80.0)
            drivable = est_cm >= ROBOT_WIDTH_CM * 1.4
            return ("gap", (side, width_frac, est_cm, drivable))
        except cv2.error:
            return None


# CAMShift tracking: after greeting a subject, track it for a few frames so
# the robot keeps its gaze (and awareness) on the person/pet as they move.
# The track window is the YOLO box; the histogram is the box's HSV content.
CAMSHIFT_TRACK_FRAMES = 3

# Occupancy grid: cells per meter. 10 cm resolution balances detail against
# noise — the ultrasonic beam is ~2 cm wide but odometry drift is ~10-20%,
# so finer cells would just record the drift, not the room.
MAP_CELL_PER_M = 10.0
# Map half-extent in meters (the grid covers -MAP_RANGE_M..+MAP_RANGE_M on
# each axis). 4 m each way covers a room; the grid is sparse (a dict), so
# the size costs nothing until cells are actually observed.
MAP_RANGE_M = 4.0
# A cell is considered occupied when at least this many rays end in it.
MAP_OCC_HITS = 2
# Homing: stop turning when within this many degrees of the home bearing.
HOME_TURN_TOLERANCE_DEG = 15.0
# Homing: after driving the estimated distance, verify arrival by matching
# the current view against the home view with SIFT. This many inliers
# (geometrically verified matches) counts as "this is home".
HOME_SIFT_INLIERS = 15


# Coverage bias: world sectors (1 m cells) visited by the robot. When the
# ladder picks a turn direction, prefer the side whose sector is less
# visited — systematic coverage instead of re-covering the same ground
# (measured 1500-gemma: constant PLACE-revisited lines, the robot orbited
# familiar ground while unmapped room stayed unmapped).
COVERAGE_CELL_M = 1.0


class CoverageTracker:
    """Visited-sector grid over the world, from the occupancy-map pose.

    The pose is dead-reckoned (drifts), so sectors are coarse (1 m) and
    the bias is SOFT: it only breaks ties and picks turn directions, it
    never vetoes a safety decision. A drifted sector map still biases
    turns usefully — 'somewhere new' beats 'exactly where I have not
    been'.
    """

    def __init__(self, log):
        self.log = log
        self.visited = {}   # (cell_x, cell_y) -> visit count

    def update(self, occ_map):
        """Record the current pose's sector. Returns the sector key."""
        cx = int(math.floor(occ_map.pose_x / COVERAGE_CELL_M))
        cy = int(math.floor(occ_map.pose_y / COVERAGE_CELL_M))
        key = (cx, cy)
        self.visited[key] = self.visited.get(key, 0) + 1
        return key

    def visits_at(self, x_m, y_m):
        """Visit count of the sector containing a world point."""
        key = (
            int(math.floor(x_m / COVERAGE_CELL_M)),
            int(math.floor(y_m / COVERAGE_CELL_M)),
        )
        return self.visited.get(key, 0)

    def prefer_left(self, occ_map):
        """True when the sector 60cm to the LEFT of the pose is less
        visited than the one 60cm to the RIGHT. Used to bias turn
        decisions; returns None when both are equally (un)visited."""
        rad = math.radians(occ_map.pose_heading)
        # +y is left of heading; sample a point 60cm to each side.
        lx = occ_map.pose_x + math.sin(rad) * 0.6
        ly = occ_map.pose_y + math.cos(rad) * 0.6
        rx = occ_map.pose_x - math.sin(rad) * 0.6
        ry = occ_map.pose_y - math.cos(rad) * 0.6
        lv = self.visits_at(lx, ly)
        rv = self.visits_at(rx, ry)
        if lv == rv:
            return None
        return lv < rv

    def describe(self):
        return f"{len(self.visited)} sectors visited"


class OccupancyMap:
    """Sparse occupancy grid built from odometry pose + sensor rays.

    Pose: the visual odometer gives rotation (deg) and forward distance
    (cm) per frame transition. Integrating those gives a running
    (x, y, heading) estimate — dead-reckoning, so it drifts ~10-20% in a
    cluttered room (no wheel encoders or IMU on this robot).

    Rays: each valid ultrasonic/ToF reading is a ray from the pose along
    the heading: cells along the ray are marked free, the endpoint cell
    is marked occupied. Repeated observations accumulate: a cell needs
    MAP_OCC_HITS endpoint hits to count as a wall, which filters
    single-reading noise (a chair leg brushed once).

    The grid is a dict {(cell_x, cell_y): [free_hits, occ_hits]} — sparse,
    so unexplored space costs nothing.
    """

    def __init__(self, log):
        self.log = log
        self.cells = {}          # (cx, cy) -> [free_count, occ_count]
        self.pose_x = 0.0        # meters, +x = initial facing
        self.pose_y = 0.0        # meters, +y = left of initial facing
        self.pose_heading = 0.0  # degrees, 0 = initial facing, +cw
        self.ray_count = 0

    def _cell(self, x_m, y_m):
        return (int(math.floor(x_m * MAP_CELL_PER_M)),
                int(math.floor(y_m * MAP_CELL_PER_M)))

    def integrate_pose(self, rot_deg, forward_cm):
        """Advance the pose by one frame transition."""
        # Normalize heading to -180..180
        self.pose_heading = (self.pose_heading + rot_deg + 180.0) % 360.0 - 180.0
        if forward_cm:
            rad = math.radians(self.pose_heading)
            # heading 0 = +x; +y is left, and +heading is clockwise, so
            # the left component is -sin.
            self.pose_x += math.cos(rad) * forward_cm / 100.0
            self.pose_y -= math.sin(rad) * forward_cm / 100.0

    def add_ray(self, distance_cm):
        """Cast a ray along the current heading from the current pose."""
        if distance_cm is None or not (0 <= distance_cm < 255):
            return
        self.ray_count += 1
        rad = math.radians(self.pose_heading)
        dx = math.cos(rad)
        dy = -math.sin(rad)
        dist_m = distance_cm / 100.0
        # Mark free cells along the ray (sampled every half-cell).
        steps = max(1, int(dist_m * MAP_CELL_PER_M * 2))
        for i in range(steps):
            t = dist_m * i / steps
            cx, cy = self._cell(self.pose_x + dx * t, self.pose_y + dy * t)
            c = self.cells.setdefault((cx, cy), [0, 0])
            c[0] += 1
        # Endpoint: occupied.
        cx, cy = self._cell(self.pose_x + dx * dist_m, self.pose_y + dy * dist_m)
        c = self.cells.setdefault((cx, cy), [0, 0])
        c[1] += 1

    def save_png(self, path):
        """Render the grid to a PNG: black=wall, white=free, gray=unknown,
        red rectangle=robot footprint (24x17 cm), green dot=home."""
        if not HAS_CV2:
            return False
        try:
            extent = int(MAP_RANGE_M * MAP_CELL_PER_M)
            size = extent * 2 + 1
            img = np.full((size, size, 3), 128, dtype=np.uint8)  # unknown
            for (cx, cy), (free, occ) in self.cells.items():
                if abs(cx) > extent or abs(cy) > extent:
                    continue
                # Image row = -cy (y grows left in world, down in image).
                row = extent - cy
                col = extent + cx
                if occ >= MAP_OCC_HITS:
                    img[row, col] = (0, 0, 0)        # wall
                elif free > 0:
                    img[row, col] = (255, 255, 255)  # free
            # Home (green) at the origin cell.
            img[extent, extent] = (0, 255, 0)
            # Scale up for visibility, THEN draw the robot footprint at the
            # upscaled resolution so it is a visible oriented rectangle.
            scale = 8
            img = cv2.resize(img, (size * scale, size * scale),
                             interpolation=cv2.INTER_NEAREST)
            # Footprint: the physical chassis (24x17 cm) centered on the
            # pose, oriented along the heading. Robot frame: +dx = forward,
            # +dy = left. World: +x = forward-at-start, +y = left, heading
            # +cw. Image: col = +x, row = -y.
            px_per_m = MAP_CELL_PER_M * scale
            half_l = ROBOT_LENGTH_CM / 100.0 * px_per_m / 2.0
            half_w = ROBOT_WIDTH_CM / 100.0 * px_per_m / 2.0
            rad = math.radians(self.pose_heading)
            center_col = (extent + self.pose_x * MAP_CELL_PER_M + 0.5) * scale
            center_row = (extent - self.pose_y * MAP_CELL_PER_M + 0.5) * scale
            corners = []
            for dx, dy in ((half_l, half_w), (half_l, -half_w),
                           (-half_l, -half_w), (-half_l, half_w)):
                wx = dx * math.cos(rad) + dy * math.sin(rad)
                wy = -dx * math.sin(rad) + dy * math.cos(rad)
                corners.append((int(center_col + wx), int(center_row - wy)))
            cv2.polylines(
                img, [np.array(corners, dtype=np.int32)], True, (0, 0, 255), 1
            )
            cv2.circle(img, (int(center_col), int(center_row)), 2,
                       (0, 0, 255), -1)
            cv2.imwrite(str(path), img)
            return True
        except cv2.error:
            return False

    def describe(self):
        """One-line pose summary for logs and the LLM."""
        return (
            f"pose x={self.pose_x:+.2f}m y={self.pose_y:+.2f}m "
            f"heading={self.pose_heading:+.0f}deg rays={self.ray_count}"
        )


class HomeNavigator:
    """Return-to-start using dead-reckoning + SIFT verification.

    The pose estimate drifts, so homing gets the robot NEAR home; the
    final confirmation is visual — SIFT place recognition against the
    frame captured at the start position. The LLM verifies the plan
    before execution (same pattern as the strategy advisor).
    """

    def __init__(self, log, advisor=None):
        self.log = log
        self.advisor = advisor
        self.home_frame = None      # path to the startup frame
        self.home_captured = False

    def capture_home(self, frame_path):
        """Record the home view (called right before the first move)."""
        if frame_path is None or not Path(frame_path).exists():
            return False
        self.home_frame = str(frame_path)
        self.home_captured = True
        return True

    def plan(self, occ_map):
        """Compute the return plan from the current pose. Returns dict."""
        # Bearing to home: atan2(-y, x) because +y is left of start.
        bearing = math.degrees(math.atan2(-occ_map.pose_y, occ_map.pose_x))
        # Turn needed: bearing relative to current heading.
        turn = (bearing - occ_map.pose_heading + 540.0) % 360.0 - 180.0
        dist = math.hypot(occ_map.pose_x, occ_map.pose_y)
        return {
            "bearing_deg": round(bearing, 1),
            "turn_deg": round(turn, 1),
            "distance_m": round(dist, 2),
        }

    def verify_home(self, current_frame):
        """SIFT-match the current view against the home view."""
        if not HAS_CV2 or not self.home_captured or current_frame is None:
            return False, 0
        try:
            cur = cv2.imread(str(current_frame), cv2.IMREAD_GRAYSCALE)
            home = cv2.imread(self.home_frame, cv2.IMREAD_GRAYSCALE)
            if cur is None or home is None:
                return False, 0
            sift = cv2.SIFT_create(nfeatures=150)
            kp1, des1 = sift.detectAndCompute(home, None)
            kp2, des2 = sift.detectAndCompute(cur, None)
            if des1 is None or des2 is None or len(des1) < 10 or len(des2) < 10:
                return False, 0
            bf = cv2.BFMatcher()
            matches = bf.knnMatch(des1, des2, k=2)
            good = [m for m, n in matches if m.distance < 0.75 * n.distance]
            if len(good) < 10:
                return False, len(good)
            src = np.float32([kp1[m.queryIdx].pt for m in good])
            dst = np.float32([kp2[m.trainIdx].pt for m in good])
            _M, mask = cv2.findHomography(src, dst, cv2.RANSAC, 5.0)
            inliers = int(mask.sum()) if mask is not None else 0
            return inliers >= HOME_SIFT_INLIERS, inliers
        except cv2.error:
            return False, 0


# Vision advisor: a local VLM periodically DESCRIBES the current camera
# frame. The scripted OpenCV layer measures; this adds semantic context
# the measurements cannot produce ("a person is sitting ahead" vs "a dark
# blob 40cm away"). Runs on the /api/generate endpoint with the image
# inline — the chat template of qwen3-vl in Ollama 0.40.x never exits
# thinking mode and returns empty content (measured 2026-12-23); generate
# with an inline image works. num_gpu=0 forces CPU: the iGPU Vulkan
# driver crashes (ErrorDeviceLost) on the vision encoder, while the CPU
# path is stable at 13-130 s/frame (fast once the model is warm).
SCENE_ANALYZE_INTERVAL_SEC = 45.0


class SceneAnalyzer:
    """Periodic VLM scene description from the live camera frame.

    The description is logged and fed to the strategy advisor's summary,
    so the text LLM's strategy decisions gain visual context. Slow by
    design (~50 s/frame on the iGPU): it runs between decisions, never
    blocks the reflex loop, and its result is advisory only.
    """

    def __init__(self, model, log, interval_sec=SCENE_ANALYZE_INTERVAL_SEC):
        self.model = model
        self.log = log
        self.interval = interval_sec
        self.last_analyze = 0.0
        self.available = False
        self.last_description = ""
        # Background analysis: the VLM takes ~20-160 s per frame on CPU.
        # Calling it inline stalls the explorer's decision loop (measured
        # 1430-demo2: 3 decision cycles in 10 min with inline calls vs 14
        # without). The request runs in a daemon thread; the loop polls
        # the result and never blocks.
        self._thread = None
        self._pending_path = None
        self._result = None
        try:
            import requests as _r

            _r.get("http://localhost:11434/api/version", timeout=3)
            self.available = True
        except Exception:
            pass

    def _analyze_async(self, frame_path, prompt):
        """Run the VLM request off-thread; store the result."""
        try:
            import base64 as _b64

            import requests as _r

            with open(frame_path, "rb") as f:
                img_b64 = _b64.b64encode(f.read()).decode()
            r = _r.post(
                "http://localhost:11434/api/generate",
                json={
                    "model": self.model,
                    "prompt": prompt,
                    "images": [img_b64],
                    "stream": False,
                    "think": False,
                    # CPU-forced: the iGPU Vulkan driver crashes on the
                    # vision encoder (ErrorDeviceLost); CPU is stable.
                    "options": {
                        "temperature": 0.2,
                        "num_predict": 400,
                        "num_gpu": 0,
                    },
                },
                timeout=240,
            )
            r.raise_for_status()
            text = r.json().get("response", "").strip()
            if text and len(text) < 400:
                self.last_description = text
                self._result = text
        except Exception:
            pass
        finally:
            self._thread = None

    def maybe_analyze(self, frame_path, now):
        """Start a background analysis when the interval has elapsed, and
        return the freshest completed description (or None).

        The frame is COPIED to a stable path first: the caller deletes or
        renames the live frame after the cycle, which would break an
        in-flight request reading it.
        """
        if not self.available or frame_path is None:
            return None
        # Collect any finished background result: exactly once, and only
        # if this round's analysis actually produced one (a failed round
        # must NOT re-serve the previous round's stale description).
        result = None
        if self._thread is None and self._pending_path is not None:
            result = self._result
            self._result = None
            self._pending_path = None
        # Start a new analysis when idle and the interval has elapsed.
        if self._thread is None and now - self.last_analyze >= self.interval:
            import shutil as _shutil

            frame_path = Path(frame_path)
            stable = frame_path.parent / "tmp-vision.jpg"
            try:
                _shutil.copyfile(frame_path, stable)
            except OSError:
                return result
            self.last_analyze = now
            self._pending_path = stable
            import threading as _threading

            self._thread = _threading.Thread(
                target=self._analyze_async,
                args=(stable, "What do you see in this image? "
                              "Answer in one short sentence."),
                daemon=True,
            )
            self._thread.start()
        return result

    def analyze_map(self, map_path, pose_summary):
        """Ask the VLM to read the rendered occupancy map.

        The map legend: black=wall, white=free floor, gray=unexplored,
        red rectangle=robot footprint (oriented along heading), green=home.
        Returns a one-sentence spatial assessment, or None on failure.

        PROMPT CALIBRATION (measured 2026-12-23): a long legend-heavy
        prompt sends the model into an unterminated thinking loop
        (done_reason=length, empty content). The compact legend phrasing
        answers directly in ~18 s with correct spatial readings ("the
        robot is to the right of home").
        """
        if not self.available or map_path is None:
            return None
        try:
            import base64 as _b64

            import requests as _r

            with open(map_path, "rb") as f:
                img_b64 = _b64.b64encode(f.read()).decode()
            r = _r.post(
                "http://localhost:11434/api/generate",
                json={
                    "model": self.model,
                    "prompt": (
                        "Robot map: red=robot, green=home, black=wall, "
                        "white=free. Where is the robot relative to home? "
                        "One sentence."
                    ),
                    "images": [img_b64],
                    "stream": False,
                    "think": False,
                    "options": {
                        "temperature": 0.2,
                        "num_predict": 400,
                        "num_gpu": 0,
                    },
                },
                timeout=240,
            )
            r.raise_for_status()
            text = r.json().get("response", "").strip()
            if text and len(text) < 400:
                return text
        except Exception:
            pass
        return None


class SubjectTracker:
    """CAMShift tracking of a greeted person/pet.

    YOLO detects the subject once; CAMShift then follows it cheaply
    (~1 ms/frame) without re-running the 30 ms detector every cycle. The
    track is dropped after a few frames (the greeting cooldown handles
    re-detection) or when the frame is unusable.
    """

    def __init__(self, log):
        self.log = log
        self.track_window = None
        self.hist = None
        self.frames_tracked = 0

    def start(self, frame_path, box):
        """Seed the track from a detection box (x1,y1,x2,y2)."""
        if not HAS_CV2:
            return False
        try:
            img = cv2.imread(str(frame_path))
            if img is None:
                return False
            x1, y1, x2, y2 = box
            h_img, w_img = img.shape[:2]
            x1, y1 = max(0, x1), max(0, y1)
            x2, y2 = min(w_img, x2), min(h_img, y2)
            if x2 - x1 < 8 or y2 - y1 < 8:
                return False
            roi = img[y1:y2, x1:x2]
            hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
            mask = cv2.inRange(hsv, np.array((0, 30, 30)), np.array((180, 255, 255)))
            self.hist = cv2.calcHist([hsv], [0], mask, [16], [0, 180])
            cv2.normalize(self.hist, self.hist, 0, 255, cv2.NORM_MINMAX)
            self.track_window = (x1, y1, x2 - x1, y2 - y1)
            self.frames_tracked = 0
            return True
        except cv2.error:
            return False

    def update(self, frame_path):
        """Advance the track; returns the new center (cx, cy) or None."""
        if not HAS_CV2 or self.track_window is None or self.hist is None:
            return None
        try:
            img = cv2.imread(str(frame_path))
            if img is None:
                return None
            hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
            backproj = cv2.calcBackProject([hsv], [0], self.hist, [0, 180], 1)
            _ret, self.track_window = cv2.CamShift(
                backproj,
                self.track_window,
                (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 10, 1),
            )
            self.frames_tracked += 1
            if self.frames_tracked > CAMSHIFT_TRACK_FRAMES:
                self.track_window = None
                return None
            x, y, w, h = self.track_window
            return (x + w / 2.0, y + h / 2.0)
        except cv2.error:
            self.track_window = None
            return None


class SiftPlaceRecognizer:
    """SIFT-based place recognition with geometric verification.

    Upgrades the ORB recognizer: SIFT features survive lighting changes
    (the LED level shifts between sessions) and rotation, and
    findHomography rejects false matches geometrically — a match only
    counts when the transforms between the two views is a plausible
    camera motion. This catches re-entries the ORB version missed.

    The visit count per place feeds the LLM summary: 'this is the 3rd
    visit to this spot' is strong evidence for a leave-area decision.
    """

    def __init__(self, log):
        self.log = log
        self.history = []       # [(kp, des, timestamp)]
        self.visit_counts = []  # parallel: how many times each place seen
        # Loop closure: pose recorded when each place was FIRST seen, in
        # lockstep with history. On a revisit the stored pose re-anchors
        # the drifting dead-reckoned estimate.
        self.poses = []
        self.last_matched_pose = None
        if HAS_CV2:
            self.sift = cv2.SIFT_create(nfeatures=150)
            self.bf = cv2.BFMatcher()

    def seen_before(self, frame_path, pose=None):
        """Returns (place_id or None, match_count)."""
        if not HAS_CV2 or frame_path is None:
            return None, 0
        try:
            img = cv2.imread(str(frame_path), cv2.IMREAD_GRAYSCALE)
            if img is None:
                return None, 0
            kp, des = self.sift.detectAndCompute(img, None)
            if des is None or len(des) < 15:
                return None, 0

            best_place = None
            best_inliers = 0
            # Compare against history entries at least 3 back (recent
            # frames naturally match; we want RE-entries).
            SKIP_RECENT = 3
            comparable = list(enumerate(self.history))
            if len(comparable) > SKIP_RECENT:
                comparable = comparable[:-SKIP_RECENT]
            for idx, (old_kp, old_des, _t) in comparable:
                matches = self.bf.knnMatch(des, old_des, k=2)
                # Lowe's ratio test.
                good = [m for m, n in matches if m.distance < 0.75 * n.distance]
                if len(good) < 10:
                    continue
                src = np.float32([kp[m.queryIdx].pt for m in good])
                dst = np.float32([old_kp[m.trainIdx].pt for m in good])
                _M, mask = cv2.findHomography(src, dst, cv2.RANSAC, 5.0)
                if mask is None:
                    continue
                inliers = int(mask.sum())
                if inliers > best_inliers:
                    best_inliers = inliers
                    best_place = idx

            matched_place = None
            self.last_matched_pose = None
            if best_place is not None and best_inliers >= 12:
                self.visit_counts[best_place] += 1
                matched_place = best_place
                if best_place < len(self.poses):
                    self.last_matched_pose = self.poses[best_place]

            self.history.append((kp, des, time.monotonic()))
            self.visit_counts.append(1)
            self.poses.append(pose)
            if len(self.history) > 12:
                self.history.pop(0)
                self.visit_counts.pop(0)
                self.poses.pop(0)
            return matched_place, best_inliers
        except cv2.error:
            return None, 0

    def visits_to_current(self):
        """Visit count of the most recent place (1 = first visit)."""
        return self.visit_counts[-1] if self.visit_counts else 1


class FloorMapper:
    """Perspective bird's-eye floor map.

    The camera looks at the floor at an angle, so the band's pixel
    coordinates are not metric. A warpPerspective to bird's-eye makes
    obstacle positions physical: 'obstacle 40cm ahead, 25cm left'. The
    clearance field then reads in centimeters, and the LLM summary can
    describe the situation in real units.

    Calibration: the four band corners are mapped to a rectangle using
    the measured camera geometry (VGA frame, band at y 55-80%, servo 42
    looking ~30-80cm out). The scale is approximate but consistent —
    good enough for relative decisions.
    """

    # Band geometry in the source frame (fractions of the frame).
    BAND_Y0, BAND_Y1 = 0.55, 0.80
    BAND_X0, BAND_X1 = 0.15, 0.85
    # Bird's-eye output size (pixels); ~0.5 cm per pixel.
    OUT_W, OUT_H = 160, 96

    def __init__(self, log):
        self.log = log
        self.last_obstacle = None   # (ahead_cm, offset_cm)

    def analyze(self, frame_path, floor_hist=None):
        """Warp the band to bird's-eye and find the largest obstacle.

        Returns (ahead_cm, offset_cm, clearance_left_cm, clearance_right_cm)
        or None when the frame is unusable. offset is +right/-left.
        """
        if not HAS_CV2 or frame_path is None:
            return None
        try:
            img = cv2.imread(str(frame_path), cv2.IMREAD_GRAYSCALE)
            if img is None:
                return None
            h, w = img.shape
            y0, y1 = int(h * self.BAND_Y0), int(h * self.BAND_Y1)
            x0, x1 = int(w * self.BAND_X0), int(w * self.BAND_X1)

            # Source quad: the band trapezoid (perspective makes the far
            # edge appear narrower... actually the near edge is wider in
            # the image because it is closer to the camera).
            src = np.float32([
                [x0, y1], [x1, y1],              # near edge (bottom, wide)
                [x0 + (x1 - x0) * 0.12, y0],     # far edge (top, narrower)
                [x1 - (x1 - x0) * 0.12, y0],
            ])
            dst = np.float32([
                [0, self.OUT_H - 1], [self.OUT_W - 1, self.OUT_H - 1],
                [0, 0], [self.OUT_W - 1, 0],
            ])
            M = cv2.getPerspectiveTransform(src, dst)
            warped = cv2.warpPerspective(img, M, (self.OUT_W, self.OUT_H))

            # Obstacle mask in bird's-eye: Otsu-inverse (same fallback
            # philosophy as the band features).
            _, mask = cv2.threshold(
                warped, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU
            )
            # Clean speckle.
            mask = cv2.morphologyEx(
                mask, cv2.MORPH_OPEN,
                cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5)),
            )
            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )
            if not contours:
                self.last_obstacle = None
                return None
            biggest = max(contours, key=cv2.contourArea)
            if cv2.contourArea(biggest) < self.OUT_W * self.OUT_H * 0.02:
                self.last_obstacle = None
                return None

            bx, by, bw, bh = cv2.boundingRect(biggest)
            # ~0.5 cm per pixel in the bird's-eye frame; the band covers
            # roughly 30-80cm ahead, so OUT_H rows ~ 50cm.
            cm_per_px = 50.0 / self.OUT_H
            ahead_cm = (self.OUT_H - (by + bh)) * cm_per_px + 30.0
            center_x = bx + bw / 2.0
            offset_cm = (center_x - self.OUT_W / 2.0) * cm_per_px

            # Clearance on each side of the obstacle: nearest mask pixel
            # to the left/right of the obstacle row band.
            row_band = mask[max(0, by - 5):by + bh + 5, :]
            left_clear = 0.0
            right_clear = 0.0
            mid_row = row_band.shape[0] // 2
            row = row_band[mid_row] if row_band.shape[0] > 0 else mask[by]
            for x in range(int(center_x) - 1, -1, -1):
                if row[x] > 0:
                    break
                left_clear += cm_per_px
            for x in range(int(center_x) + 1, self.OUT_W):
                if row[x] > 0:
                    break
                right_clear += cm_per_px

            self.last_obstacle = (ahead_cm, offset_cm)
            return (ahead_cm, offset_cm, left_clear, right_clear)
        except cv2.error:
            return None


# ---------------------------------------------------------------------------
# LLM BEHAVIOR ADVISOR
#
# The two-speed architecture: the scripted layer keeps realtime reflexes
# (2s/cycle, all collision safety), while the local LLM picks the STRATEGY
# every ~20s. Strategy changes need judgment, not latency — so a 1.5B model
# on an old CPU (17-55s per decision) is fast enough to steer behavior
# continuously, not just intervene when stuck.
#
# The advisor sees the same semantic scene summary the intervention agent
# uses (obstacle position, wall direction, motion, revisits) plus the run's
# recent counters, and answers with ONE strategy tag from a fixed set. The
# decision ladder's parameters shift accordingly:
#
#   explore      - balanced defaults (the baseline)
#   cautious     - wider avoid threshold, shorter bursts, no tight cruise
#   aggressive   - lower avoid threshold, longer bursts, cruise more
#   leave_area   - prefer open headings, longer drive-outs
#   wait         - hold position (person/pet in the way)
#
# The LLM NEVER issues motor commands. It only shifts parameters; the
# scripted reflexes stay fully in control of every wheel movement.
# ---------------------------------------------------------------------------
STRATEGY_PROMPT = """Robot strategy check. The robot's sensors computed the strategy "{proposed}".
Situation: {summary}
Behavior: {stats}

Is "{proposed}" sensible for this situation? Reply YES or NO. If NO, reply with a better word from: explore, cautious, aggressive, leave_area, wait."""


class StrategyAdvisor:
    """Periodically consults the local LLM about the computed strategy.

    MEASURED (2026-12-22): qwen2.5:1.5b cannot reliably classify a
    multi-condition situation from scratch - it anchors on list position
    and answers near chance. But it CAN verify a computed proposal:
    given "the sensors computed cautious; obstacle 32cm ahead, clearance
    0cm left" it reliably answers YES, and flags genuinely wrong
    proposals.

    So the division of labor is: the scripted layer COMPUTES the
    strategy from the same thresholds it already uses (deterministic,
    instant, correct), and the LLM VETOES or adjusts when the computed
    choice looks wrong given the full context (e.g. the counters say
    explore, but the robot has revisited the same spot 4 times - the
    LLM can override to leave_area).

    The LLM never issues motor commands; it only shifts decision-ladder
    parameters via apply().
    """

    STRATEGIES = ("explore", "cautious", "aggressive", "leave_area", "wait")

    def __init__(self, model, log, interval_sec=20.0):
        self.model = model
        self.log = log
        self.interval = interval_sec
        self.strategy = "explore"
        self.last_ask = 0.0
        self.available = False
        try:
            import requests as _r
            _r.get("http://localhost:11434/api/version", timeout=3)
            self.available = True
        except Exception:
            self.log("strategy advisor: off (ollama unreachable)")

    def compute(self, scene_summary, stats_line):
        """Deterministic strategy from the measured conditions. This is
        the proposal the LLM verifies."""
        # Parse the numbers back out of the summary the caller built.
        import re as _re
        us_m = _re.search(r"us=(\d+)cm", scene_summary)
        tof_m = _re.search(r"tof=(\d+)cm", scene_summary)
        mot_m = _re.search(r"motion (\d+)%", scene_summary)
        rev_m = _re.search(r"revisits=(\d+)", stats_line)
        us = int(us_m.group(1)) if us_m else 255
        tof = int(tof_m.group(1)) if tof_m else 255
        mot = int(mot_m.group(1)) if mot_m else 0
        rev = int(rev_m.group(1)) if rev_m else 1
        front = min(x for x in (us, tof) if 0 <= x < 255) if any(0 <= x < 255 for x in (us, tof)) else 999
        if mot >= 8 and front < 100:
            return "wait"
        if rev > 2:
            return "leave_area"
        if front < 60:
            return "cautious"
        if front > 130:
            return "aggressive"
        return "explore"

    def maybe_advise(self, scene_summary, stats_line):
        """Compute the strategy, then let the LLM confirm or override.
        Returns the current strategy."""
        import time as _t
        now = _t.monotonic()
        if now - self.last_ask < self.interval:
            return self.strategy
        self.last_ask = now
        if not self.available:
            return self.strategy

        proposed = self.compute(scene_summary, stats_line)
        if proposed == self.strategy:
            return self.strategy   # no change to verify

        try:
            import requests as _r
            prompt = STRATEGY_PROMPT.format(
                proposed=proposed, summary=scene_summary, stats=stats_line
            )
            if self.model.startswith("qwen3"):
                prompt += "\n/no_think"
            r = _r.post(
                "http://localhost:11434/api/generate",
                json={
                    "model": self.model,
                    "prompt": prompt,
                    "stream": False,
                    "keep_alive": -1,
                    "think": False,
                    "format": {
                        "type": "string",
                        "enum": ["yes", *self.STRATEGIES],
                    },
                    "options": {"temperature": 0.2, "num_predict": 16},
                },
                timeout=90,
            )
            answer = r.json().get("response", "").strip().strip('"').lower()
            if answer.startswith("yes"):
                self.log(f"  STRATEGY: {self.strategy} -> {proposed} (llm confirmed)")
                self.strategy = proposed
            else:
                # The LLM disagreed; accept its alternative if valid.
                for s in self.STRATEGIES:
                    if s in answer:
                        self.log(f"  STRATEGY: {self.strategy} -> {s} (llm override of {proposed})")
                        self.strategy = s
                        break
                else:
                    # Unusable answer: trust the deterministic computation.
                    self.log(f"  STRATEGY: {self.strategy} -> {proposed} (llm unclear, computed)")
                    self.strategy = proposed
        except Exception:
            # LLM unreachable: fall back to the computed strategy.
            self.log(f"  STRATEGY: {self.strategy} -> {proposed} (llm offline, computed)")
            self.strategy = proposed
        return self.strategy

    def apply(self, args, conservative=False):
        """Shift the decision-ladder parameters for the current strategy.
        Mutates args in place; the ladder reads them every cycle."""
        if conservative and self.strategy == "aggressive":
            self.strategy = "cautious"
            self.log("  STRATEGY: aggressive rejected (conservative run)")
        if self.strategy == "cautious":
            args.ultrasonic_floor_cm = max(args.ultrasonic_floor_cm, 70)
            args.slow_approach_cm = max(args.slow_approach_cm, 110)
            args.burst_ms = min(args.burst_ms, 120)
        elif self.strategy == "aggressive":
            args.ultrasonic_floor_cm = min(args.ultrasonic_floor_cm, 50)
            args.slow_approach_cm = min(args.slow_approach_cm, 80)
            args.burst_ms = max(args.burst_ms, 250)
        elif self.strategy == "leave_area":
            # Longer drive-outs; the leave-area bias handles the rest.
            args.burst_ms = max(args.burst_ms, 200)
        # explore/wait: keep the caller's baseline.

#
# Backprojection answers a question the luma statistics cannot: WHICH pixels
# are floor, not just whether the band averages look odd. A dark shadow and a
# black chair leg have identical luma; in hue+value they are nothing alike.
#
# MEASURED on this room (2026-12-21): hue and saturation overlap heavily
# between clear floor and obstacles (hue 72-91, sat 71-120 across both
# classes) — the floor and the furniture are colour-similar. Value separates
# them far better, so the histogram is 3D over hue/sat/value rather than the
# conventional 2D hue/sat.
#
# The histogram is learned online from frames the classifier already judged
# "clear", so it adapts to the actual floor under the actual lighting — the
# same philosophy as the centroid model.
# ---------------------------------------------------------------------------
FLOOR_HIST_BINS = (18, 12, 16)  # hue, saturation, value
FLOOR_HIST_RANGES = [0, 180, 0, 256, 0, 256]
# Histogram smoothing: spreads each sample over neighbouring bins so a
# slightly-different shade still counts as floor. Without this the histogram
# is too sharp and everything reads as non-floor.
FLOOR_HIST_SMOOTH = 3
# Backprojection threshold: pixels below this are "not floor". Measured on
# this room (2026-12-21): clear frames backproject at 10-60 with the smoothed
# 3D histogram, so 40 was far too strict and read most of the floor as
# non-floor. 8 keeps genuine floor while still flagging the dark obstacle
# silhouettes, which backproject near 0.
BACKPROJ_FLOOR_THRESHOLD = 8
# Minimum contour area (as a fraction of the band) to count as an obstacle.
MIN_OBSTACLE_AREA_FRAC = 0.02


class FloorHistogram:
    """Running HSV histogram of what the floor looks like.

    Built from clear frames via an exponential moving average, so it tracks
    lighting changes without being reset by them. Falls back gracefully:
    until the first clear frame is seen, backprojection is skipped and the
    features are absent from the band dict (the classifier ignores absent
    features, same as brightness in pre-2026-11-14 models).
    """

    def __init__(self):
        self.hist = None
        self.samples = 0
        # Backprojection medians of the training frames, used to decide
        # whether this room's floor is colour-separable at all.
        self._train_medians = []

    def update(self, band_bgr):
        """Fold a known-clear band into the histogram."""
        hsv = cv2.cvtColor(band_bgr, cv2.COLOR_BGR2HSV)
        h = cv2.calcHist([hsv], [0, 1, 2], None, list(FLOOR_HIST_BINS),
                         FLOOR_HIST_RANGES)
        # Smooth so near-shades count: a floor pixel under slightly different
        # lighting lands in an adjacent bin, not a zero bin. filter2D cannot
        # handle the 3D histogram, so this is a separable box blur along each
        # axis with edge replication.
        k = FLOOR_HIST_SMOOTH
        if k > 1:
            for axis in range(3):
                h = np.apply_along_axis(
                    lambda v: np.convolve(
                        np.pad(v, k // 2, mode="edge"),
                        np.ones(k) / k, mode="valid",
                    ),
                    axis, h,
                )
        cv2.normalize(h, h)
        if self.hist is None:
            self.hist = h
        else:
            alpha = 0.25
            self.hist = (1 - alpha) * self.hist + alpha * h
        self.samples += 1
        # Record how well this training frame backprojects against the
        # updated histogram. If clear frames themselves backproject near
        # zero, the room has no colour contrast and the features would be
        # noise — the discriminates property reports that.
        bp = self.backproject(band_bgr)
        if bp is not None:
            self._train_medians.append(float(np.median(bp)))

    @property
    def discriminates(self):
        """True when backprojection usefully separates floor from non-floor.

        On a colour-contrast floor, clear frames backproject high (they ARE
        the histogram). Measured on this room the median was 0 even on the
        training frames, meaning the floor and obstacles share an HSV
        signature and the features would be pure noise. The threshold of 20
        requires a meaningful response before the features are reported.
        """
        if len(self._train_medians) < 3:
            return False
        return float(np.median(self._train_medians)) >= 20

    @property
    def ready(self):
        return self.hist is not None and self.samples >= 3

    def backproject(self, band_bgr):
        """Return the backprojection: bright = floor, dark = not-floor."""
        if not self.ready:
            return None
        hsv = cv2.cvtColor(band_bgr, cv2.COLOR_BGR2HSV)
        return cv2.calcBackProject([hsv], [0, 1, 2], self.hist,
                                    FLOOR_HIST_RANGES, 1)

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

# Minimum normalized centroid separation for a trustworthy camera veto.
# Below this the clusters have converged and the nearest-centroid vote is
# noise (measured 0942 session-2: converged model vetoed with 50 cm open
# ahead and trapped the robot in a corner-orbit). ~1 sigma on one feature.
MIN_SEPARATION = 1.0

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


def measure_floor_band(path, floor_hist=None):
    """Measure the floor band of a captured frame.

    Geometry: y 55-80% of the frame, middle 70% horizontally. The bottom ~20%
    is Bobby's own reflective black chassis, which is smooth and would be
    misread as an obstacle, so the window stops at 80% height.

    With OpenCV and a learned FloorHistogram, three extra features are
    computed (see the Tier-1 notes above the class):
      nonfloor_pct — backprojection: % of band pixels that are not floor
      obstacle_height_pct — largest non-floor contour's height as % of band
      obstacle_center — that contour's horizontal centre, -1..1 (left..right)

    Returns a dict of features, or None if the image is unreadable.
    """
    try:
        img = Image.open(path).convert("RGB")
    except Exception:
        return None

    a = np.asarray(img, dtype=np.float32)
    h, w = a.shape[0], a.shape[1]

    # Luma via the ITU-R BT.601 weights.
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
    # Lighting-tolerant additions to the same feature vector:
    #
    # canny_pct: Canny edge density over the band, with Otsu-derived bounds
    #   so the thresholds self-scale with scene brightness instead of being
    #   fixed constants that behave differently at LED 80 vs LED 200.
    #
    # bimodality: Otsu between-class variance / total variance, 0..1. An
    #   obstacle silhouette splits the band's histogram into two populations
    #   (bright floor + dark object) giving a high value; open floor is one
    #   population giving a low value. Scale-invariant.
    #
    # nonfloor_pct / obstacle_height_pct / obstacle_center: backprojection
    #   against the learned floor-color histogram. These are SPATIAL: they
    #   say which pixels are not floor, how big the biggest non-floor blob
    #   is (a camera-only distance proxy), and where it sits left-to-right
    #   (a far stronger side-awareness signal than the luma thirds).
    if HAS_CV2:
        band_u8 = np.clip(band, 0, 255).astype(np.uint8)

        # TIER-3 CLAHE: equalize local contrast before the edge features.
        # The 0942 model converged because a dark corner made wall and floor
        # identical in raw brightness; CLAHE lifts the shadowed texture so
        # edge density stays discriminative across lighting regimes. The
        # luma mean/std stay RAW (they measure lighting, which the model
        # rebases on); only the edge-derived features use the equalized
        # image.
        band_eq = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(band_u8)

        # Adaptive Canny: bounds derived from the frame's own Otsu level.
        otsu_val, _ = cv2.threshold(band_eq, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        canny = cv2.Canny(band_eq, otsu_val * 0.5, otsu_val)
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

        # Backprojection features: only when a floor histogram has been
        # learned from at least 3 clear frames.
        #
        # MEASURED on this room (2026-12-21): the floor and the obstacles
        # share the same HSV signature — backprojection distributions are
        # statistically identical on clear and blocked frames (median 0,
        # p75 ~11-14 on both). The features are therefore only reported when
        # they actually discriminate: if the clear-frame backprojection
        # median is above a floor, the room has colour contrast and the
        # features are meaningful; otherwise they are omitted and the
        # classifier falls back to the other dimensions.
        if floor_hist is not None and floor_hist.ready:
            band_bgr = np.clip(a[y0:y1, x0:x1, ::-1], 0, 255).astype(np.uint8)
            backproj = floor_hist.backproject(band_bgr)
            if backproj is not None and floor_hist.discriminates:
                not_floor = backproj < BACKPROJ_FLOOR_THRESHOLD
                result["nonfloor_pct"] = round(
                    100.0 * np.count_nonzero(not_floor) / not_floor.size, 1
                )

                mask = not_floor.astype(np.uint8) * 255
                mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,
                                        cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5)))
                contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                               cv2.CHAIN_APPROX_SIMPLE)
                min_area = MIN_OBSTACLE_AREA_FRAC * mask.size
                contours = [c for c in contours if cv2.contourArea(c) >= min_area]
                if contours:
                    biggest = max(contours, key=cv2.contourArea)
                    bx, by, bw, bh = cv2.boundingRect(biggest)
                    result["obstacle_height_pct"] = round(100.0 * bh / mask.shape[0], 1)
                    result["obstacle_center"] = round(
                        ((bx + bw / 2.0) / mask.shape[1]) * 2.0 - 1.0, 2
                    )
                else:
                    result["obstacle_height_pct"] = 0.0
                    result["obstacle_center"] = 0.0

            # Bimodality-driven contour: even without colour contrast, a
            # strongly bimodal band (obstacle silhouette) yields a usable
            # dark-region mask via Otsu. This is the fallback that still
            # provides the spatial features.
            elif "bimodality" in result and result["bimodality"] >= 0.75:
                _, otsu_mask = cv2.threshold(
                    band_u8, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU
                )
                mask = cv2.morphologyEx(otsu_mask, cv2.MORPH_OPEN,
                                        cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5)))
                contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                               cv2.CHAIN_APPROX_SIMPLE)
                min_area = MIN_OBSTACLE_AREA_FRAC * mask.size
                contours = [c for c in contours if cv2.contourArea(c) >= min_area]
                if contours:
                    biggest = max(contours, key=cv2.contourArea)
                    bx, by, bw, bh = cv2.boundingRect(biggest)
                    result["obstacle_height_pct"] = round(100.0 * bh / mask.shape[0], 1)
                    result["obstacle_center"] = round(
                        ((bx + bw / 2.0) / mask.shape[1]) * 2.0 - 1.0, 2
                    )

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
        # utf-8-sig: learn.json files written by older tools carried a
        # UTF-8 BOM, which plain utf-8 decoding rejects.
        with open(path, "r", encoding="utf-8-sig") as f:
            saved = json.load(f)
        # The seed file uses explicit clearEdge/blockEdge names because
        # clearMean/blockMean are ambiguous (they hold BRIGHTNESS, not the
        # mean of anything obvious).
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

    def rebase(self, samples, log):
        """Re-base the model's CLEAR cluster onto calibration-floor samples.

        The calibration frames are captured on open floor at the start of a
        run, so they are ground-truth "clear" in the CURRENT lighting. A
        model seeded from a previous session can disagree wildly — e.g.
        learned in a dark scene (clear brightness ~16, obstacles BRIGHTER at
        ~60 from LED reflection) while this run's adaptive LED lights the
        floor to ~78 and obstacles become darker silhouettes. The brightness
        term then dominates every distance and the robot's own floor
        classifies as "block", vetoing forward in every direction (measured
        2026-12-22: d_clear 35 vs d_block 6 on open floor, 37 false vetoes,
        zero forwards, corner-orbit until manual stop).

        The fix: when the model vetoes its own calibration floor, re-anchor
        the CLEAR cluster to the calibration averages. After that the floor
        is at distance 0 from clear on every feature, so it can never veto
        again. The BLOCK cluster keeps its learned geometry: obstacle
        features (edge density especially) are far more lighting-stable
        than floor features — measured in the lit scene, a real obstacle
        read edge ~32 against the seed's learned block edge 35.3 — and
        there is no block ground truth at calibration time to re-anchor to.
        """
        if not samples or self.clear_edge is None or self.block_edge is None:
            return
        cal = {
            "edge_pct": sum(s["edge_pct"] for s in samples) / len(samples),
            "std": sum(s["std"] for s in samples) / len(samples),
            "mean": sum(s["mean"] for s in samples) / len(samples),
        }
        if all("canny_pct" in s for s in samples):
            cal["canny_pct"] = sum(s["canny_pct"] for s in samples) / len(samples)
        if all("bimodality" in s for s in samples):
            cal["bimodality"] = sum(s["bimodality"] for s in samples) / len(samples)

        if not self.blocked(cal):
            return  # model already agrees the calibration floor is clear

        log(
            f"  REBASE: model vetoes its own calibration floor "
            f"(e{cal['edge_pct']:.1f}/s{cal['std']:.1f}/b{cal['mean']:.1f}); "
            f"re-anchoring clear cluster to current lighting "
            f"(was e{self.clear_edge}/s{self.clear_std}/b{self.clear_bright})"
        )
        self.clear_edge = round(cal["edge_pct"], 1)
        self.clear_std = round(cal["std"], 1)
        self.clear_bright = round(cal["mean"], 1)
        if "canny_pct" in cal and self.clear_canny is not None:
            self.clear_canny = round(cal["canny_pct"], 1)
        if "bimodality" in cal and self.clear_bimod is not None:
            self.clear_bimod = round(cal["bimodality"], 3)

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

    def separation(self):
        """Normalized distance between the two centroids, or None.

        This is the classifier's INFORMATIVENESS. When the clusters are
        close (relative to the feature scales), a nearest-centroid vote is
        a coin flip: during the 0942 session-2 corner-orbit the robot spent
        minutes in a dark corner where wall and floor genuinely look alike
        (clear e25.8/s13.4/b30.2 vs block e23.8/s13.0/b28.8), the centroids
        converged, and the resulting noise vetoes blocked the only escape
        route while flank shadows refused every reverse.
        """
        if self.clear_edge is None or self.block_edge is None:
            return None
        d = ((self.clear_edge - self.block_edge) / EDGE_SCALE) ** 2
        if self.clear_std is not None and self.block_std is not None:
            d += ((self.clear_std - self.block_std) / STD_SCALE) ** 2
        if self.clear_bright is not None and self.block_bright is not None:
            d += ((self.clear_bright - self.block_bright) / MEAN_SCALE) ** 2
        if self.clear_canny is not None and self.block_canny is not None:
            d += ((self.clear_canny - self.block_canny) / CANNY_SCALE) ** 2
        if self.clear_bimod is not None and self.block_bimod is not None:
            d += ((self.clear_bimod - self.block_bimod) / BIMODAL_SCALE) ** 2
        return math.sqrt(d)

    def blocked(self, band):
        """Nearest-centroid vote. Returns True when the band looks blocked.

        The previous hardcoded rule assumed open floor has HIGHER edge/std
        than an obstacle; measured on this robot that is backwards (open
        floor is bright and smooth, obstacles are dark and busy). Comparing
        distances to the two centroids removes the sign assumption entirely.
        """
        if self.clear_edge is None or self.block_edge is None:
            # No model yet: the distance sensors still guard the robot, and
            # returning True here would veto every clear view — the robot
            # would never drive, never collect a "clear" sample, and stay
            # unready forever (permanent paralysis on a fresh model).
            return False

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


class LinkAdapter:
    """Adaptive camera resolution/quality based on link quality.

    The firmware's autoquality already shrinks the JPEG at weak RSSI, but it
    only touches quality — not resolution — and it cannot know whether the
    CONSUMER can keep up. This controller watches three signals:

      rssi        — radio link strength (from /status)
      frame_ms    — how long a capture actually took (end-to-end latency)
      frame_bytes — payload size (proxy for bandwidth pressure)

    and steps framesize/quality between three profiles:

      STRONG  : framesize 8 (VGA),    quality 10   — full analysis fidelity
      NORMAL  : framesize 6 (SVGA/2), quality 12   — the usual balance
      WEAK    : framesize 4 (CIF),    quality 15   — keep the loop alive

    Hysteresis: two consecutive readings must cross a boundary before the
    profile changes, so a single slow frame does not thrash the camera
    settings (each change costs the sensor a re-init cycle).

    The analysis features are resolution-independent: the floor band is cut
    as percentages of frame height/width, so VGA and CIF produce comparable
    numbers. Lower resolution mainly costs edge-density precision.
    """

    # (rssi_floor, framesize, quality)
    #
    # framesize 8 = VGA 640x480 — the MINIMUM the analysis can use. The floor
    # band is cut as percentages of frame height, so lower resolutions still
    # produce numbers, but below VGA the band is only ~120 px tall and the
    # sampled grid (every 4th pixel) degenerates: edge density and the
    # near/far split lose the resolution to separate tile seams from noise.
    # So the profiles vary QUALITY, not resolution, below VGA.
    PROFILES = [
        ("weak",  -85, 8, 18),
        ("normal", -72, 8, 12),
        ("strong", -60, 8, 10),
    ]

    def __init__(self, bobby, log):
        self.bobby = bobby
        self.log = log
        self.current = None
        self._pending = None  # (name, count)
        # Cooldown: after a profile change, ignore further changes for this
        # many seconds. Each framesize change costs the sensor a re-init, and
        # RSSI near a boundary oscillates by +-3 dBm naturally.
        self._last_change_at = 0.0
        self.COOLDOWN_SEC = 60.0
        # Hysteresis: consecutive observations required before switching.
        self.HYSTERESIS = 4

    def _profile_for(self, rssi, frame_ms, frame_bytes):
        """Pick a profile from the current measurements."""
        # Latency dominates: a frame that took >4s means the pipeline is
        # saturated regardless of RSSI.
        if frame_ms is not None and frame_ms > 4000:
            return "weak"
        if rssi is None:
            return "normal"
        for name, floor, _, _ in reversed(self.PROFILES):
            if rssi >= floor:
                return name
        return "weak"

    def update(self, rssi, frame_ms, frame_bytes):
        """Feed one observation; returns True if the profile changed."""
        import time as _time

        target = self._profile_for(rssi, frame_ms, frame_bytes)

        if target == self.current:
            self._pending = None
            return False

        # Cooldown: a recent change must settle before another.
        if _time.monotonic() - self._last_change_at < self.COOLDOWN_SEC:
            return False

        # Hysteresis: require several consecutive observations of the new
        # target. RSSI near a boundary oscillates +-3 dBm frame to frame;
        # the explorer cycles every ~2s, so 4 observations spans ~8s of
        # consistent signal.
        if self._pending and self._pending[0] == target:
            self._pending = (target, self._pending[1] + 1)
        else:
            self._pending = (target, 1)
        if self._pending[1] < self.HYSTERESIS:
            return False

        for name, _, framesize, quality in self.PROFILES:
            if name == target:
                self.bobby.send_cmd("framesize", framesize)
                self.bobby.send_cmd("quality", quality)
                self.current = target
                self._pending = None
                self._last_change_at = _time.monotonic()
                self.log(
                    f"  link profile -> {target} "
                    f"(framesize={framesize} quality={quality} "
                    f"rssi={rssi} frame={frame_ms}ms/{frame_bytes}B)"
                )
                return True
        return False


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
    # MIN SPEED 150: the replacement motors stall below this. The web UI's
    # slider is clamped the same way (min=150).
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
    # LLM behavior advisor: the local model picks the STRATEGY every ~20s
    # while the scripted layer keeps realtime reflexes. Off by default so
    # the explorer works without Ollama running.
    p.add_argument("--llm-strategy", default="",
                   help="Ollama model tag for continuous strategy advice "
                        "(e.g. qwen2.5:1.5b); empty = off")
    p.add_argument("--strategy-interval-sec", type=float, default=20.0,
                   help="seconds between strategy consultations")
    p.add_argument("--llm-greetings", default="",
                   help="Ollama model tag for generating greeting variety "
                        "(e.g. gemma3:12b); empty = canned greetings only")
    p.add_argument("--llm-vision", default="",
                   help="Ollama VLM tag for periodic scene description "
                        "(e.g. qwen3-vl:30b); empty = off. Uses /api/generate "
                        "with the image inline (the chat template hangs).")
    p.add_argument("--return-home", action="store_true",
                   help="after the run, dead-reckon back to the start pose "
                        "and verify arrival with SIFT against home.jpg")
    p.add_argument("--conservative", action="store_true",
                   help="reject aggressive LLM strategies and use cautious settings")
    args = p.parse_args()
    # Hard floor: the replacement motors stall below 150. Applies to every
    # speed the explorer sets, including the unstuck boost and pivots.
    args.speed = max(args.speed, 150)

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
    floor_hist = FloorHistogram() if HAS_CV2 else None
    link = LinkAdapter(bobby, log)
    greeting_generator = None
    if args.llm_greetings:
        greeting_generator = GreetingGenerator(args.llm_greetings, log)
        if greeting_generator.available:
            log(f"greeting generator: on (model {args.llm_greetings})")
        else:
            greeting_generator = None
            log("greeting generator: off (ollama unreachable)")
    greeter = ObjectGreeter(
        Path(__file__).parent / "models" / "yolov8n.onnx", log, greeting_generator
    )
    recognizer = PlaceRecognizer(log)
    odometer = VisualOdometer(log)
    escape_planner = EscapePlanner(log)
    motion_detector = MotionDetector(log)
    wall_orientation = WallOrientation(log)
    sift_recognizer = SiftPlaceRecognizer(log)
    floor_mapper = FloorMapper(log)
    gap_finder = GapFinder(log)
    subject_tracker = SubjectTracker(log)
    occ_map = OccupancyMap(log)
    coverage = CoverageTracker(log)
    scene_analyzer = None
    if args.llm_vision:
        scene_analyzer = SceneAnalyzer(args.llm_vision, log)
        if scene_analyzer.available:
            log(f"vision advisor: on (model {args.llm_vision}, "
                f"every {scene_analyzer.interval:.0f}s)")
        else:
            scene_analyzer = None
            log("vision advisor: off (ollama unreachable)")
    if args.llm_strategy:
        advisor = StrategyAdvisor(args.llm_strategy, log, args.strategy_interval_sec)
        if advisor.available:
            log(f"strategy advisor: on (model {args.llm_strategy}, "
                f"every {args.strategy_interval_sec:.0f}s)")
    else:
        advisor = None
    # After the advisor: homing uses it for plan verification.
    home_nav = HomeNavigator(log, advisor if args.llm_strategy else None)
    if greeter.available:
        log("object detection: on (YOLOv8n)")
    else:
        log("object detection: off (model unavailable)")
    log("trap detection: on (frame-diff + ORB place recognition)")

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

    def snapshot_model_if_healthy():
        """Copy a healthy run's model into models/ as a portable snapshot.

        Criteria (mirrors models/README.md): a long, healthy run with many
        forwards, no interventions, and good cluster separation. This keeps
        the curated folder growing automatically so a fresh clone starts
        with the accumulated learning. Never raises: a snapshot failure is
        logged and the run still ends normally.
        """
        try:
            sep = model.separation()
            if sep is None or sep < MIN_SEPARATION:
                return
            if total_forward < 40 or total_avoid > total_forward:
                return
            if total_unstuck + total_corner_escapes > 3:
                return
            if model.clear_n + model.block_n < 100:
                return
            snapshots = Path(__file__).resolve().parent.parent / "models"
            snapshots.mkdir(exist_ok=True)
            name = f"learn-{datetime.now().strftime('%Y-%m-%d')}-auto.json"
            target = snapshots / name
            if target.exists():
                return  # today's healthy snapshot already saved
            shutil.copyfile(learn_path, target)
            log(
                f"  SNAPSHOT: healthy run model saved to models/{name} "
                f"(fwd={total_forward} avoid={total_avoid} sep={sep:.2f})"
            )
        except OSError:
            log("WARN: could not write model snapshot")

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
    # Initial camera profile: the LinkAdapter takes over from the first
    # perception cycle and steps framesize/quality to match conditions.
    send("framesize", 8)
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
        m = measure_floor_band(f, floor_hist)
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
            m = measure_floor_band(f, floor_hist)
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

    # The calibration frames are ground-truth clear floor in THIS lighting.
    # A model seeded from a previous session can be stale (learned in a dark
    # scene while this run lights the LED): re-base it before the first
    # decision, or every clear view vetoes forward and the robot orbits.
    model.rebase(samples, log)
    log(
        "classifier: nearest-centroid over edge/std/brightness "
        f"(model={'learned' if model.ready else 'default'})"
    )

    # Seed the floor-color histogram from the calibration frames. These were
    # captured on open floor at the start of the run, so they are trusted
    # clear examples — the same assumption the centroid calibration makes.
    if floor_hist is not None:
        for i in range(6):
            f = out_dir / f"tmp-cal{i}.jpg"
            if f.exists():
                try:
                    img = Image.open(f).convert("RGB")
                    a = np.asarray(img, dtype=np.float32)
                    hh, ww = a.shape[0], a.shape[1]
                    band_bgr = np.clip(
                        a[int(hh * 0.55):int(hh * 0.80),
                          int(ww * 0.15):int(ww * 0.85), ::-1],
                        0, 255,
                    ).astype(np.uint8)
                    floor_hist.update(band_bgr)
                except Exception:
                    pass
        log(
            f"floor histogram: {floor_hist.samples} calibration samples "
            f"({'ready' if floor_hist.ready else 'warming up'})"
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

    def servo_sweep():
        """Capture and classify the floor-viewing band at each servo angle."""
        angles = [35, 40, 45, 50, 55]
        results = []
        try:
            for angle in angles:
                send("servo", angle)
                time.sleep(0.55)
                frame_path = grab(f"sweep{angle}")
                if frame_path:
                    band = measure_floor_band(frame_path, floor_hist)
                    if band:
                        results.append({
                            "angle": angle,
                            "blocked": model.blocked(band),
                            "edge": band["edge_pct"],
                            "std": band["std"],
                            "near_far": band["near_far"],
                        })
                    frame_path.unlink(missing_ok=True)
        finally:
            send("servo", args.servo_center)
            time.sleep(0.4)
        return results

    def startup_floor_survey():
        """Inspect the floor band without chassis movement before exploring."""
        log("STARTUP FLOOR SURVEY: stationary camera sweep before chassis survey")
        send("car", 3)
        sweep = servo_sweep()
        if len(sweep) != 5:
            log(f"ABORT: floor survey captured {len(sweep)}/5 usable frames")
            return False

        model_trained = model.clear_edge is not None and model.block_edge is not None
        observations = []
        for sample in sweep:
            if not model_trained:
                vote = "untrained"
            else:
                vote = "blocked" if sample["blocked"] else "clear"
            observations.append(
                f"{sample['angle']}:{vote}"
                f"(e{sample['edge']:.1f}/s{sample['std']:.1f}/"
                f"n{sample['near_far']:.2f})"
            )
        log("  floor sweep: " + " ".join(observations))
        return True

    # ---- STARTUP SURVEY ----
    # Before the first move, rotate a full circle and analyze every
    # direction: distance sensors + camera at each heading. This gives the
    # run a situational map instead of discovering the room by collision:
    #   - which headings are open (the first forward goes somewhere useful)
    #   - which are blocked (seed the model's block cluster with REAL
    #     obstacle samples from this scene, in this lighting)
    #   - a written description of the surroundings in the log
    # The odometry tracks rotation; a stalled pivot aborts early.
    def startup_survey():
        log("STARTUP SURVEY: rotating full circle, analyzing surroundings")
        # LCD helpers are defined later in setup; the survey runs before
        # them, so write the status line directly instead of through
        # set_lcd_if_changed (which does not exist yet at this point).
        try:
            requests.get(
                f"{bobby.base}/control",
                params={"var": "lcdtext",
                        "val": "AI MODE: SURVEY " + "scanning room".ljust(6)},
                timeout=3,
            )
        except requests.RequestException:
            pass
        odometer.reset()
        survey = []          # (deg, us, tof, cam_blocked, band)
        step_ms = args.spin_ms * 0.8
        stall = 0
        last_rot = 0.0

        while odometer.turn_since() < 330.0 and stall < 3:
            send("car", "2")
            time.sleep(step_ms / 1000.0)
            send("car", 3)
            time.sleep(0.35)

            st = bobby.get_status()
            us = int(st.get("ultrasonicCm", -1)) if st else -1
            tof = int(st.get("tofCm", -1)) if st else -1
            f = grab("survey")
            cam_blk = False
            band_m = None
            if f:
                band_m = measure_floor_band(f, floor_hist)
                if band_m:
                    sep = model.separation()
                    cam_blk = (
                        model.blocked(band_m)
                        if sep is None or sep >= MIN_SEPARATION
                        else False
                    )
                f.unlink(missing_ok=True)

            rot = odometer.turn_since()
            survey.append((rot, us, tof, cam_blk, band_m))
            if abs(rot - last_rot) < 2.0:
                stall += 1
            else:
                stall = 0
            last_rot = rot

        if not survey:
            log("  survey failed (no rotation); starting anyway")
            return None

        # Seed the model with the survey's findings: headings where a
        # DISTANCE SENSOR says close (< floor) are ground-truth blocked
        # samples in this scene's lighting — exactly what the block
        # cluster needs at startup.
        seeded = 0
        for rot, us, tof, cam_blk, band_m in survey:
            close = min(
                x for x in (us, tof) if 0 <= x < 255
            ) if any(0 <= x < 255 for x in (us, tof)) else 999
            if close < args.ultrasonic_floor_cm and band_m:
                model.update(
                    "block",
                    band_m["edge_pct"],
                    band_m["std"],
                    band_m["mean"],
                    band_m.get("canny_pct"),
                    band_m.get("bimodality"),
                )
                seeded += 1

        # Describe the surroundings in the log: open vs blocked arcs.
        def heading_name(deg):
            dirs = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"]
            return dirs[int(((deg % 360) + 22.5) // 45) % 8]

        open_headings = []
        blocked_headings = []
        for rot, us, tof, cam_blk, band_m in survey:
            best = max(
                (x for x in (us, tof) if 0 <= x < 255), default=-1
            )
            if best >= args.ultrasonic_floor_cm and not cam_blk:
                open_headings.append((rot, best))
            elif 0 <= best < args.ultrasonic_floor_cm:
                blocked_headings.append((rot, best))

        desc_lines = []
        if open_headings:
            best_rot, best_cm = max(open_headings, key=lambda h: h[1])
            desc_lines.append(
                f"  open: {len(open_headings)}/{len(survey)} headings "
                f"(best {heading_name(best_rot)} at {best_cm}cm)"
            )
        else:
            desc_lines.append(f"  open: NONE of {len(survey)} headings!")
        if blocked_headings:
            worst_rot, worst_cm = min(blocked_headings, key=lambda h: h[1])
            desc_lines.append(
                f"  blocked: {len(blocked_headings)} headings "
                f"(closest {heading_name(worst_rot)} at {worst_cm}cm)"
            )
        desc_lines.append(f"  model seeded with {seeded} obstacle samples")
        for line in desc_lines:
            log(line)

        # INITIAL STRATEGY from the survey: the advisor's deterministic
        # compute() sees the whole-circle picture (not just the current
        # heading), and the LLM verifies it before the first move. The
        # robot starts the run already in the right mode.
        if advisor is not None and advisor.available:
            open_count = len(open_headings)
            total = len(survey)
            best_cm_all = max(
                (h[1] for h in open_headings), default=0
            )
            survey_summary = (
                f"startup survey of {total} headings: "
                f"{open_count} open, {len(blocked_headings)} blocked, "
                f"best clearance {best_cm_all}cm"
            )
            survey_stats = f"forwards=0 avoids=0 escapes=0 revisits=1"
            initial = advisor.maybe_advise(survey_summary, survey_stats)
            advisor.apply(args, conservative=args.conservative)
            initial = advisor.strategy
            log(f"  initial strategy: {initial}")

        # Return the best heading so the first forward can aim at it.
        if open_headings:
            best_rot, best_cm = max(open_headings, key=lambda h: h[1])
            log(f"  first target: {heading_name(best_rot)} ({best_cm}cm clear)")
            return best_rot
        return None

    if not startup_floor_survey():
        send("car", 3)
        sys.exit(1)
    survey_target_deg = startup_survey()

    # If the survey found a best heading, turn to it before the first move
    # so the robot starts driving somewhere useful instead of whatever
    # direction it happened to be facing.
    if survey_target_deg is not None and survey_target_deg > 30:
        # ~0.2 deg per ms of spin at speed 150
        turn_ms = min(survey_target_deg, 360 - survey_target_deg) / 0.2
        direction = "2" if survey_target_deg <= 180 else "4"
        log(f"  turning to survey target ({survey_target_deg:.0f}deg)")
        send("car", direction)
        time.sleep(turn_ms / 1000.0)
        send("car", 3)
        time.sleep(0.4)

    # ---- HOME CAPTURE ----
    # The frame at the start position is the visual fingerprint of HOME.
    # Return-to-home verifies arrival by SIFT-matching against this view.
    # Captured AFTER the survey turn so it matches the pose the robot
    # will approach from (the survey turn is part of the outbound path).
    home_frame_path = out_dir / "home.jpg"
    if bobby.grab_frame(home_frame_path):
        if home_nav.capture_home(home_frame_path):
            log("  HOME: start view captured (home.jpg)")
    else:
        log("  HOME: WARN could not capture start view; homing will be dead-reckoning only")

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
    last_gap_steer_at = -999.0
    us_history = []
    last_good_us = -1
    us_stale_reuse = 0
    last_lcd_state = ""
    last_lcd_thought = ""
    # Ultrasonic-triggered look-up cooldown timestamp.
    last_us_lookup_at = -1e9
    # Near-field camera check cooldown (servo-down close-obstacle probe).
    last_near_check_at = -1e9
    # Set True when a maneuver (escape turn, steer) was just commanded; the
    # next cycle's odometry reading verifies it actually moved the robot.
    action_pending_maneuver = False
    # Motor stall protection: consecutive stall count and cooldown expiry.
    # A stalled chassis commanded repeatedly cooks the motor driver.
    stall_streak_motor = 0
    motor_cooldown_until = -1.0
    # Moving-obstacle wait cooldown.
    last_motion_wait_at = -1e9
    # Cycle counter for the every-Nth-cycle object detection.
    detection_cycle = 0
    # Stuck-ToF detector state.
    tof_history = []
    tof_stuck_streak = 0
    tof_stuck_flagged = False
    tof_stuck_ignored = 0
    # Corner-escape escalation: the escape level grows with consecutive
    # escapes and resets when a forward move succeeds.
    last_forward_escape_reset = 0
    # Leave-area bias: resets when a normal (non-escape) forward succeeds.
    last_leave_area_reset = 0
    # Trap detection: previous frame path for the learning gate, and the
    # orbit streak from place recognition.
    prev_frame_path = None
    orbit_streak = 0

    def set_lcd(state, thought):
        # Row 1 is fully allocated to "AI MODE: <state>" (16 chars, space
        # padded); row 2 carries the thought. Exactly 32 chars, no '\n'
        # separator: the Uno's fixed 16/16 split renders chars 0-15 as row 1
        # and 16-31 as row 2, and the 32-char HTTP limit rejects 33.
        row1 = ("AI MODE: " + state)[:16].ljust(16)
        row2 = thought[:16]
        try:
            requests.get(
                f"{bobby.base}/control",
                params={"var": "lcdtext", "val": row1 + row2},
                timeout=3,
            )
        except requests.RequestException:
            pass

    def set_lcd_greeting(message):
        """Show a greeting on the LOWER row only.

        The top row keeps the current state (EXPLORE / AVOID / ...) so the
        greeting reads as a speech bubble under what the robot is doing,
        rather than replacing the status display. The greeting is NOT fed
        through set_lcd_if_changed: it must render even when the state is
        unchanged, and it does not update the change-tracking cache so the
        next state refresh restores the normal two-row display.
        """
        row1 = ("AI MODE: " + last_lcd_state)[:16].ljust(16)
        row2 = message[:16]
        try:
            requests.get(
                f"{bobby.base}/control",
                params={"var": "lcdtext", "val": row1 + row2},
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

    def near_field_blocked():
        """Tilt the camera DOWN (servo 20-30) and check the 0-30 cm zone.

        The standard band at servo 42 sees floor ~30-80 cm out, so an
        obstacle at 7-20 cm sits BELOW the band and reads as clear while
        the ToF/ultrasonic scream (measured 0942: tof 7 cm with the band
        reporting clear). Tilting down brings the near field into view.

        MEASURED (2026-12-22): at servo 15 the LED blows out the very-near
        floor (mean 230), so the probe angles are 20 and 30 — readable
        (mean 85-147) and covering the near zone. Returns (blocked, detail)
        where blocked is True when BOTH probe angles vote blocked with a
        trustworthy (well-separated) model; a single-angle block is
        reported but not decisive, because a shadow can darken one angle.
        """
        sep = model.separation()
        if sep is None or sep < MIN_SEPARATION:
            return False, "model converged"  # camera vote is noise
        blocked_angles = []
        detail_parts = []
        for a in (20, 30):
            send("servo", a)
            time.sleep(0.55)
            f = grab(f"near{a}")
            if f:
                band = measure_floor_band(f, floor_hist)
                if band:
                    b = model.blocked(band)
                    detail_parts.append(
                        f"{a}:e{band['edge_pct']}/s{band['std']}/b{band['mean']}"
                        f"{'X' if b else ''}"
                    )
                    if b:
                        blocked_angles.append(a)
                f.unlink(missing_ok=True)
        send("servo", args.servo_center)
        time.sleep(0.4)
        return len(blocked_angles) >= 2, " ".join(detail_parts)

    def rear_safe(side_left, side_right, front_cm):
        """Allow a short reverse when the front is close (backing away from a
        known hazard); refuse when the front is clear AND a flank is intruded,
        because then the reverse is blind into an unknown.

        Callers pass the DECISION LADDER's front_cm (ToF preferred, ultrasonic
        fallback) — not raw tof_cm. In this room the ToF reads 255 (out of
        range) while the ultrasonic is valid; passing tof_cm made rear_safe
        see "front clear" on every call and refuse all 35 reverses during the
        0935 corner-orbit even though the front was genuinely open."""
        if front_cm is not None and 0 <= front_cm < args.ultrasonic_floor_cm:
            return True
        if side_left or side_right:
            return False
        return True

    def flank_is_shadow(frame_path, left_flag, right_flag):
        """Test whether an intruded flank is a shadow rather than an obstacle.

        A shadow is dark AND smooth; a real obstacle is dark AND busy. This
        computes the Canny edge density of each flank third of the band and
        compares it to the band's overall edge density: a flank whose edge
        density is at or below the band's own is smooth — a shadow.

        Returns '' (neither is a shadow), 'L', 'R', or 'LR'.
        """
        if not HAS_CV2 or frame_path is None:
            return ""
        try:
            img = cv2.imread(str(frame_path), cv2.IMREAD_GRAYSCALE)
            if img is None:
                return ""
            h, w = img.shape
            y0, y1 = int(h * 0.55), int(h * 0.80)
            x0, x1 = int(w * 0.15), int(w * 0.85)
            band = img[y0:y1, x0:x1]
            if band.size == 0:
                return ""
            band_eq = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(band)
            otsu_val, _ = cv2.threshold(
                band_eq, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU
            )
            edges = cv2.Canny(band_eq, otsu_val * 0.5, otsu_val)
            third = edges.shape[1] // 3
            if third == 0:
                return ""
            band_density = np.count_nonzero(edges) / edges.size
            result = ""
            if left_flag:
                left_density = np.count_nonzero(edges[:, :third]) / max(
                    1, edges[:, :third].size
                )
                # Shadow = MUCH smoother than the band: a uniform dark
                # region has few edges. Measured on the 1115 run frames,
                # the naturally-smoother right flank sits at 0.7-1.0x the
                # band density on CLEAR floor; only a genuine shadow drops
                # well below that. 0.7x keeps real obstacles (busy
                # silhouettes, ratio >= 0.8) unfiltered.
                if left_density <= band_density * 0.7:
                    result += "L"
            if right_flag:
                right_density = np.count_nonzero(edges[:, 2 * third:]) / max(
                    1, edges[:, 2 * third:].size
                )
                if right_density <= band_density * 0.7:
                    result += "R"
            return result
        except cv2.error:
            return ""

    def safe_reverse(ms, side_left, side_right, front_cm):
        if not rear_safe(side_left, side_right, front_cm):
            log("  rear unsafe (flank intruded, front clear); skipping reverse")
            return False
        # Reverse gently: the rear is unobserved (no rear sensor), so a fast
        # reverse is the riskiest move the robot makes. Cap at 150 even when
        # the unstuck maneuver boosted the general speed to 180.
        # PULSED: rather than one long reverse (which builds momentum and
        # bumps whatever is behind), reverse in short pulses with a stop
        # between each - the robot creeps back and can be interrupted.
        # Measured: at speed 150 a 300ms pulse moves ~4cm.
        send("speed", min(args.speed, 150))
        remaining = ms
        while remaining > 0:
            pulse = min(300, remaining)
            send("car", 5)
            time.sleep(pulse / 1000.0)
            send("car", 3)
            remaining -= pulse
            if remaining > 0:
                time.sleep(0.15)   # full stop between pulses
        send("speed", args.speed)
        time.sleep(0.2)
        return True

    def sweep_escape():
        """Full-circle rotation with per-frame analysis, then drive the best
        heading.

        Called when the 4-attempt turn search found nothing. Instead of
        guessing turn amounts, the robot rotates a complete circle in small
        increments, capturing and scoring EVERY frame:
          - distance sensors (us/tof) at each heading
          - camera band features (blocked vote, side brightness)
        The best heading (max clearance, camera clear) is then re-turned to
        and driven out. The odometry tracks accumulated rotation so the
        sweep can stop at exactly one full circle, and a stalled pivot
        (no rotation between increments) aborts early — no point sweeping
        if the wheels are not turning.

        Returns True if the robot drove out.
        """
        log("  SWEEP ESCAPE: rotating full circle, analyzing every frame")
        odometer.reset()
        headings = []          # (accumulated_deg, us, tof, cam_blocked)
        step_turn_ms = args.spin_ms * 0.8   # ~45-60 deg per increment
        stall_streak = 0

        while odometer.turn_since() < 330.0 and stall_streak < 3:
            # Rotate one increment.
            send("car", "2" if total_corner_escapes % 2 == 0 else "4")
            time.sleep(step_turn_ms / 1000.0)
            send("car", 3)
            time.sleep(0.35)

            # Analyze this heading: sensors + camera.
            st = bobby.get_status()
            us = int(st.get("ultrasonicCm", -1)) if st else -1
            tof = int(st.get("tofCm", -1)) if st else -1
            f = grab("sweep")
            cam_blk = False
            if f:
                b = measure_floor_band(f, floor_hist)
                if b:
                    sep = model.separation()
                    cam_blk = (
                        model.blocked(b)
                        if sep is None or sep >= MIN_SEPARATION
                        else False
                    )
                f.unlink(missing_ok=True)

            rot = odometer.turn_since()
            headings.append((rot, us, tof, cam_blk))
            # Odometry stall check: if the view did not rotate, the pivot
            # failed — three consecutive stalls abort the sweep.
            if abs(rot - (headings[-2][0] if len(headings) > 1 else 0.0)) < 2.0:
                stall_streak += 1
            else:
                stall_streak = 0

        if not headings:
            return False

        # Score every heading: sensor clearance first (255/invalid = 0),
        # camera veto as a penalty. Pick the best.
        best = None
        best_score = -1.0
        for rot, us, tof, cam_blk in headings:
            us_score = us if 0 <= us < 255 else 0
            tof_score = tof if 0 <= tof < 255 else 0
            score = max(us_score, tof_score)
            if cam_blk:
                score *= 0.5   # camera says blocked: halve the trust
            if score > best_score:
                best_score = score
                best = (rot, us, tof, cam_blk)

        if best is None or best_score < args.ultrasonic_floor_cm:
            log(f"  SWEEP ESCAPE: no viable heading (best {best_score:.0f}cm)")
            return False

        # Turn back to the best heading. The sweep may have passed it; the
        # accumulated odometry tells how far. Turn the short way around.
        target_rot, _, _, _ = best
        current_rot = odometer.turn_since()
        delta = target_rot - current_rot
        if delta > 180.0:
            delta -= 360.0
        if delta < -180.0:
            delta += 360.0
        # ~0.5 deg per ms of spin at speed 150 (measured: spin_ms 450 ~ 90 deg)
        turn_back_ms = abs(delta) / 0.2
        if turn_back_ms > 50:
            direction = "2" if delta > 0 else "4"
            send("car", direction)
            time.sleep(turn_back_ms / 1000.0)
            send("car", 3)
            time.sleep(0.3)

        log(
            f"  SWEEP ESCAPE: best heading at {target_rot:.0f}deg "
            f"(us={best[1]} tof={best[2]} cam={'blk' if best[3] else 'clr'}); driving out"
        )
        send("car", 1)
        time.sleep(args.burst_ms * 2 / 1000.0)
        send("car", 3)
        time.sleep(0.3)
        return True

    try:
        while time.monotonic() - start_time < limit_sec:
            elapsed = time.monotonic() - start_time

            # ---- PERCEIVE ----
            frame_start = time.monotonic()
            frame = grab("live")
            frame_ms = (time.monotonic() - frame_start) * 1000 if frame else None
            frame_bytes = frame.stat().st_size if frame else None
            band = measure_floor_band(frame, floor_hist) if frame else None
            status = bobby.get_status()

            # ---- TRAP DETECTION ----
            # Two signals, both computed from the frame we already grabbed:
            #
            # scene_diff: how much the view changed since last cycle. A
            #   near-zero diff means the robot is stationary (or staring at
            #   the same wall after a turn that didn't take). Learning is
            #   gated on this: feeding near-identical trap frames into the
            #   classifier is what poisoned the block cluster during the
            #   0836 corner-orbit (68 blocked samples from one spot).
            #
            # seen_before: ORB match against views older than ~6 s. A high
            #   ratio means the robot has returned to a view it recently
            #   saw — orbiting. The streak counts consecutive same-scene
            #   cycles and is surfaced in the log; a long streak is the
            #   signal to escalate the escape sooner.
            scene_diff = frame_difference(prev_frame_path, frame) if frame else 1.0
            seen_before, match_ratio = (
                recognizer.seen_before(frame) if frame else (False, 0.0)
            )
            if seen_before:
                orbit_streak += 1
            else:
                orbit_streak = 0
            if orbit_streak == 5:
                log(
                    f"  ORBIT: same scene x{orbit_streak} "
                    f"(match {match_ratio:.2f}, diff {scene_diff:.1f})"
                )

            # ---- TIER-3: VISUAL ODOMETRY + MOTION + WALLS ----
            # Rotation since the last cycle (verifies maneuvers actually
            # moved the robot), moving-obstacle percentage (a moving
            # obstacle may clear itself), and dominant wall direction
            # (corridor escape). All cheap; all reuse the same frame.
            rot_deg, robot_moved = odometer.update(frame) if frame else (0.0, False)
            motion_pct = motion_detector.update(frame) if frame else 0.0
            wall_angle = wall_orientation.update(frame) if frame else None
            # Occupancy map: integrate the frame transition into the pose,
            # then cast a ray from the freshest valid distance reading.
            occ_map.integrate_pose(rot_deg, odometer.last_forward_flow * 0.4)
            # Coverage: record the sector the robot is now in.
            coverage.update(occ_map)
            # SIFT place recognition: geometrically-verified re-entry
            # detection. A repeat visit is strong evidence for the
            # leave-area decision and the LLM summary.
            if frame:
                place_id, inliers = sift_recognizer.seen_before(
                    frame, pose=(occ_map.pose_x, occ_map.pose_y, occ_map.pose_heading)
                )
                # LOOP CLOSURE: a SIFT-verified revisit means the robot is
                # physically back at a known place. The stored pose from
                # when that place was first seen is better ground truth
                # than the accumulated dead-reckoning — re-anchor to it,
                # bounding the drift that broke cross-session homing.
                if (
                    sift_recognizer.last_matched_pose is not None
                    and inliers >= 20
                ):
                    mx, my, mh = sift_recognizer.last_matched_pose
                    if abs(occ_map.pose_x - mx) > 0.05 or abs(occ_map.pose_y - my) > 0.05:
                        log(
                            f"  LOOP CLOSURE: re-anchoring pose "
                            f"({occ_map.pose_x:+.2f},{occ_map.pose_y:+.2f}) -> "
                            f"({mx:+.2f},{my:+.2f}) [{inliers} inliers]"
                        )
                        occ_map.pose_x, occ_map.pose_y = mx, my
                        occ_map.pose_heading = mh
                if place_id is not None:
                    visits = sift_recognizer.visit_counts[place_id]
                    if visits == 2:  # log only the first re-entry
                        log(f"  PLACE: revisited (SIFT {inliers} inliers, visit {visits})")
            # Bird's-eye floor map: metric obstacle position.
            floor_map = floor_mapper.analyze(frame, floor_hist) if frame else None
            # ---- MOTOR STALL PROTECTION ----
            # A stalled motor draws near-locked-rotor current through the
            # driver with no movement to dissipate it; repeatedly
            # commanding a stalled chassis heats the L293D toward damage
            # (observed 2026-12-22: escape loops kept pulsing motors while
            # wedged). The odometry's flow magnitude is the ground truth:
            # if a maneuver was commanded and the view did NOT move, the
            # motors are stalled. Three consecutive stalls trigger a
            # COOLDOWN: no motor commands for a period — the robot stops,
            # analyzes with the camera/servo only, and lets the driver
            # cool. The cooldown clears early if the situation changes
            # (front clearance improves or the scene changes).
            if not robot_moved and action_pending_maneuver:
                stall_streak_motor += 1
                log(
                    f"  ODO: no rotation detected during commanded maneuver "
                    f"(flow mag {odometer.last_flow_mag:.2f}px) — possible stall "
                    f"({stall_streak_motor}/3)"
                )
                action_pending_maneuver = False
                if stall_streak_motor >= 3 and motor_cooldown_until <= elapsed:
                    motor_cooldown_until = elapsed + MOTOR_COOLDOWN_SEC
                    log(
                        f"  MOTOR PROTECTION: {stall_streak_motor} stalls — "
                        f"cooldown {MOTOR_COOLDOWN_SEC:.0f}s (no motor commands; "
                        f"driver cooling)"
                    )
                    stall_streak_motor = 0
            elif robot_moved:
                stall_streak_motor = 0

            # ---- VISION ADVISOR ----
            # The VLM describes the current frame every ~45s. The
            # description is logged and injected into the strategy
            # advisor's next summary, so the text LLM's strategy decisions
            # gain visual context. Runs between decisions; never blocks.
            if scene_analyzer is not None and frame is not None:
                description = scene_analyzer.maybe_analyze(frame, time.monotonic())
                if description is not None:
                    log(f"  VISION: {description}")

            # ---- LLM STRATEGY ADVISOR ----
            # Every ~20s the local model sees the semantic scene summary
            # plus the run's counters and picks a strategy. The scripted
            # reflexes stay in control of every wheel movement; the
            # strategy only shifts decision-ladder parameters.
            if advisor is not None and advisor.available:
                scene_bits = []
                if (
                    scene_analyzer is not None
                    and scene_analyzer.last_description
                ):
                    scene_bits.append(f"camera view: {scene_analyzer.last_description}")
                if floor_map is not None:
                    ahead, off, cl, cr = floor_map
                    side = "right" if off > 5 else "left" if off < -5 else "centered"
                    scene_bits.append(
                        f"obstacle {ahead:.0f}cm ahead, {abs(off):.0f}cm {side}"
                    )
                    scene_bits.append(f"clearance {cl:.0f}cm left / {cr:.0f}cm right")
                else:
                    scene_bits.append("no obstacle in camera band")
                if wall_angle is not None:
                    scene_bits.append(f"wall direction {wall_angle}deg")
                if motion_detector.ready:
                    scene_bits.append(
                        f"motion {motion_pct}%"
                        + (" (person/pet)" if motion_pct >= 8 else " (static)")
                    )
                scene_bits.append(
                    f"front sensors us={status.get('ultrasonicCm', '?') if status else '?'}cm "
                    f"tof={status.get('tofCm', '?') if status else '?'}cm"
                )
                # Dead-reckoned pose from the occupancy map: gives the
                # strategy LLM spatial context ("I am 2m from home").
                scene_bits.append(f"pose {occ_map.describe()}")
                scene_bits.append(f"coverage {coverage.describe()}")
                stats_line = (
                    f"forwards={total_forward} avoids={total_avoid} "
                    f"escapes={total_corner_escapes} revisits="
                    f"{sift_recognizer.visits_to_current()}"
                )
                advisor.maybe_advise("; ".join(scene_bits), stats_line)
                advisor.apply(args, conservative=args.conservative)
            # Track the previous frame for the next cycle's diff. The live
            # frame is renamed or deleted later, so copy it to a stable path.
            if frame:
                prev_keep = out_dir / "tmp-prev.jpg"
                try:
                    import shutil as _shutil

                    _shutil.copyfile(frame, prev_keep)
                    prev_frame_path = prev_keep
                except OSError:
                    prev_frame_path = None
            else:
                prev_frame_path = None

            # Adaptive link profile: step framesize/quality to match the
            # radio and pipeline conditions. Hysteresis inside prevents
            # thrashing on a single slow frame.
            if status is not None:
                link.update(
                    status.get("rssi"),
                    frame_ms,
                    frame_bytes,
                )

            # ---- LIVE OBJECT DETECTION (secondary priority) ----
            # People and animals get a randomised LCD greeting, and the
            # camera looks up at them. Runs on the full frame, not the floor
            # band, because faces and bodies sit in the upper half.
            #
            # Detection runs on every captured frame; greeting cooldowns
            # prevent repeat announcements for a subject that stays in view.
            #
            # LED COURTESY: the adaptive lighting can push the LED to 200/255
            # at night. Pointing a camera with that LED up at someone's face
            # is blinding, so the LED is dimmed BEFORE the servo lifts, then
            # restored after the look-up completes.
            detection_cycle += 1
            if frame and greeter.available and detection_cycle % GREETING_EVERY_N_CYCLES == 0:
                hits = greeter.detect(frame)
                if hits:
                    greeted = greeter.maybe_greet(hits, time.monotonic(), set_lcd_greeting)

                    # Look up at the subject when the detection sits above
                    # the floor band — that means a face or body, not paws on
                    # the floor. Only while greeting (cooldown-gated) so the
                    # robot does not stop exploring to stare.
                    if greeted is not None:
                        best = max(hits, key=lambda h: h[1])
                        name, conf, (x1, y1, x2, y2) = best
                        # Seed the CAMShift tracker so the next few frames
                        # follow the subject without re-running YOLO.
                        subject_tracker.start(frame, (x1, y1, x2, y2))
                        # The floor band occupies y 55-80% of the frame. A
                        # subject whose centre is above 55% is worth a look.
                        # y-coordinates are pixels; recompute from the image.
                        try:
                            from PIL import Image as _Img

                            with _Img.open(frame) as _im:
                                _fw, _fh = _im.size
                            subject_cy = (y1 + y2) / 2.0
                            if subject_cy < _fh * 0.55:
                                # Dim the LED first: courtesy for the human
                                # or pet about to be looked at.
                                if flash_level > 40:
                                    send("flash", 40)
                                    time.sleep(0.3)
                                # Lift the camera to face height. The servo
                                # range is 10-170 with 90 straight ahead;
                                # 120-135 looks up at a standing adult from
                                # chassis height.
                                send("servo", 125)
                                time.sleep(0.6)
                                log(f"  LOOK UP: {name} at y{int(subject_cy)}/{_fh}")
                                # Hold the gaze briefly, then return to the
                                # floor view and restore the LED.
                                time.sleep(1.2)
                                send("servo", args.servo_center)
                                if flash_level > 0:
                                    send("flash", flash_level)
                                time.sleep(0.4)
                        except Exception:
                            pass

                # ---- ULTRASONIC-TRIGGERED LOOK-UP ----
                # Close-range subjects (under ~1 m) often show the camera
                # only feet or a partial leg — not enough for YOLO at the
                # normal 0.5 threshold. But the ultrasonic sees them
                # perfectly: a solid echo at person-distance means something
                # is physically there. When that happens and the camera found
                # nothing, lift the servo for one frame and re-detect with a
                # lower confidence floor: the ultrasonic already confirmed
                # the subject exists, so weaker visual evidence is enough.
                elif (
                    status is not None
                    and 15 <= int(status.get("ultrasonicCm", 255)) <= 100
                    and int(status.get("ultrasonicAgeMs", 2**31)) < 1500
                ):
                    # Cooldown so a person standing in front of the robot
                    # does not trigger a lift every cycle.
                    now_mono = time.monotonic()
                    if now_mono - last_us_lookup_at >= 30.0:
                        last_us_lookup_at = now_mono
                        # LED courtesy before lifting.
                        if flash_level > 40:
                            send("flash", 40)
                            time.sleep(0.3)
                        send("servo", 125)
                        time.sleep(0.6)
                        probe = grab("uslookup")
                        if probe:
                            probe_hits = greeter.detect(probe, confidence=0.35)
                            if probe_hits:
                                greeted = greeter.maybe_greet(
                                    probe_hits, now_mono, set_lcd_greeting
                                )
                                if greeted:
                                    best = max(probe_hits, key=lambda h: h[1])
                                    log(
                                        f"  LOOK UP (us-triggered): {best[0]} "
                                        f"({best[1]:.2f})"
                                    )
                                    time.sleep(1.2)
                            probe.unlink(missing_ok=True)
                        send("servo", args.servo_center)
                        if flash_level > 0:
                            send("flash", flash_level)
                        time.sleep(0.4)

                # ---- CAMSHIFT SUBJECT TRACKING ----
                # Follow a greeted subject for a few frames after the
                # greeting. The tracker was seeded from the YOLO box; each
                # frame advances it cheaply. The center is logged so the
                # run log shows the subject's movement.
                if subject_tracker.track_window is not None and frame:
                    center = subject_tracker.update(frame)
                    if center is not None:
                        log(
                            f"  TRACK: subject at ({center[0]:.0f}, "
                            f"{center[1]:.0f}) frame "
                            f"{subject_tracker.frames_tracked}/{CAMSHIFT_TRACK_FRAMES}"
                        )
                    else:
                        log("  TRACK: subject lost; resuming exploration")

            us_cm = int(status.get("ultrasonicCm", -1)) if status else -1
            us_age = age_ms(status.get("ultrasonicAgeMs")) if status else -1
            tof_cm = int(status.get("tofCm", -1)) if status else -1
            tof_age = age_ms(status.get("tofAgeMs")) if status else -1

            cam_blocked = False
            cam_detail = "no frame"
            if band:
                cam_blocked = model.blocked(band)
                cam_detail = f"e{band['edge_pct']}/s{band['std']}/n{band['near_far']}"
                # CONFIDENCE GATE: when the clusters have converged the vote
                # is noise, not evidence. Suppress the veto and let the
                # distance sensors rule — a converged model cannot tell wall
                # from floor, so its opinion carries no information. (0942
                # session-2: converged centroids produced a veto that blocked
                # the only escape route with 50 cm open ahead.)
                sep = model.separation()
                if cam_blocked and sep is not None and sep < MIN_SEPARATION:
                    cam_blocked = False
                    cam_detail += f" sep={sep:.2f}<min (converged, ignored)"

            # ---- SENSOR VALIDITY ----
            tof_valid = tof_cm >= 0 and 0 <= tof_age < 1000
            tof_present = tof_age >= 0 and tof_age < 1000

            # ---- STUCK-TOF DETECTOR ----
            # A wedged ToF reads the SAME distance regardless of heading.
            # MEASURED (2026-12-22): during a corner-orbit intervention the
            # ToF read exactly 20 cm through a full 360-degree rotation while
            # the ultrasonic varied 81-96 cm — the ToF was seeing the floor
            # at its mounting angle, not an obstacle. The decision ladder
            # trusts tof < floor unconditionally, so a stuck ToF makes every
            # direction look blocked and the robot orbits forever.
            #
            # Detection: track the last N distinct ToF values. If the reading
            # has not changed at all while the ultrasonic HAS varied, the ToF
            # is wedged — ignore it and fall back to ultrasonic + camera.
            if tof_valid:
                if tof_history and tof_history[-1] != tof_cm:
                    tof_history.append(tof_cm)
                    if len(tof_history) > 8:
                        tof_history = tof_history[-8:]
                elif not tof_history:
                    tof_history.append(tof_cm)
                # Count how many consecutive identical readings.
                if len(tof_history) >= 2 and tof_history[-1] == tof_history[-2]:
                    tof_stuck_streak += 1
                else:
                    tof_stuck_streak = 0
                # 10 identical readings (~20 s at cycle rate) while the
                # ultrasonic shows variance = wedged.
                if tof_stuck_streak >= 10 and us_valid and len(us_history) >= 2:
                    if max(us_history) - min(us_history) >= 5:
                        if not tof_stuck_flagged:
                            log(
                                f"  TOF STUCK: read {tof_cm}cm x{tof_stuck_streak} "
                                f"while us varied {min(us_history)}-{max(us_history)}; ignoring ToF"
                            )
                            tof_stuck_flagged = True
                        tof_valid = False
                        tof_present = False
                        tof_stuck_ignored += 1
                elif tof_stuck_streak == 0 and tof_stuck_flagged:
                    # Reading changed again — ToF recovered.
                    log("  TOF STUCK: recovered, trusting ToF again")
                    tof_stuck_flagged = False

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

            # Occupancy map ray: cast from the freshest valid reading.
            if tof_valid and 0 <= tof_cm < 255:
                occ_map.add_ray(tof_cm)
            elif us_valid and 0 <= us_median < 255:
                occ_map.add_ray(us_median)

            # ---- SIDE AWARENESS ----
            # Shadow-aware: a flank brightness drop alone is ambiguous — a
            # shadow is dark AND smooth, a real obstacle is dark AND busy
            # (edges, texture). The 1115 run measured 39 refused reverses
            # where flank shadows (not obstacles) blocked every escape.
            # When the flank region's edge density is LOW (smooth), the
            # drop is a shadow: keep the warning but do not let it veto
            # reverses. The band's per-third edge density is computed in
            # measure_floor_band's OpenCV path via the flank_edge helper.
            side_left = side_right = False
            side_detail = ""
            if band:
                left_drop = (band["mean"] - band["left_mean"]) - base_left_drop
                right_drop = (band["mean"] - band["right_mean"]) - base_right_drop
                side_left = left_drop >= args.side_drop_threshold
                side_right = right_drop >= args.side_drop_threshold
                # Shadow test: a real intruding obstacle raises the flank's
                # edge density above the band's own (busy silhouette vs
                # smooth floor). A shadow lowers brightness without adding
                # edges. Flank edge stats come from the frame's Canny map.
                if (side_left or side_right) and frame is not None:
                    shadow = flank_is_shadow(frame, side_left, side_right)
                    if shadow == "L":
                        side_left = False
                    elif shadow == "R":
                        side_right = False
                    elif shadow == "LR":
                        side_left = side_right = False
                    if shadow:
                        side_detail += " shadow-filtered"
                if side_left or side_right:
                    side_detail = ("L" if side_left else "") + ("R" if side_right else "")

            # ---- DECIDE ----
            front_cm = -1
            if tof_valid and tof_cm < 255:
                front_cm = tof_cm
            elif us_valid and us_median < 255:
                front_cm = us_median

            # Ground-truth avoid: a distance sensor (not the camera) says
            # something is physically ahead. This is the trusted label for
            # block learning — the camera's own veto cannot bootstrap a
            # stale model into a new lighting (chicken-and-egg: rebased
            # models rarely veto, so gating block learning on cam_blocked
            # would never re-learn blocks in the new lighting).
            sensor_avoid = False
            # MOTOR COOLDOWN: the chassis is stalled and the driver is hot.
            # No motor commands — analyze with the camera instead (servo
            # sweep + frame analysis), and wait out the cooldown. The
            # cooldown clears early if the front opens up (something moved
            # away) or the scene changes (someone repositioned the robot).
            if elapsed < motor_cooldown_until:
                front_open = front_cm < 0 or front_cm >= args.ultrasonic_floor_cm * 1.5
                if front_open and scene_diff >= LEARNING_DIFF_MIN:
                    motor_cooldown_until = -1.0
                    stall_streak_motor = 0
                    log("  MOTOR PROTECTION: situation changed, cooldown lifted")
                else:
                    action, reason, thought = (
                        "cooldown", "motor cooldown", "driver cooling"
                    )
            # LLM strategy "wait": hold position entirely (person/pet in
            # the area per the advisor's judgment). Distance sensors still
            # guard against anything approaching.
            elif advisor is not None and advisor.strategy == "wait":
                action, reason, thought = "wait", "LLM: wait", "holding"
            elif not tof_valid and not us_valid:
                action, reason, thought = "stop", "no distance sensor", "sensors blind"
            elif tof_valid and tof_cm < args.ultrasonic_floor_cm:
                # TIER-3 MOVING-OBSTACLE WAIT: when the band shows strong
                # motion while the ROBOT IS STATIONARY, the obstacle ahead
                # is probably a person or pet that will move on. Ego-motion
                # (the robot's own driving) also lights up MOG2, so the
                # check only runs when the last odometry update saw no
                # rotation — i.e. the robot is standing still and something
                # in the view is moving anyway.
                if (
                    motion_detector.ready
                    and motion_pct >= 8.0
                    and not robot_moved
                    and elapsed - last_motion_wait_at >= 20
                ):
                    last_motion_wait_at = elapsed
                    log(f"  MOTION: {motion_pct}% of band moving; waiting")
                    action, reason, thought = (
                        "wait", f"moving obstacle {motion_pct}%", "waiting"
                    )
                else:
                    action, reason, thought = "avoid", f"tof {tof_cm}cm", f"tof {tof_cm}cm"
                    sensor_avoid = True
            elif us_valid and us_median < args.ultrasonic_floor_cm:
                action, reason, thought = "avoid", f"us {us_median}cm", f"us {us_median}cm"
                sensor_avoid = True
            elif cam_blocked:
                # CAMERA VETO: both distance sensors report clear but the
                # floor band looks blocked. Absorbing obstacles (rope posts,
                # pet fur) swallow the ultrasonic echo and sit under the ToF's
                # range gate; the camera is the only sensor that sees them.
                action, reason, thought = "avoid", f"cam veto {cam_detail}", "cam blocked"
            elif front_cm >= 0 and front_cm < args.slow_approach_cm:
                # NEAR-FIELD CHECK: something is inside the slow-approach
                # range but outside the avoid threshold — the band at servo
                # 42 sees 30-80 cm out, so a close obstacle can hide below
                # it. Tilt down and look before committing to a forward.
                # Only when the model is trustworthy (well-separated); a
                # converged model's vote is noise. Throttled: the check
                # costs ~2.5 s (two servo moves + captures), so it runs at
                # most once every 15 s, not on every cycle.
                if elapsed - last_near_check_at >= 15:
                    last_near_check_at = elapsed
                    near_blk, near_detail = near_field_blocked()
                    if near_blk:
                        action, reason, thought = (
                            "avoid", f"near field {near_detail}", "close obstacle"
                        )
                    else:
                        action, reason, thought = "forward", f"near clear {front_cm}cm", "slow"
                else:
                    action, reason, thought = "forward", f"slow {front_cm}cm", "slow"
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
                    # Narrow gap ONLY matters when something is ahead to
                    # squeeze past. With the front open (both distance
                    # sensors clear and the camera not vetoing), driving on
                    # is correct — the 0935 intervention measured 85-102 cm
                    # clear ahead while both flanks read shadowed, and the
                    # both-sides veto trapped the robot in a corner-orbit
                    # (22 forwards alongside the shadows, then 35 refused
                    # reverses). The flanks are a warning about the SIDES,
                    # not a reason to stop making progress.
                    if front_cm >= 0 and front_cm < args.slow_approach_cm:
                        action, reason, thought = (
                            "avoid", f"both sides {side_detail}", "narrow gap"
                        )
                    else:
                        thought = f"flanks {side_detail}, front open"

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

                # CRUISE MODE: drive CONTINUOUSLY in small verified increments
                # instead of one stop-start burst. Two tiers:
                #
                # OPEN cruise: front wide open (well beyond slow-approach on
                #   both sensors, camera clear, no flank intrusion). 250ms
                #   increments, up to 12 per cycle (~3m).
                #
                # TIGHT cruise: front merely CLEAR (beyond the avoid
                #   threshold) with at most ONE flank shadowed — the
                #   cluttered-room case. The robot creeps through narrow
                #   gaps continuously instead of stop-starting every burst:
                #   150ms increments, stop threshold raised to
                #   slow-approach range (stops earlier), max 6 increments,
                #   and a mid-cruise camera frame re-checks the band so a
                #   camera-only obstacle still stops it.
                #
                # Both tiers stop the instant a sensor reading crosses the
                # threshold, and a lost /status stops the cruise (never
                # drive blind).
                open_cruise = (
                    action == "forward"
                    and front_cm >= args.slow_approach_cm * 1.2
                    and not side_left
                    and not side_right
                    and not cam_blocked
                )
                tight_cruise = (
                    action == "forward"
                    and not open_cruise
                    and front_cm >= args.ultrasonic_floor_cm
                    and (not side_left or not side_right)   # at most one flank
                )
                if open_cruise or tight_cruise:
                    if open_cruise:
                        inc_s, max_steps, stop_at = 0.25, 12, args.ultrasonic_floor_cm
                    else:
                        inc_s, max_steps, stop_at = 0.15, 6, args.slow_approach_cm
                    cruise_steps = 0
                    while cruise_steps < max_steps:
                        send("car", 1)
                        time.sleep(inc_s)
                        # Mid-cruise sensor check: stop the instant anything
                        # comes inside the tier's stop threshold.
                        chk = bobby.get_status()
                        if chk is None:
                            break   # lost the robot: stop cruising
                        c_us = int(chk.get("ultrasonicCm", -1))
                        c_tof = int(chk.get("tofCm", -1))
                        c_us_age = age_ms(chk.get("ultrasonicAgeMs"))
                        c_tof_age = age_ms(chk.get("tofAgeMs"))
                        c_us_ok = 0 <= c_us < 255 and 0 <= c_us_age < 1500
                        c_tof_ok = 0 <= c_tof < 255 and 0 <= c_tof_age < 1000
                        if (c_us_ok and c_us < stop_at) or (
                            c_tof_ok and c_tof < stop_at
                        ):
                            send("car", 3)
                            log(
                                f"  CRUISE {'tight' if tight_cruise else 'open'}: "
                                f"stopped at us={c_us} tof={c_tof}"
                            )
                            break
                        # Tight cruise: mid-cruise camera re-check every 3rd
                        # increment. The distance sensors can miss absorbing
                        # obstacles; the band vote catches them.
                        if tight_cruise and cruise_steps % 3 == 2:
                            cf = grab("cruise")
                            if cf:
                                cb = measure_floor_band(cf, floor_hist)
                                cf.unlink(missing_ok=True)
                                if cb:
                                    sep = model.separation()
                                    c_blk = (
                                        model.blocked(cb)
                                        if sep is None or sep >= MIN_SEPARATION
                                        else False
                                    )
                                    if c_blk:
                                        send("car", 3)
                                        log("  CRUISE tight: camera veto, stopped")
                                        break
                        # TTC BRAKE: optical-flow divergence says the scene
                        # is expanding fast (approaching something) while a
                        # distance sensor confirms it is close. The ToF is
                        # flaky on this robot; this is an independent brake
                        # that works even when the ToF times out.
                        if (
                            odometer.last_divergence >= TTC_DIVERGENCE_BRAKE
                            and (
                                (c_us_ok and c_us < TTC_BRAKE_RANGE_CM)
                                or (c_tof_ok and c_tof < TTC_BRAKE_RANGE_CM)
                            )
                        ):
                            send("car", 3)
                            log(
                                f"  TTC BRAKE: divergence "
                                f"{odometer.last_divergence:.1f} at "
                                f"us={c_us} tof={c_tof}"
                            )
                            break
                        if cruise_steps == 5 and open_cruise:
                            log("  CRUISE: open corridor, driving through")
                        if cruise_steps == 2 and tight_cruise:
                            log("  CRUISE tight: creeping through gap")
                        cruise_steps += 1
                    send("car", 3)
                    time.sleep(0.2)
                    total_forward += 1
                    if cruise_steps >= max_steps:
                        log(
                            f"  CRUISE {'tight' if tight_cruise else 'open'}: "
                            f"traversed {cruise_steps} increments"
                        )
                    last_forward_escape_reset = total_corner_escapes
                    if action == "forward":
                        last_leave_area_reset = total_corner_escapes
                    # Cruise frames are confirmed clear: learn from them.
                    if band and scene_diff >= LEARNING_DIFF_MIN:
                        model.update(
                            "clear",
                            band["edge_pct"],
                            band["std"],
                            band["mean"],
                            band.get("canny_pct"),
                            band.get("bimodality"),
                        )
                    continue

                send("car", 1)
                time.sleep(burst / 1000.0)
                send("car", 3)
                time.sleep(0.2)
                total_forward += 1
                # A successful forward resets the corner-escape escalation:
                # the previous escape worked, so the next trap starts gentle.
                last_forward_escape_reset = total_corner_escapes
                # Sustained progress also resets the leave-area bias: the
                # robot is genuinely exploring again, not circling back.
                # Only forwards OUTSIDE the escape's own drive-out count —
                # those are part of the escape, not progress away from it.
                if action == "forward":
                    last_leave_area_reset = total_corner_escapes

                # LEARN: the PRE-MOVE band is a confirmed "clear" example —
                # both distance sensors reported open floor, the camera did
                # not veto, and the drive succeeded. The post-move frame is
                # NOT used for labelling: self-labelling it with the model's
                # own vote is circular (a rebased model can label a real
                # obstacle view "clear" and poison the cluster), and the
                # post-move frame is what the NEXT cycle's decision sees
                # anyway. Gated on scene change: learning from a frame
                # identical to the last one adds no information.
                if band and scene_diff >= LEARNING_DIFF_MIN:
                    model.update(
                        "clear",
                        band["edge_pct"],
                        band["std"],
                        band["mean"],
                        band.get("canny_pct"),
                        band.get("bimodality"),
                    )
                    # Confirmed-clear frames also train the floor-color
                    # histogram, so it keeps adapting as the robot moves
                    # between lighting conditions.
                    if floor_hist is not None:
                        try:
                            img = Image.open(frame).convert("RGB")
                            a = np.asarray(img, dtype=np.float32)
                            hh, ww = a.shape[0], a.shape[1]
                            band_bgr = np.clip(
                                a[int(hh * 0.55):int(hh * 0.80),
                                  int(ww * 0.15):int(ww * 0.85), ::-1],
                                0, 255,
                            ).astype(np.uint8)
                            floor_hist.update(band_bgr)
                        except Exception:
                            pass

                # Post-move frame: still useful for the floor histogram when
                # the pre-move band was clear (more clear-floor colour
                # coverage), but never for cluster labelling.
                after = grab("after")
                if after:
                    after_band = measure_floor_band(after, floor_hist)
                    if after_band and floor_hist is not None:
                        try:
                            img = Image.open(after).convert("RGB")
                            a = np.asarray(img, dtype=np.float32)
                            hh, ww = a.shape[0], a.shape[1]
                            band_bgr = np.clip(
                                a[int(hh * 0.55):int(hh * 0.80),
                                  int(ww * 0.15):int(ww * 0.85), ::-1],
                                0, 255,
                            ).astype(np.uint8)
                            floor_hist.update(band_bgr)
                        except Exception:
                            pass
                    after.unlink(missing_ok=True)

            elif action == "unstuck":
                set_lcd_if_changed("UNSTUCK", thought)
                log(f"  UNSTUCK: no movement for {stuck_streak} bursts, escalating")
                total_unstuck += 1
                level = total_unstuck % 4
                send("speed", 180)
                if level == 0:
                    safe_reverse(600, side_left, side_right, front_cm)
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
                    safe_reverse(900, side_left, side_right, front_cm)
                    send("car", 15)
                    time.sleep(0.9)
                    send("car", 3)
                send("speed", args.speed)
                time.sleep(0.3)
                stuck_streak = 0
                last_move_tof = None
                last_move_us = None

            elif action == "cooldown":
                # Motor protection: the chassis is stalled and the driver
                # needs to cool. NO motor commands — instead, analyze the
                # surroundings with the camera (servo sweep, no chassis
                # motion) so the time is productive, and wait out the
                # cooldown. The decision ladder re-checks every cycle and
                # lifts the cooldown early if the situation changes.
                set_lcd_if_changed("COOL   ", thought)
                send("car", 3)
                sweep = servo_sweep()
                blocked = [s for s in sweep if s["blocked"]]
                if blocked:
                    log(
                        "  COOLDOWN sweep: "
                        + " ".join(f"X{s['angle']}" for s in blocked)
                        + " blocked"
                    )
                time.sleep(2.0)

            elif action == "wait":
                # Moving obstacle (person/pet) in the way: hold position a
                # few seconds and re-assess. It will likely move on; evading
                # into an unknown flank is the worse outcome.
                set_lcd_if_changed("WAIT   ", thought)
                send("car", 3)
                time.sleep(3.0)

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

                # GAP ANALYSIS: before turning blindly, check whether the
                # blockage is a WALL (full-width) or a PARTIAL obstacle
                # with a drivable gap. The corner-trap failure mode is
                # turning away from an open gap: the distance transform
                # only measures clearance, not whether a gap exists.
                #
                # COOLDOWN: the 1150 run measured 163 gap-steers against
                # 209 forwards — the gap-steer fired on nearly every avoid
                # and dominated the action mix. A gap-steer needs time to
                # take effect (turn + drive + re-perceive ~2s); steering
                # again immediately re-reads the same pre-steer frame and
                # thrashes. One steer per cooldown window; the normal
                # avoid (reverse + turn) handles a persistent blockage.
                gap_result = None
                if (elapsed - last_gap_steer_at) >= GAP_STEER_COOLDOWN_SEC:
                    gap_result = gap_finder.analyze(frame, floor_hist) if frame else None
                if gap_result is not None:
                    kind, payload = gap_result
                    if kind == "gap":
                        gap_side, gap_width, gap_cm, drivable = payload
                        log(
                            f"  GAP: {gap_side} side open "
                            f"(width {gap_width:.0%} of band, ~{gap_cm}cm; "
                            f"{'drivable' if drivable else 'too narrow for 17cm span'}); "
                            f"{'steering into it' if drivable else 'treating as blocked'}"
                        )
                        if not drivable:
                            # The gap cannot fit the robot; fall through to
                            # the normal avoid (reverse + turn) instead of
                            # wedging the chassis into a slot.
                            pass
                        else:
                            # Steer toward the gap instead of the blind turn:
                            # a short turn toward the gap, then a short drive.
                            turn = "10" if gap_side == "R" else "15"
                            send("car", turn)
                            time.sleep(args.spin_ms * 0.8 / 1000.0)
                            send("car", 3)
                            time.sleep(0.2)
                            send("car", 1)
                            time.sleep(args.burst_ms / 1000.0)
                            send("car", 3)
                            time.sleep(0.2)
                            total_forward += 1
                            total_steer += 1
                            last_gap_steer_at = elapsed
                            last_forward_escape_reset = total_corner_escapes
                            continue
                    elif kind == "wall":
                        _n, blocked_frac = payload
                        log(f"  WALL: full-width blockage ({blocked_frac:.0%})")

                # LEARN: record a blocked example when a DISTANCE SENSOR
                # (ground truth) confirmed something ahead AND the scene
                # actually changed since the last learning frame.
                #
                # The old gate (camera's own veto) could not bootstrap a
                # stale model into new lighting: after a rebase the camera
                # rarely vetoes, so block samples were never learned and the
                # block cluster stayed frozen in the old scene's features.
                # Distance-sensor avoids are the ground truth the camera
                # should be learning to predict.
                #
                # The scene-diff condition stops a stationary robot in a
                # trap from flooding the block cluster with near-identical
                # frames of the same wall — 68 such samples during the 0836
                # corner-orbit dragged the block centroid over the scene's
                # real features until everything read blocked.
                if band and sensor_avoid and scene_diff >= LEARNING_DIFF_MIN:
                    model.update(
                        "block",
                        band["edge_pct"],
                        band["std"],
                        band["mean"],
                        band.get("canny_pct"),
                        band.get("bimodality"),
                    )

                reversed_ok = safe_reverse(args.reverse_ms, side_left, side_right, front_cm)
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
                # ESCALATION: consecutive escapes grow the reverse and the
                # turn. The first escape tries the gentle maneuver; if the
                # robot is STILL trapped (another escape fires soon after),
                # each subsequent escape backs out further and turns wider,
                # because the previous amount demonstrably did not clear the
                # trap. The streak resets once a forward move succeeds.
                #
                # LEAVE-AREA BIAS: the 1257/1320/1330 runs showed the robot
                # escaping a tight spot correctly, then navigating straight
                # back into it — 6 escapes in 5 minutes, all in the same
                # corner, until the supervisor intervened. The escape itself
                # works; the problem is it only moves ~250 ms away. When
                # escapes keep firing without sustained forward progress
                # between them, the drive-out becomes a LONG burst (4x) so
                # the robot actually leaves the area. Progress resets it.
                corner_trapped = (
                    total_rear_blocked >= 6
                    and (total_avoid - last_corner_escape_at) >= 6
                ) or (orbit_streak >= 8 and total_avoid - last_corner_escape_at >= 3)
                if corner_trapped:
                    # Escalation level: how many escapes since the last
                    # successful forward move.
                    escape_level = min(total_corner_escapes - last_forward_escape_reset, 5)
                    reverse_ms = 900 + escape_level * 600   # 0.9s .. 3.9s
                    turn_ms = args.spin_ms * (4.0 + escape_level * 1.5)  # wider each time
                    # Leave-area: 3+ escapes without sustained progress
                    # between them means the robot keeps returning to the
                    # same spot. Drive out 4x the normal burst.
                    leave_area = (total_corner_escapes - last_leave_area_reset) >= 3
                    drive_out_ms = args.burst_ms * (4.0 if leave_area else 1.0)

                    log(
                        f"  CORNER TRAP: {total_rear_blocked} refused reverses; "
                        f"decisive escape lvl{escape_level} "
                        f"(rev {reverse_ms}ms, turn {int(turn_ms)}ms)"
                    )
                    # Back out when the front is genuinely close (backing
                    # away from the visible hazard) OR when the sensors are
                    # BLIND (front_cm < 0): in a weak-WiFi pocket the /status
                    # polls time out, sensors read stale, and front_cm stays
                    # -1 — the 1039 trap showed the escape then turning in
                    # place inside the pocket with no way out. A bounded
                    # reverse is the only escape from a pocket when every
                    # readable heading is blocked. When the front is OPEN
                    # (orbit-triggered case), reversing is blind into the
                    # shadowed flanks — turn in place instead.
                    if front_cm < 0 or front_cm < args.ultrasonic_floor_cm:
                        # Reverse gently (capped at 150) and PULSED: the rear
                        # is unobserved, and the escape reverse is the longest
                        # one the robot makes (up to 3.9 s). Short pulses with
                        # stops between them keep the momentum low so the
                        # robot creeps back instead of bumping whatever is
                        # behind it.
                        send("speed", min(args.speed, 150))
                        remaining = reverse_ms
                        while remaining > 0:
                            pulse = min(300, remaining)
                            send("car", 5)
                            time.sleep(pulse / 1000.0)
                            send("car", 3)
                            remaining -= pulse
                            if remaining > 0:
                                time.sleep(0.15)
                        send("speed", args.speed)
                        time.sleep(0.3)

                    # TURN SEARCH: try successive turn amounts in ONE
                    # direction until the drive-out check passes. The old
                    # alternating-direction escape oscillated between the
                    # same two blocked headings (measured 1012: right-turn
                    # escape vetoed, left-turn escape vetoed, repeat —
                    # 6 escapes, zero net progress). Within one escape the
                    # robot keeps turning the SAME way with a growing
                    # amount, sweeping the heading like a radar until an
                    # open direction is found. Direction flips only between
                    # escapes, so a persistent trap is approached from both
                    # sides across escapes.
                    #
                    # TIER-3 ESCAPE PLANNER: the distance transform picks
                    # the first turn direction from the CURRENT frame's
                    # clearance field — the side with more open space —
                    # instead of the blind parity flip. Falls back to the
                    # parity flip when the frame is unusable or balanced.
                    base_turn = "2" if total_corner_escapes % 2 == 0 else "4"
                    # Coverage bias: prefer turning toward less-visited
                    # sectors when the escape planner has no opinion.
                    if frame is not None:
                        plan_dir, plan_detail = escape_planner.plan(frame, floor_hist)
                        if plan_dir == "L":
                            base_turn = "4"
                            log(f"  escape plan: turn left ({plan_detail})")
                        elif plan_dir == "R":
                            base_turn = "2"
                            log(f"  escape plan: turn right ({plan_detail})")
                        else:
                            prefer_left = coverage.prefer_left(occ_map)
                            if prefer_left is True:
                                base_turn = "4"
                            elif prefer_left is False:
                                base_turn = "2"
                    escaped = False
                    for attempt in range(4):
                        turn_amt = turn_ms * (1.0 + attempt * 0.5)
                        action_pending_maneuver = True
                        odometer.reset()
                        if status is not None and status.get("motorSpeed") is not None:
                            # Asymmetric pivot: outer wheels fast, inner
                            # slow — tighter than a symmetric spin. Inner
                            # speed stays >= 150: below that the new motors
                            # stall and the pivot becomes a stop.
                            if base_turn == "2":
                                send("motorgroup", "5,200")   # left fast
                                send("motorgroup", "10,150")  # right slow
                            else:
                                send("motorgroup", "5,150")   # left slow
                                send("motorgroup", "10,200")  # right fast
                        send("car", base_turn)
                        time.sleep(turn_amt / 1000.0)
                        send("car", 3)
                        if status is not None and status.get("motorSpeed") is not None:
                            send("motorgroup", "15,255")  # restore symmetric
                        time.sleep(0.4)

                        # Re-verify with fresh sensors before driving out:
                        # front_cm was measured BEFORE the reverse+turn and
                        # the heading has changed. The near-field camera
                        # check catches the 0-30 cm zone below the band.
                        post = bobby.get_status()
                        post_us = int(post.get("ultrasonicCm", -1)) if post else -1
                        post_tof = int(post.get("tofCm", -1)) if post else -1
                        if post is None:
                            # Unreachable: cannot verify, but the robot just
                            # turned away from a blocked heading and the
                            # drive is a short burst — better than orbiting
                            # in a weak-WiFi pocket where every check times
                            # out (1039: 4 turns, all "blocked" by timeouts).
                            log(
                                f"  escape turn {attempt + 1}/4 status "
                                f"unreachable; driving short burst"
                            )
                            send("car", 1)
                            time.sleep(args.burst_ms / 1000.0)
                            send("car", 3)
                            time.sleep(0.2)
                            escaped = True
                            break
                        if (
                            post_us >= 0 and post_us < args.ultrasonic_floor_cm
                        ) or (
                            post_tof >= 0 and post_tof < args.ultrasonic_floor_cm
                        ):
                            log(
                                f"  escape turn {attempt + 1}/4 blocked "
                                f"(us={post_us} tof={post_tof}); turning further"
                            )
                            continue
                        near_blk, near_detail = near_field_blocked()
                        if near_blk:
                            log(
                                f"  escape turn {attempt + 1}/4 near-field "
                                f"blocked ({near_detail}); turning further"
                            )
                            continue
                        # Open heading found: drive out of the trap. In
                        # leave-area mode this is a LONG burst — the point
                        # is to get away from the spot that keeps trapping
                        # the robot, not to stop 250 ms later and wander
                        # back. The sensors verified the heading is open;
                        # the next cycle re-checks and stops if needed.
                        if leave_area:
                            log(
                                f"  escape turn {attempt + 1}/4 OPEN — "
                                f"LEAVE-AREA drive {int(drive_out_ms)}ms"
                            )
                        else:
                            log(f"  escape turn {attempt + 1}/4 OPEN — drove out")
                        send("car", 1)
                        time.sleep(drive_out_ms / 1000.0)
                        send("car", 3)
                        time.sleep(0.2)
                        escaped = True
                        break
                    if not escaped:
                        log("  escape: no open heading after 4 turns")
                        # ESCALATE TO SWEEP: the fixed increments found
                        # nothing, so rotate a full circle analyzing every
                        # frame and drive out the best heading. This is the
                        # "rotate and conclude" strategy: the robot is
                        # capable of rotating (odometry-verified inside the
                        # sweep), so a complete picture of every direction
                        # beats more guessing.
                        if sweep_escape():
                            escaped = True
                    last_corner_escape_at = total_avoid
                    total_corner_escapes += 1
                else:
                    # Alternate turn direction and arc/spin so a corner is not
                    # always taken the same way — but bias the direction
                    # toward less-visited coverage sectors when they differ,
                    # so avoids accumulate into exploration rather than
                    # orbiting familiar ground.
                    prefer_left = coverage.prefer_left(occ_map)
                    if prefer_left is True:
                        use_arc, arc = True, "4"
                    elif prefer_left is False:
                        use_arc, arc = True, "2"
                    else:
                        use_arc = total_avoid % 2 == 1
                        arc = "2" if total_avoid % 4 == 1 else "4"
                    if use_arc:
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

                # Tier-1 spatial features, when the histogram is ready.
                if band and "nonfloor_pct" in band:
                    learned += (
                        f" | nf{band['nonfloor_pct']}% "
                        f"ob{band.get('obstacle_height_pct', 0)}%@{band.get('obstacle_center', 0):+.2f}"
                    )
                # Tier-3: odometry, motion, wall orientation, floor map.
                tier3 = (
                    f" rot={odometer.turn_since():+.0f}deg"
                    f" fwd={odometer.forward_cm:.0f}cm"
                )
                if motion_detector.ready:
                    tier3 += f" mot={motion_detector.motion_pct}%"
                if wall_orientation.dominant_angle_deg is not None:
                    tier3 += f" wall={wall_orientation.dominant_angle_deg}deg"
                if floor_map is not None:
                    ahead, off, cl, cr = floor_map
                    tier3 += f" obs={ahead:.0f}cm@{off:+.0f}cm L{cl:.0f}/R{cr:.0f}"
                log(
                    f"t={elapsed:5.0f}s {action:<8} {reason:<24} "
                    f"fwd={total_forward} avoid={total_avoid} steer={total_steer} "
                    f"stuck={total_unstuck} blind={total_blind} rearX={total_rear_blocked} "
                    f"corner={total_corner_escapes} usReuse={us_stale_reuse} "
                    f"tofStuck={tof_stuck_ignored} orbit={orbit_streak} | {learned}{tier3}"
                )

    except KeyboardInterrupt:
        log("interrupted by user")
    finally:
        send("car", 3)
        # Restore the RUN's speed, not a hardcoded 240. The cleanup used to
        # reset to 240 unconditionally, which the auto-learn runner's
        # speed-drift check then flagged at the next session start — every
        # session opened with a spurious "SPEED DRIFT" line and a re-apply.
        send("speed", args.speed)

        # ---- OCCUPANCY MAP ----
        # Save the map built during the run (pose + sensor rays).
        map_path = out_dir / "map.png"
        map_saved = occ_map.save_png(map_path)
        if map_saved:
            log(
                f"  MAP: saved {map_path.name} ({occ_map.describe()}; "
                f"{coverage.describe()})"
            )
        else:
            log("  MAP: could not render (no cv2 or empty grid)")

        # ---- VLM MAP READING ----
        # The vision model reads the rendered map and reports the robot's
        # situation spatially. Logged as evidence, and fed into the homing
        # plan verification so the text LLM vetoes homing when the map
        # shows the path home is blocked.
        map_assessment = None
        if scene_analyzer is not None and map_saved:
            map_assessment = scene_analyzer.analyze_map(map_path, occ_map.describe())
            if map_assessment:
                log(f"  MAP (vlm): {map_assessment}")
            else:
                log("  MAP (vlm): analysis unavailable")

        # ---- RETURN TO HOME ----
        # Dead-reckon back to the start pose, then verify with SIFT.
        # The LLM (when configured) verifies the plan first — same
        # pattern as the strategy advisor: the scripted layer computes,
        # the LLM vetoes a plan that looks wrong given the context.
        if args.return_home and home_nav.home_captured:
            plan = home_nav.plan(occ_map)
            log(
                f"  HOME: plan turn {plan['turn_deg']:+.0f}deg, "
                f"drive {plan['distance_m']:.2f}m "
                f"(bearing {plan['bearing_deg']:+.0f}deg)"
            )
            # LLM verification of the plan. Short drives skip the veto:
            # below 30cm the SIFT verification alone is the safeguard, and
            # the LLM veto added nothing but false rejections (measured
            # 1500-gemma: a 0.14m return was vetoed despite being safe).
            proceed = True
            if (
                home_nav.advisor is not None
                and home_nav.advisor.available
                and plan["distance_m"] > 0.30
            ):
                try:
                    import requests as _r

                    map_context = (
                        f" VLM map reading: {map_assessment}."
                        if map_assessment
                        else ""
                    )
                    prompt = (
                        f"Robot homing plan check. The robot's odometry "
                        f"computed: turn {plan['turn_deg']:+.0f} degrees, then "
                        f"drive {plan['distance_m']:.2f} m to return to its "
                        f"start position. Pose: {occ_map.describe()}.{map_context} "
                        f"Reply yes if the plan is safe to execute, or no."
                    )
                    if args.llm_strategy.startswith("qwen3"):
                        prompt += "\n/no_think"
                    r = _r.post(
                        "http://localhost:11434/api/generate",
                        json={
                            "model": args.llm_strategy,
                            "prompt": prompt,
                            "stream": False,
                            "keep_alive": -1,
                            "think": False,
                            "format": {"type": "string", "enum": ["yes", "no"]},
                            "options": {"temperature": 0.2, "num_predict": 8},
                        },
                        timeout=30,
                    )
                    answer = r.json().get("response", "").strip().strip('"').lower()
                    if answer.startswith("no"):
                        proceed = False
                        log("  HOME: plan REJECTED by llm; skipping homing")
                    else:
                        log("  HOME: plan verified by llm")
                except Exception:
                    log("  HOME: llm unreachable; proceeding on computed plan")

            if proceed and plan["distance_m"] > 0.05:
                set_lcd("HOME   ", "returning")
                # Turn to the home bearing. ~0.2 deg per ms at speed 150.
                turn_ms = abs(plan["turn_deg"]) / 0.2
                if turn_ms > 50:
                    direction = "2" if plan["turn_deg"] > 0 else "4"
                    send("car", direction)
                    time.sleep(min(turn_ms, 2000) / 1000.0)
                    send("car", 3)
                    time.sleep(0.4)
                # Drive the estimated distance in short bursts, stopping
                # if the front sensor reports an obstacle.
                remaining_cm = plan["distance_m"] * 100.0
                send("speed", min(args.speed, 150))
                while remaining_cm > 5:
                    chk = bobby.get_status()
                    front = 255
                    if chk:
                        us_h = int(chk.get("ultrasonicCm", 255))
                        tof_h = int(chk.get("tofCm", 255))
                        candidates = [x for x in (us_h, tof_h) if 0 <= x < 255]
                        front = min(candidates) if candidates else 255
                    if front < args.ultrasonic_floor_cm:
                        log(f"  HOME: obstacle at {front}cm; stopping homing")
                        break
                    step = min(20.0, remaining_cm)
                    send("car", 1)
                    time.sleep(0.15)
                    send("car", 3)
                    remaining_cm -= step
                    time.sleep(0.1)
                send("speed", args.speed)
                # Verify arrival visually.
                verify_path = out_dir / "tmp-home-verify.jpg"
                if bobby.grab_frame(verify_path):
                    arrived, inliers = home_nav.verify_home(verify_path)
                    verify_path.unlink(missing_ok=True)
                    if arrived:
                        log(f"  HOME: ARRIVED (SIFT {inliers} inliers match home.jpg)")
                        set_lcd("HOME   ", "arrived!")
                    else:
                        log(
                            f"  HOME: view does not match home "
                            f"({inliers} inliers; pose drift or wrong spot)"
                        )
                else:
                    log("  HOME: could not capture verification frame")
            elif plan["distance_m"] <= 0.05:
                log("  HOME: already at start position (within 5cm)")

        set_lcd("DONE   ", "run complete")
        save_model()
        snapshot_model_if_healthy()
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

