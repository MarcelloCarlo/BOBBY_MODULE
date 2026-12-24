import math
import time
from pathlib import Path

import numpy as np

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

# TEMPORAL CONFIRMATION: a subject must be seen in this many consecutive
# frames (or within a short window) before a greeting fires. A single
# 0.5-confidence frame can be noise — a shadow, a reflection, a partial
# view — and greeting on it makes the robot feel trigger-happy. Two
# consecutive frames at 0.5, or one frame at 0.65+, is a real subject.
GREETING_CONFIRM_FRAMES = 2
GREETING_HIGH_CONFIDENCE = 0.65

# ADAPTIVE CONFIDENCE: when the ultrasonic confirms something solid is
# physically close (under ~1m), the visual evidence needed drops — the
# subject exists, so a partial view scoring 0.35 is still real. The
# explorer passes the us distance through detect_context.
GREETING_US_CONFIRMED_CONF = 0.35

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

# Full COCO class table for all-classes detection (frame annotation).
# YOLOv8n was trained on these 80 classes; the greeting filter above is a
# subset. VERIFIED against this ONNX empirically (2026-12-24): class 0
# reaches 0.63 on person frames, and the greeting table's IDs (15=bird,
# 16=cat, 17=dog) fire correctly — this export's layout matches the
# GREETING_CLASSES keys, NOT the official COCO ordering.
COCO_NAMES = {
    0: "person", 1: "bicycle", 2: "car", 3: "motorcycle", 4: "airplane",
    5: "bus", 6: "train", 7: "truck", 8: "boat", 9: "traffic light",
    10: "fire hydrant", 11: "stop sign", 12: "parking meter", 13: "bench",
    14: "backpack", 15: "bird", 16: "cat", 17: "dog", 18: "horse",
    19: "sheep", 20: "cow", 21: "elephant", 22: "bear", 23: "zebra",
    24: "giraffe", 25: "umbrella", 26: "handbag", 27: "tie", 28: "suitcase",
    29: "frisbee", 30: "skis", 31: "snowboard", 32: "sports ball",
    33: "kite", 34: "baseball bat", 35: "baseball glove", 36: "skateboard",
    37: "surfboard", 38: "tennis racket", 39: "bottle", 40: "wine glass",
    41: "cup", 42: "fork", 43: "knife", 44: "spoon", 45: "bowl",
    46: "banana", 47: "apple", 48: "sandwich", 49: "orange", 50: "broccoli",
    51: "carrot", 52: "hot dog", 53: "pizza", 54: "donut", 55: "cake",
    56: "chair", 57: "couch", 58: "potted plant", 59: "bed",
    60: "dining table", 61: "toilet", 62: "tv", 63: "laptop", 64: "mouse",
    65: "remote", 66: "keyboard", 67: "cell phone", 68: "microwave",
    69: "oven", 70: "toaster", 71: "sink", 72: "refrigerator", 73: "book",
    74: "clock", 75: "vase", 76: "scissors", 77: "teddy bear",
    78: "hair drier", 79: "toothbrush",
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
        # Temporal confirmation: class -> consecutive-frame streak.
        self.streaks = {}
        if not HAS_CV2:
            return
        try:
            self.net = cv2.dnn.readNetFromONNX(str(model_path))
        except cv2.error as e:
            log(f"WARN: object detection unavailable ({e})")

    @property
    def available(self):
        return self.net is not None

    def detect(self, image_path, confidence=None, all_classes=False):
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

        `all_classes=True` returns EVERY COCO class (chair, bed, bottle,
        ...) for frame annotation; the default filters to the greeting
        classes so the greeting path is unchanged.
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
                if not all_classes and cls not in GREETING_CLASSES:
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
                name = GREETING_CLASSES.get(cls) if not all_classes else COCO_NAMES.get(cls, f"cls{cls}")
                hits.append((name, float(confidences[i]), (x1, y1, x2, y2)))
            return hits
        except (cv2.error, ValueError):
            return []

    def maybe_greet(self, hits, now, set_lcd_greeting, us_cm=None):
        """Fire a greeting if the class is confirmed and off cooldown.

        TEMPORAL CONFIRMATION: a class greets only after
        GREETING_CONFIRM_FRAMES consecutive detections, OR one detection
        at GREETING_HIGH_CONFIDENCE+, OR any detection when the ultrasonic
        confirms something solid is physically close (us_cm under 100).
        This kills single-frame false positives (shadows, reflections)
        while keeping genuine subjects — a person walking past is seen
        twice in consecutive frames; a shadow is not.

        `hits` items are (class_name, confidence, box) 3-tuples from
        detect(). The greeting is rendered via set_lcd_greeting, which
        puts it on the LOWER row and leaves the state display on top.
        """
        us_confirms = us_cm is not None and 0 <= us_cm < 100
        for class_name, conf, _box in hits:
            # Advance the streak for this class.
            self.streaks[class_name] = self.streaks.get(class_name, 0) + 1
            confirmed = (
                self.streaks[class_name] >= GREETING_CONFIRM_FRAMES
                or conf >= GREETING_HIGH_CONFIDENCE
                or (us_confirms and conf >= GREETING_US_CONFIRMED_CONF)
            )
            if not confirmed:
                continue
            last = self.last_greet_at.get(class_name, -1e9)
            if now - last < GREETING_COOLDOWN_SEC:
                continue
            self.last_greet_at[class_name] = now
            self.streaks[class_name] = 0   # streak consumed by the greeting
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
        # Classes not in this frame's hits lose their streak.
        seen = {h[0] for h in hits}
        for cls in list(self.streaks):
            if cls not in seen:
                self.streaks[cls] = 0
        return None

