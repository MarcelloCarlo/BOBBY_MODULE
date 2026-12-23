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


