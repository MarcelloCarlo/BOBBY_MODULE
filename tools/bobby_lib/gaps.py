import math

from .floorhist import BACKPROJ_FLOOR_THRESHOLD
import time
from pathlib import Path

import numpy as np

try:
    import cv2
    HAS_CV2 = True
except ImportError:
    HAS_CV2 = False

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
