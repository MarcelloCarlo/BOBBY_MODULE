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


