import json
import math
from datetime import datetime

from .floorhist import (
    ALPHA, BIMODAL_SCALE, CANNY_SCALE, EDGE_SCALE, MEAN_SCALE,
    MIN_SEPARATION, STD_SCALE,
)
import time
from pathlib import Path

import numpy as np

try:
    import cv2
    HAS_CV2 = True
except ImportError:
    HAS_CV2 = False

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


