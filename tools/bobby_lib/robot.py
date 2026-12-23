import math
import random

import requests
from PIL import Image

from .floorhist import BACKPROJ_FLOOR_THRESHOLD, MIN_OBSTACLE_AREA_FRAC
import time
from pathlib import Path

import numpy as np

try:
    import cv2
    HAS_CV2 = True
except ImportError:
    HAS_CV2 = False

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


