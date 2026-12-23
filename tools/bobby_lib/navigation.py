import math

from .floorhist import BACKPROJ_FLOOR_THRESHOLD
from .traps import FLOW_MIN_MOVEMENT_PX
import time
from pathlib import Path

import numpy as np

try:
    import cv2
    HAS_CV2 = True
except ImportError:
    HAS_CV2 = False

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


