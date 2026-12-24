import math

from .gaps import ROBOT_LENGTH_CM, ROBOT_WIDTH_CM
import time
from pathlib import Path

import numpy as np

try:
    import cv2
    HAS_CV2 = True
except ImportError:
    HAS_CV2 = False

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
# Frontier-seeking engages once the current sector has this many visits.
# 8 fits a 10-minute session: at ~1 visit/5s of driving, the home sector
# saturates by mid-session and the robot starts pushing outward.
FRONTIER_MIN_VISITS = 8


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

    def frontier_heading(self, occ_map, max_range_m=2.0):
        """Heading (deg) toward the least-visited sector within range.

        Scans 8 compass directions at max_range_m; the sector with the
        fewest visits wins. Returns None when the current sector is
        still fresh (below FRONTIER_MIN_VISITS) — frontier-seeking only
        engages once the robot has thoroughly covered where it is.
        """
        cur_key = (
            int(math.floor(occ_map.pose_x / COVERAGE_CELL_M)),
            int(math.floor(occ_map.pose_y / COVERAGE_CELL_M)),
        )
        if self.visited.get(cur_key, 0) < FRONTIER_MIN_VISITS:
            return None
        best_heading, best_visits = None, None
        for deg in range(0, 360, 45):
            rad = math.radians(deg)
            tx = occ_map.pose_x + math.cos(rad) * max_range_m
            ty = occ_map.pose_y - math.sin(rad) * max_range_m
            v = self.visits_at(tx, ty)
            # Ties break toward the smallest turn from the current
            # heading: minimal rotation, no oscillation between equally
            # unexplored directions.
            if best_visits is None or v < best_visits:
                best_visits, best_heading = v, deg
            elif v == best_visits and best_heading is not None:
                def turn_cost(h):
                    return abs((h - occ_map.pose_heading + 540.0) % 360.0 - 180.0)
                if turn_cost(deg) < turn_cost(best_heading):
                    best_heading = deg
        return best_heading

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
        self._cast_ray(self.pose_heading, distance_cm)

    def add_ray_at(self, heading_deg, distance_cm):
        """Cast a ray along an arbitrary heading (e.g. backward, after a
        rotating rear probe)."""
        self._cast_ray(heading_deg, distance_cm)

    def _cast_ray(self, heading_deg, distance_cm):
        if distance_cm is None or not (0 <= distance_cm < 255):
            return
        self.ray_count += 1
        rad = math.radians(heading_deg)
        # Round to kill floating-point noise: cos(180deg) is -1.0 but
        # -sin(180deg) is -1.2e-16, which shifts floor() across the cell
        # boundary and lands axis-pure rays one cell off-axis (measured:
        # survey rays at 0/90/180/270 all misplaced). Same fix as
        # flank_clearance_cm.
        dx = round(math.cos(rad), 9)
        dy = round(-math.sin(rad), 9)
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

    def flank_clearance_cm(self, side, max_cm=60.0):
        """Distance to the nearest map-occupied cell at 90deg LEFT ('L') or
        RIGHT ('R') of the pose, or None when none is known within max_cm.

        Same memory principle as rear_clearance_cm: rays cast earlier when
        the robot faced that direction. Used to veto flank-shadow warnings
        — the edge-ratio shadow test cannot separate shadow from floor in
        this room (measured 1625-spatial: flank/band ratios 0.30-1.77 on
        CLEAR floor, overlapping the shadow range)."""
        offset = -90.0 if side == "L" else 90.0
        rad = math.radians(self.pose_heading + offset)
        # Integer cell stepping (same rationale as rear_clearance_cm).
        dx = round(math.cos(rad), 9)
        dy = round(-math.sin(rad), 9)
        base_cx, base_cy = self._cell(self.pose_x, self.pose_y)
        steps = int(max_cm / 100.0 * MAP_CELL_PER_M)
        for i in range(2, steps + 1):
            cx = base_cx + int(round(dx * i))
            cy = base_cy + int(round(dy * i))
            c = self.cells.get((cx, cy))
            if c and c[1] >= 1:
                return i / MAP_CELL_PER_M * 100.0
        return None

    def rear_clearance_cm(self, max_cm=60.0):
        """Distance to the nearest map-occupied cell BEHIND the pose, or
        None when no occupied cell is known within max_cm.

        The rear has no sensor; this reads the map's memory of rays cast
        earlier in the session when the robot faced that direction.
        Loop-closure re-anchoring keeps the pose trustworthy enough for
        this coarse check. A single hit counts here (unlike the map's
        2-hit wall threshold): rear rays are rare and precious, and a
        false 'clear' is costlier than a false 'blocked'."""
        rad = math.radians(self.pose_heading + 180.0)
        # Integer cell stepping: floating-point accumulation (t = i*step
        # with step=0.1) drifts by ~1e-16 per step and shifts floor()
        # across cell boundaries (measured: i=3 landed at cell -4 instead
        # of -3). Stepping whole cells in index space is exact.
        dx = round(math.cos(rad), 9)
        dy = round(-math.sin(rad), 9)
        base_cx, base_cy = self._cell(self.pose_x, self.pose_y)
        steps = int(max_cm / 100.0 * MAP_CELL_PER_M)
        for i in range(2, steps + 1):  # skip the robot's own footprint cells
            cx = base_cx + int(round(dx * i))
            cy = base_cy + int(round(dy * i))
            c = self.cells.get((cx, cy))
            if c and c[1] >= 1:
                return i / MAP_CELL_PER_M * 100.0
        return None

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
                    # NOTE: moondream cannot parse the abstract map grid
                    # (measured: reads it as "iced coffee"). The pose
                    # numbers in the log are the reliable spatial source;
                    # this reading is best-effort for models that can.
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


