#!/usr/bin/env python3
"""Bobby camera-first explorer — entry point.

The perception, learning, and navigation classes live in bobby_lib/; this
file holds the decision ladder and the main loop that wires them together.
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

from bobby_lib.greetings import (
    GREETING_CLASSES, GREETING_EVERY_N_CYCLES, GREETINGS, GreetingGenerator,
    ObjectGreeter, greeting_for,
)
from bobby_lib.traps import (
    FLOW_CORNERS, FLOW_MIN_MOVEMENT_PX, LEARNING_DIFF_MIN,
    MOTOR_COOLDOWN_SEC, MOTOR_STALL_LIMIT, PLACE_HISTORY, PLACE_MATCH_RATIO,
    PlaceRecognizer, frame_difference,
)
from bobby_lib.navigation import (
    EscapePlanner, MotionDetector, VisualOdometer, WallOrientation,
)
from bobby_lib.gaps import (
    GAP_MIN_WIDTH_FRAC, GAP_STEER_COOLDOWN_SEC, GAP_WALL_FRAC,
    ROBOT_HEIGHT_CM, ROBOT_LENGTH_CM, ROBOT_WIDTH_CM,
    TTC_BRAKE_RANGE_CM, TTC_DIVERGENCE_BRAKE, GapFinder,
)
from bobby_lib.mapping import (
    CAMSHIFT_TRACK_FRAMES, COVERAGE_CELL_M, HOME_SIFT_INLIERS,
    HOME_TURN_TOLERANCE_DEG, MAP_CELL_PER_M, MAP_OCC_HITS, MAP_RANGE_M,
    SCENE_ANALYZE_INTERVAL_SEC, CoverageTracker, FloorMapper, HomeNavigator,
    OccupancyMap, SceneAnalyzer, SiftPlaceRecognizer, SubjectTracker,
)
from bobby_lib.strategy import STRATEGY_PROMPT, StrategyAdvisor
from bobby_lib.floorhist import (
    ALPHA, BACKPROJ_FLOOR_THRESHOLD, BIMODAL_SCALE, CANNY_SCALE, EDGE_SCALE,
    FLOOR_HIST_BINS, FLOOR_HIST_RANGES, FLOOR_HIST_SMOOTH, MEAN_SCALE,
    MIN_OBSTACLE_AREA_FRAC, MIN_SEPARATION, STD_SCALE, FloorHistogram,
)
from bobby_lib.robot import Bobby, measure_floor_band
from bobby_lib.model import Model
from bobby_lib.link import LinkAdapter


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
                        "(e.g. moondream); empty = canned greetings only")
    p.add_argument("--llm-vision", default="",
                   help="Ollama VLM tag for periodic scene description "
                        "(e.g. moondream); empty = off. Uses /api/generate "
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
            # Feed the occupancy map: the survey is a full-circle sweep,
            # so its readings give the map rear/side coverage BEFORE the
            # first move — the first avoid's rear check then has data
            # instead of relying on the reactive probe (measured 2251:
            # the robot bumped backward with no rear memory).
            if 0 <= us < 255:
                occ_map.add_ray_at(rot, us)
            if 0 <= tof < 255:
                occ_map.add_ray_at(rot, tof)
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

    def annotate_frame(path, hits, caption):
        """Draw labeled boxes around detected objects + the VLM caption.

        Each detection gets a green box with its label BELOW the box
        (name + confidence). The VLM's scene description renders in a
        bottom caption bar. Drawn in-place on the saved JPEG so every
        kept frame is self-describing. Never raises — annotation failure
        must not lose the frame."""
        if not HAS_CV2:
            return
        try:
            img = cv2.imread(str(path))
            if img is None:
                return
            h_img = img.shape[0]
            for name, conf, (x1, y1, x2, y2) in hits:
                cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
                label = f"{name} {conf:.2f}"
                (tw, th), _ = cv2.getTextSize(
                    label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1
                )
                # Label placement priority: BELOW the box, ABOVE the box,
                # then INSIDE the box's top-left corner (big boxes that
                # span most of the frame leave no room outside — measured
                # f0010: a box y0-453 pushed the label into the caption
                # bar and buried it).
                ly = y2 + th + 6
                if ly > h_img - 26:          # would hit the caption bar
                    ly = y1 - 4              # above the box
                if ly - th - 4 < 0:          # above is off-frame too
                    ly = y1 + th + 8         # inside the box, top-left
                lx = min(x1, img.shape[1] - tw - 6)
                cv2.rectangle(img, (lx, ly - th - 4),
                              (lx + tw + 4, ly + 2), (0, 255, 0), -1)
                cv2.putText(img, label, (lx + 2, ly - 3),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
            if caption:
                # Caption bar at the bottom of the frame.
                (tw, th), _ = cv2.getTextSize(caption, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
                bar_h = th + 12
                cv2.rectangle(img, (0, h_img - bar_h), (img.shape[1], h_img),
                              (0, 0, 0), -1)
                cv2.putText(img, caption[:120], (6, h_img - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            cv2.imwrite(str(path), img)
        except cv2.error:
            pass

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
    last_hits = []   # most recent YOLO detections, for frame annotation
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
        0935 corner-orbit even though the front was genuinely open.

        MAP REAR CHECK: the rear has no sensor, and the 1535 run showed the
        robot reversing into walls while the front was vacant. The occupancy
        map remembers rays cast earlier when the robot faced that direction;
        a mapped wall within 35cm behind the pose refuses the reverse (the
        robot rotates instead)."""
        if front_cm is not None and 0 <= front_cm < args.ultrasonic_floor_cm:
            rear = occ_map.rear_clearance_cm()
            if rear is not None and rear < 35.0:
                return False
            return True
        if side_left or side_right:
            return False
        rear = occ_map.rear_clearance_cm()
        if rear is not None and rear < 35.0:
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

    last_rear_probe_at = -999.0

    def probe_rear():
        """Rotate 180°, read the front sensors (now facing backward), rotate
        back, and feed the reading into the map as a rear ray. Cooldown-gated
        (~25s): the map then answers rear-safety queries for free.

        Returns True when a rear reading was obtained."""
        nonlocal last_rear_probe_at
        now = time.monotonic()
        if now - last_rear_probe_at < 25.0:
            return False
        last_rear_probe_at = now
        log("  REAR PROBE: rotating to check behind")
        # Spin ~180° (900ms at ~0.2 deg/ms), read, spin back.
        send("car", "2")
        time.sleep(0.9)
        send("car", 3)
        time.sleep(0.4)
        st = bobby.get_status()
        rear_cm = None
        if st is not None:
            us = int(st.get("ultrasonicCm", -1))
            tof = int(st.get("tofCm", -1))
            us_age = age_ms(st.get("ultrasonicAgeMs"))
            tof_age = age_ms(st.get("tofAgeMs"))
            if 0 <= us < 255 and 0 <= us_age < 1500:
                rear_cm = us
            elif 0 <= tof < 255 and 0 <= tof_age < 1000:
                rear_cm = tof
        # Spin back the other way.
        send("car", "4")
        time.sleep(0.9)
        send("car", 3)
        time.sleep(0.4)
        if rear_cm is not None:
            occ_map.add_ray_at(occ_map.pose_heading + 180.0, rear_cm)
            log(f"  REAR PROBE: {rear_cm}cm behind")
            return True
        log("  REAR PROBE: no reading; rear still unknown")
        return False

    def safe_reverse(ms, side_left, side_right, front_cm):
        if not rear_safe(side_left, side_right, front_cm):
            rear = occ_map.rear_clearance_cm()
            if rear is None and probe_rear():
                # Probe obtained a rear reading; re-evaluate.
                if rear_safe(side_left, side_right, front_cm):
                    pass  # rear clear now; fall through to reverse
                elif occ_map.rear_clearance_cm() is not None and occ_map.rear_clearance_cm() < 35.0:
                    log("  rear unsafe (probe found wall behind); rotating instead")
                    send("car", "2" if total_avoid % 2 == 0 else "4")
                    time.sleep(args.spin_ms / 1000.0)
                    send("car", 3)
                    time.sleep(0.3)
                    return False
                else:
                    log("  rear clear by probe, but flanks intruded; skipping reverse")
                    return False
            elif rear is not None and rear < 35.0:
                log(f"  rear unsafe (mapped wall {rear:.0f}cm behind); rotating instead")
                send("car", "2" if total_avoid % 2 == 0 else "4")
                time.sleep(args.spin_ms / 1000.0)
                send("car", 3)
                time.sleep(0.3)
                return False
            else:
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
                last_hits = hits
                if hits:
                    greeted = greeter.maybe_greet(
                        hits, time.monotonic(), set_lcd_greeting,
                        us_cm=status.get("ultrasonicCm") if status else None,
                    )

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
                                    probe_hits, now_mono, set_lcd_greeting,
                                    us_cm=status.get("ultrasonicCm") if status else None,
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
                # MAP FLANK VETO: the edge-ratio test cannot separate
                # shadow from floor in this room's lighting (measured
                # ratios 0.30-1.77 on clear floor). The map's side-ray
                # memory can: no mapped wall within 40cm on that side
                # means the brightness drop is shadow, not obstacle.
                # Only applies when the map has data for that side.
                if side_left:
                    fl = occ_map.flank_clearance_cm("L")
                    if fl is not None and fl >= 40.0:
                        side_left = False
                        side_detail += " mapL"
                if side_right:
                    fr = occ_map.flank_clearance_cm("R")
                    if fr is not None and fr >= 40.0:
                        side_right = False
                        side_detail += " mapR"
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
                # FRONTIER-SEEKING: once the current sector is saturated
                # (FRONTIER_MIN_VISITS), steer toward the least-visited
                # sector within 2m. This is what pushes the robot OUT of
                # its home orbit — the coverage bias alone only breaks
                # ties on avoid turns, so the robot re-covers the same
                # ground (measured 1829-explore: 43 PLACE revisits, all
                # sessions within 3-4 sectors of home).
                frontier = coverage.frontier_heading(occ_map)
                if (
                    frontier is not None
                    and steer_ready
                    and not side_left
                    and not side_right
                ):
                    delta = (frontier - occ_map.pose_heading + 540.0) % 360.0 - 180.0
                    if abs(delta) > 45.0:
                        action, reason, thought = (
                            "steerRight" if delta > 0 else "steerLeft",
                            f"frontier {frontier:.0f}deg",
                            f"seeking unexplored",
                        )
                elif steer_ready and side_left and not side_right:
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
                # Annotate: ALL-CLASS YOLO boxes (chair, bed, bottle, ...)
                # with labels under each box, plus the VLM's scene caption
                # in the bottom bar. A fresh all-classes pass on the saved
                # frame (~30ms) — the greeting path's filtered detections
                # are unchanged.
                if greeter.available:
                    # Lower floor for annotation: furniture in dim rooms
                    # scores 0.3-0.5 (measured: chairs at 0.32-0.43); the
                    # greeting path keeps its stricter 0.5.
                    all_hits = greeter.detect(keep, confidence=0.3,
                                              all_classes=True)
                    annotate_frame(
                        keep,
                        all_hits,
                        scene_analyzer.last_description if scene_analyzer else "",
                    )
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

