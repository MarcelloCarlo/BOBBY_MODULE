#!/usr/bin/env python3
"""Return Bobby to a previous run's home position.

The explorer's in-run homing dead-reckons from a pose that resets every
session, so it can only return home within the session that captured it.
This tool makes the map actionable ACROSS sessions: it reads the final
pose from a run's cam.log (the "MAP: saved" line), computes the return
maneuver, drives it with obstacle checks, and verifies arrival with SIFT
against the run's home.jpg.

Usage:
  python tools/bobby_return_home.py --run-dir runs/live-2026-12-23-1500-gemma

Fails honestly: if the view does not match home.jpg (the robot was moved,
or drift exceeded the match radius), it says so instead of claiming success.
"""

import argparse
import importlib.util
import math
import re
import sys
import time
from pathlib import Path

import requests

# Load the explorer module to reuse its SIFT verification (single source
# of truth for HOME_SIFT_INLIERS and the matching logic). The explorer's
# module-level imports (numpy, cv2) need the venv's site-packages; when
# this script is launched via an absolute path the venv may not be on
# sys.path, so add it explicitly.
import sys as _sys

_REPO = Path(__file__).resolve().parent.parent
for _libdir in (_REPO / ".venv" / "lib", _REPO / ".venv" / "lib64"):
    if _libdir.is_dir():
        for _p in sorted(_libdir.glob("python*/site-packages")):
            _s = str(_p)
            if _s not in _sys.path:
                _sys.path.insert(0, _s)
_spec = importlib.util.spec_from_file_location(
    "bobby_explore", Path(__file__).resolve().parent / "bobby_explore.py"
)
_bobby = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_bobby)
HomeNavigator = _bobby.HomeNavigator

POSE_RE = re.compile(
    r"MAP: saved map\.png \(pose x=([+-]?[\d.]+)m y=([+-]?[\d.]+)m "
    r"heading=([+-]?[\d.]+)deg"
)


def parse_final_pose(cam_log):
    """Return (x_m, y_m, heading_deg) from the LAST map-save line."""
    pose = None
    try:
        with open(cam_log, "r", encoding="utf-8") as f:
            for line in f:
                m = POSE_RE.search(line)
                if m:
                    pose = (float(m.group(1)), float(m.group(2)), float(m.group(3)))
    except OSError:
        return None
    return pose


def main():
    p = argparse.ArgumentParser(description="Return Bobby to a run's home position")
    p.add_argument("--run-dir", required=True, help="the runs/<...> folder with home.jpg")
    p.add_argument("--ip", default="192.168.254.105")
    p.add_argument("--speed", type=int, default=150)
    p.add_argument("--floor-cm", type=int, default=60,
                   help="abort the drive when a sensor reads below this")
    args = p.parse_args()
    # Hard floor: the replacement motors stall below 150.
    args.speed = max(args.speed, 150)

    run_dir = Path(args.run_dir)
    cam_log = run_dir / "cam.log"
    home_jpg = run_dir / "home.jpg"
    if not cam_log.exists() or not home_jpg.exists():
        print(f"ABORT: {run_dir} needs both cam.log and home.jpg")
        sys.exit(1)

    pose = parse_final_pose(cam_log)
    if pose is None:
        print("ABORT: no 'MAP: saved' pose line found in cam.log")
        sys.exit(1)
    x, y, heading = pose
    dist = math.hypot(x, y)
    bearing = math.degrees(math.atan2(-y, x))
    turn = (bearing - heading + 540.0) % 360.0 - 180.0
    print(f"pose from map: x={x:+.2f}m y={y:+.2f}m heading={heading:+.0f}deg")
    print(f"plan: turn {turn:+.0f}deg, drive {dist:.2f}m (bearing {bearing:+.0f}deg)")

    if dist < 0.05:
        print("already at home (within 5cm); verifying view anyway")

    base = f"http://{args.ip}"

    def send(var, val):
        try:
            requests.get(f"{base}/control", params={"var": var, "val": str(val)},
                         timeout=2)
        except requests.RequestException:
            pass

    def status():
        try:
            r = requests.get(f"{base}/status", timeout=4)
            r.raise_for_status()
            return r.json()
        except (requests.RequestException, ValueError):
            return None

    def grab(path):
        try:
            r = requests.get(f"{base}/capture", params={"_cb": int(time.time() * 1000)},
                             timeout=8)
            if r.status_code == 200 and len(r.content) > 2000:
                Path(path).write_bytes(r.content)
                return True
        except requests.RequestException:
            pass
        return False

    # Stop and set speed before any maneuver.
    send("car", 3)
    send("speed", min(args.speed, 150))
    time.sleep(0.5)

    # Turn to the home bearing: ~0.2 deg per ms of spin at speed 150.
    if abs(turn) > 10:
        turn_ms = min(abs(turn) / 0.2, 2000)
        direction = "2" if turn > 0 else "4"
        print(f"turning {turn:+.0f}deg ({turn_ms:.0f}ms)...")
        send("car", direction)
        time.sleep(turn_ms / 1000.0)
        send("car", 3)
        time.sleep(0.5)

    # Drive the estimated distance in short pulses, aborting on obstacles.
    remaining_cm = dist * 100.0
    while remaining_cm > 5:
        st = status()
        if st is None:
            print("status unreachable; stopping for safety")
            send("car", 3)
            break
        us = int(st.get("ultrasonicCm", 255))
        tof = int(st.get("tofCm", 255))
        candidates = [v for v in (us, tof) if 0 <= v < 255]
        front = min(candidates) if candidates else 255
        if front < args.floor_cm:
            print(f"obstacle at {front}cm; stopping homing")
            break
        step = min(20.0, remaining_cm)
        send("car", 1)
        time.sleep(0.15)
        send("car", 3)
        remaining_cm -= step
        time.sleep(0.15)
    send("car", 3)

    # Verify arrival visually against the run's home view.
    nav = HomeNavigator(lambda line: print(line))
    nav.capture_home(home_jpg)
    verify = run_dir / "tmp-home-verify.jpg"
    if grab(verify):
        arrived, inliers = nav.verify_home(verify)
        verify.unlink(missing_ok=True)
        if arrived:
            print(f"ARRIVED HOME (SIFT {inliers} inliers match {home_jpg.name})")
        else:
            print(f"NOT HOME: view does not match ({inliers} inliers) — "
                  f"the robot may have been moved, or drift exceeded the match radius")
    else:
        print("could not capture a verification frame")
    send("speed", args.speed)


if __name__ == "__main__":
    main()
