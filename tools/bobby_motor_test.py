#!/usr/bin/env python3
"""Motor command movement test for Bobby.

Probes each `car` command value (0-12) and measures whether the chassis
ACTUALLY MOVES, using two independent detectors:
  1. Distance-sensor delta (ultrasonic/ToF change between before/after)
  2. Frame-difference (camera view changes when the robot moves)

Commands that only make motor noise (stall, buzz, no movement) show no
sensor delta and no frame change, and get flagged for exclusion.

Safety: each command runs for a short pulse (default 400ms) at speed 150,
with a stop and settle between tests. The robot needs ~1m clearance in
front. A pre-check aborts if the front is closer than 40cm.

Usage:
  python tools/bobby_motor_test.py --ip 192.168.254.105
  python tools/bobby_motor_test.py --pulse-ms 600 --settle-s 1.5
"""

import argparse
import sys
import time
from pathlib import Path

import requests

# Venv site-packages bootstrap: when launched via an absolute path the
# venv may not be active (Windows: Lib/site-packages; POSIX: lib{,64}).
_REPO = Path(__file__).resolve().parent.parent
if sys.platform == "win32":
    _site_dirs = [_REPO / ".venv" / "Lib" / "site-packages"]
else:
    _site_dirs = [_REPO / ".venv" / "lib", _REPO / ".venv" / "lib64"]
for _libdir in _site_dirs:
    if _libdir.is_dir():
        for _p in sorted(_libdir.glob("python*/site-packages")):
            _s = str(_p)
            if _s not in sys.path:
                sys.path.insert(0, _s)
sys.path.insert(0, str(Path(__file__).resolve().parent))
from bobby_lib.robot import Bobby

# All 13 direction commands from the firmware's model1_app_func switch.
COMMANDS = {
    0: "stop",
    1: "forward",
    2: "turn-right (clockwise)",
    3: "stop-alt",
    4: "turn-left (contrarotate)",
    5: "backward",
    6: "top-left diag",
    7: "top-right diag",
    8: "bottom-left diag",
    9: "bottom-right diag",
    10: "clockwise-alt",
    11: "slide-right",
    12: "slide-left",
}

# Movement detection thresholds.
SENSOR_DELTA_CM = 3.0     # distance change beyond noise
FRAME_DIFF_MIN = 8.0      # mean abs pixel diff beyond noise


def grab_and_measure(robot, tag, out_dir):
    """Capture a frame and current distances. Returns (frame_path, us, tof)."""
    path = out_dir / f"mt-{tag}.jpg"
    ok = robot.grab_frame(path)
    st = robot.get_status()
    us = int(st.get("ultrasonicCm", -1)) if st else -1
    tof = int(st.get("tofCm", -1)) if st else -1
    return (path if ok else None, us, tof)


def frame_diff(path_a, path_b):
    """Mean absolute pixel difference between two frames (0-255 scale)."""
    try:
        from PIL import Image
        import numpy as np
        a = np.asarray(Image.open(path_a).convert("L"), dtype=np.float32)
        b = np.asarray(Image.open(path_b).convert("L"), dtype=np.float32)
        if a.shape != b.shape:
            return 0.0
        return float(np.abs(a - b).mean())
    except Exception:
        return 0.0


def main():
    p = argparse.ArgumentParser(description="Bobby motor command movement test")
    p.add_argument("--ip", default="192.168.254.105")
    p.add_argument("--speed", type=int, default=150)
    p.add_argument("--pulse-ms", type=int, default=400,
                   help="how long each command runs")
    p.add_argument("--settle-s", type=float, default=1.0,
                   help="stop-and-settle time between commands")
    p.add_argument("--out-dir", default="runs/motor-test")
    args = p.parse_args()
    args.speed = max(args.speed, 150)

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    robot = Bobby(args.ip)

    # Safety pre-check: need clearance in front.
    st = robot.get_status()
    if st is None:
        print("ABORT: robot unreachable")
        sys.exit(1)
    front = min(
        (v for v in (int(st.get("ultrasonicCm", 255)),
                     int(st.get("tofCm", 255))) if 0 <= v < 255),
        default=255,
    )
    if front < 40:
        print(f"ABORT: only {front}cm clearance in front; need >=40cm")
        sys.exit(1)
    print(f"preflight OK: {front}cm clearance, speed {args.speed}")

    robot.send_cmd("speed", args.speed)
    robot.send_cmd("car", 0)
    time.sleep(1.0)

    results = []
    for cmd, name in COMMANDS.items():
        # Baseline before the pulse.
        f_before, us_before, tof_before = grab_and_measure(robot, f"{cmd}-before", out_dir)
        time.sleep(0.3)

        # Pulse the command.
        robot.send_cmd("car", cmd)
        time.sleep(args.pulse_ms / 1000.0)
        robot.send_cmd("car", 0)
        time.sleep(args.settle_s)

        # Measure after.
        f_after, us_after, tof_after = grab_and_measure(robot, f"{cmd}-after", out_dir)

        # Detector 1: sensor delta.
        deltas = []
        for a, b in ((us_before, us_after), (tof_before, tof_after)):
            if 0 <= a < 255 and 0 <= b < 255:
                deltas.append(abs(a - b))
        sensor_moved = any(d >= SENSOR_DELTA_CM for d in deltas) if deltas else None

        # Detector 2: frame difference.
        fd = None
        if f_before and f_after:
            fd = frame_diff(f_before, f_after)
        frame_moved = fd is not None and fd >= FRAME_DIFF_MIN

        moved = (sensor_moved is True) or frame_moved
        verdict = "MOVES" if moved else "NOISE-ONLY"
        if sensor_moved is None and fd is None:
            verdict = "INCONCLUSIVE"

        results.append((cmd, name, sensor_moved, fd, verdict))
        det = f"sensor={'Y' if sensor_moved else 'N' if sensor_moved is not None else '?'}"
        fd_s = f"frame={fd:.1f}" if fd is not None else "frame=?"
        print(f"car={cmd:>2} ({name:<22}) {det:<10} {fd_s:<12} -> {verdict}")

        # Clean up test frames.
        for f in (f_before, f_after):
            if f and Path(f).exists():
                Path(f).unlink()

    # Summary.
    print("\n=== SUMMARY ===")
    movers = [c for c, n, s, f, v in results if v == "MOVES"]
    noise = [c for c, n, s, f, v in results if v == "NOISE-ONLY"]
    inconclusive = [c for c, n, s, f, v in results if v == "INCONCLUSIVE"]
    print(f"MOVES:      {', '.join(str(c) for c in movers)}")
    print(f"NOISE-ONLY: {', '.join(str(c) for c in noise)}")
    if inconclusive:
        print(f"INCONCLUSIVE: {', '.join(str(c) for c in inconclusive)}")
    print("\nExclude the NOISE-ONLY values from the explorer's command set;")
    print("they draw stall current without moving the chassis.")


if __name__ == "__main__":
    main()
