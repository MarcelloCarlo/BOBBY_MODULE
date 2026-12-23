#!/usr/bin/env python3
"""Bobby auto-learning runner.

Chains explorer sessions back to back so the robot keeps learning without
supervision. Between sessions it checks health, recovers if needed, and
continues. The learned model persists to learn.json, so progress is never
lost across sessions.

Health checks between sessions:
  - /status reachable
  - bootCount unchanged (a change means the robot rebooted)
  - motorSpeed matches the desired speed (brownout revert detection)
  - rssi above a floor

Usage:
  python bobby_auto_learn.py --ip 192.168.254.105 --total-hours 2 --speed 150
"""

import argparse
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import requests


def main():
    p = argparse.ArgumentParser(description="Bobby auto-learning runner")
    p.add_argument("--ip", default="192.168.254.105")
    p.add_argument("--total-hours", type=float, default=8)
    p.add_argument("--session-minutes", type=int, default=10)
    p.add_argument("--speed", type=int, default=150)
    p.add_argument("--burst-ms", type=int, default=300)
    p.add_argument("--spin-ms", type=int, default=500)
    p.add_argument("--reverse-ms", type=int, default=400)
    p.add_argument("--ultrasonic-floor-cm", type=int, default=45)
    p.add_argument("--slow-approach-cm", type=int, default=80)
    p.add_argument("--sweep-every-moves", type=int, default=4)
    p.add_argument("--max-recover-attempts", type=int, default=10)
    p.add_argument("--min-rssi", type=int, default=-85)
    p.add_argument("--out-dir", default="")
    # Defaults to the curated tile-floor snapshot (3,110 samples from ~2.5 h
    # of live runs) so a fresh run starts from the accumulated learning
    # instead of a blank model. Pass --seed-model "" to start fresh.
    p.add_argument("--seed-model",
                   default="models/learn-2026-12-22-tile-floor.json")
    # Passed through to the explorer's LLM strategy advisor.
    p.add_argument("--llm-strategy", default="",
                   help="Ollama model tag for continuous strategy advice")
    p.add_argument("--strategy-interval-sec", type=float, default=20.0)
    p.add_argument("--llm-greetings", default="",
                   help="Ollama model tag for greeting variety; empty = canned")
    p.add_argument("--llm-vision", default="",
                   help="Ollama VLM tag for periodic scene description "
                        "(e.g. moondream); empty = off")
    p.add_argument("--return-home", action="store_true",
                   help="each explorer session dead-reckons home at the end "
                        "and verifies with SIFT")
    p.add_argument("--conservative", action="store_true",
                   help="reject aggressive LLM strategies in each explorer session")
    args = p.parse_args()
    # Hard floor: the replacement motors stall below 150. Applies to every
    # speed this runner re-applies (startup, drift correction, cleanup).
    args.speed = max(args.speed, 150)

    repo_root = Path(__file__).resolve().parent.parent
    # Cross-platform venv interpreter: Windows uses Scripts/python.exe,
    # POSIX uses bin/python.
    venv_python = repo_root / ".venv" / (
        "Scripts/python.exe" if sys.platform == "win32" else "bin/python"
    )
    python_executable = str(venv_python if venv_python.is_file() else sys.executable)
    out_dir = (
        Path(args.out_dir)
        if args.out_dir
        else repo_root / "runs" / datetime.now().strftime("%Y-%m-%d-%H%M")
    )
    out_dir.mkdir(parents=True, exist_ok=True)
    auto_log = out_dir / "auto.log"
    explorer = repo_root / "tools" / "bobby_explore.py"

    # Shared HTTP interface from the library (single source of truth).
    # The venv's site-packages must be on sys.path before importing: when
    # this script runs via an absolute path, the venv may not be active.
    # Windows venvs use Lib/site-packages; POSIX use lib{,64}.
    if sys.platform == "win32":
        _site_dirs = [repo_root / ".venv" / "Lib" / "site-packages"]
    else:
        _site_dirs = [repo_root / ".venv" / "lib", repo_root / ".venv" / "lib64"]
    for _libdir in _site_dirs:
        if _libdir.is_dir():
            for _p in sorted(_libdir.glob("python*/site-packages")):
                _s = str(_p)
                if _s not in sys.path:
                    sys.path.insert(0, _s)
    sys.path.insert(0, str(repo_root / "tools"))
    from bobby_lib.robot import Bobby

    robot = Bobby(args.ip)

    def log(line):
        entry = f"{datetime.now().strftime('%Y-%m-%d %H:%M:%S')}  {line}"
        print(entry, flush=True)
        with open(auto_log, "a", encoding="utf-8") as f:
            f.write(entry + "\n")

    def send(var, val):
        robot.send_cmd(var, val)

    def get_status():
        return robot.get_status()

    def initialize_robot():
        send("car", 3)
        send("servo", 90)
        send("speed", args.speed)
        send("quality", 10)
        send("fps", 10)
        send("lcd", "text")
        time.sleep(0.6)

    def wait_for_robot(attempts):
        for i in range(1, attempts + 1):
            s = get_status()
            if s is not None:
                return s
            log(f"  robot unreachable (attempt {i}/{attempts}), waiting 15s")
            time.sleep(15)
        return None

    log("=== AUTO-LEARNING START (python) ===")
    log(
        f"total={args.total_hours}h  session={args.session_minutes}min  "
        f"speed={args.speed}  sweepEvery={args.sweep_every_moves}"
    )

    if not explorer.exists():
        log(f"ABORT: explorer script not found at {explorer}")
        sys.exit(1)

    status = wait_for_robot(args.max_recover_attempts)
    if status is None:
        log("ABORT: robot never became reachable")
        sys.exit(1)

    baseline_boot = int(status.get("bootCount", 0))
    log(f"connected: bootCount={baseline_boot} rssi={status.get('rssi')} tof={status.get('tofCm')}cm")
    initialize_robot()

    limit_sec = args.total_hours * 3600.0
    start_time = time.monotonic()
    session = 0
    failures = 0

    try:
        while time.monotonic() - start_time < limit_sec:
            session += 1
            remaining_min = (limit_sec - (time.monotonic() - start_time)) / 60.0
            this_session = min(args.session_minutes, remaining_min)
            if this_session < 1:
                break

            elapsed_min = (time.monotonic() - start_time) / 60.0
            log(f"--- session {session} : {this_session:.0f}min (elapsed {elapsed_min:.0f}min) ---")

            # Health check before starting.
            pre = get_status()
            if pre is None:
                log("  pre-session: robot unreachable, attempting recovery")
                pre = wait_for_robot(args.max_recover_attempts)
                if pre is None:
                    log("  recovery failed; stopping")
                    break
                initialize_robot()

            if int(pre.get("bootCount", 0)) != baseline_boot:
                log(
                    f"  ROBOT REBOOTED (bootCount {baseline_boot} -> "
                    f"{pre.get('bootCount')}); re-applying settings"
                )
                baseline_boot = int(pre.get("bootCount", 0))
                initialize_robot()

            if int(pre.get("rssi", 0)) < args.min_rssi:
                log(f"  WARNING: weak link rssi={pre.get('rssi')} (floor {args.min_rssi})")

            # Live motor-speed check. The Uno echoes its speed every 2 s, so
            # a brownout revert is visible here instead of only at the next
            # session boundary. 255 means the echo has not arrived yet (older
            # firmware), in which case re-apply unconditionally.
            reported_speed = pre.get("motorSpeed")
            reported_speed = int(reported_speed) if reported_speed is not None else 255
            if reported_speed != args.speed:
                log(f"  SPEED DRIFT: robot reports {reported_speed}, expected {args.speed}; re-applying")
                send("speed", args.speed)
                time.sleep(0.4)

            # Run one session.
            cmd = [
                python_executable,
                str(explorer),
                "--ip", args.ip,
                "--duration-min", str(int(this_session)),
                "--speed", str(args.speed),
                "--burst-ms", str(args.burst_ms),
                "--spin-ms", str(args.spin_ms),
                "--reverse-ms", str(args.reverse_ms),
                "--ultrasonic-floor-cm", str(args.ultrasonic_floor_cm),
                "--slow-approach-cm", str(args.slow_approach_cm),
                "--sweep-every-moves", str(args.sweep_every_moves),
                "--out-dir", str(out_dir),
            ]
            if args.seed_model:
                cmd += ["--seed-model", args.seed_model]
            if args.llm_strategy:
                cmd += ["--llm-strategy", args.llm_strategy,
                        "--strategy-interval-sec", str(args.strategy_interval_sec)]
            if args.llm_greetings:
                cmd += ["--llm-greetings", args.llm_greetings]
            if args.llm_vision:
                cmd += ["--llm-vision", args.llm_vision]
            if args.return_home:
                cmd.append("--return-home")
            if args.conservative:
                cmd.append("--conservative")

            try:
                result = subprocess.run(
                    cmd,
                    capture_output=True,
                    text=True,
                    # The buffer must cover the post-run sequence: map
                    # render, VLM map reading (up to ~240 s on CPU), and
                    # return-to-home with SIFT verification. A tight buffer
                    # kills the explorer mid-cleanup and the artifacts are
                    # lost (measured 1416-demo: timeout fired during the
                    # map phase, map.png never written).
                    timeout=this_session * 60 + 420,
                )
                if result.stdout:
                    for line in result.stdout.splitlines():
                        with open(auto_log, "a", encoding="utf-8") as f:
                            f.write(f"    {line}\n")
                if result.returncode != 0:
                    failures += 1
                    log(f"  session {session} exited with code {result.returncode}")
                    if result.stderr:
                        for line in result.stderr.splitlines()[-5:]:
                            log(f"    stderr: {line}")
                    if failures >= 3:
                        log("  3 consecutive failures; stopping")
                        break
                else:
                    failures = 0
            except subprocess.TimeoutExpired:
                log(f"  session {session} timed out; continuing")
                send("car", 3)
            except Exception as e:  # noqa: BLE001 - runner must survive anything
                failures += 1
                log(f"  session {session} threw: {e}")
                send("car", 3)
                if failures >= 3:
                    log("  3 consecutive failures; stopping")
                    break
                time.sleep(10)

            # Post-session health.
            post = get_status()
            if post is None:
                log("  post-session: robot unreachable")
            else:
                log(
                    f"  post-session: bootCount={post.get('bootCount')} "
                    f"rssi={post.get('rssi')} tof={post.get('tofCm')}cm "
                    f"uptime={post.get('uptimeMs', 0) / 60000:.1f}min"
                )

            time.sleep(5)
    except KeyboardInterrupt:
        log("interrupted by user")
    finally:
        send("car", 3)
        send("speed", args.speed)
        final = get_status()
        elapsed_min = (time.monotonic() - start_time) / 60.0
        if final:
            log(
                f"=== END: sessions={session} elapsed={elapsed_min:.0f}min "
                f"bootCount={final.get('bootCount')} ==="
            )
        else:
            log(f"=== END: sessions={session} elapsed={elapsed_min:.0f}min (robot unreachable) ===")


if __name__ == "__main__":
    main()
