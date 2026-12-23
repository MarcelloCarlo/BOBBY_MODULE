#!/usr/bin/env python3
"""Bobby stuck-supervisor — watches a run and calls for AI intervention.

The explorer already handles routine stuck situations (unstuck escalation,
corner-trap escape). This supervisor catches the cases those cannot: the
robot wedged somewhere the scripted escapes cannot solve, an avoid-loop that
never makes progress, or a sensor-dead state that persists.

WHAT IT DOES ON TRIGGER
  1. Stops the robot immediately (car=3)
  2. Kills the runner + explorer processes
  3. Captures evidence: current frame, /status, recent log tail
  4. Writes runs/<run>/INTERVENTION.md with everything an AI (or human)
     needs to decide an escape
  5. Exits — the intervention decision itself is made by the AI when the
     user checks in, because deciding requires reading the evidence, and
     that is a judgement call, not a threshold.

TRIGGERS (any one fires the intervention):
  avoid-loop    : >= 10 avoids with <= 2 forwards in the window
                  (status lines log every 20 s, so the 300 s window holds
                  at most ~15 avoid events — the old default of 25 could
                  never fire)
  no-progress   : zero forwards for >= 5 minutes while not blind
  blind-stall   : both distance sensors stale for >= 3 minutes
  reboot-storm  : >= 3 reboots within the window
  corner-orbit  : >= 6 corner escapes in the window (scripted escape failing)

USAGE
  python bobby_supervisor.py --run-dir runs/2026-12-21-2244 --ip 192.168.254.105

Run it alongside the auto-learn runner. It is read-only until a trigger
fires; then it takes control, stops everything, and writes the evidence.
"""

import argparse
import json
import os
import re
import shlex
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import requests

# Repo root (the folder containing tools/), for launching the LLM agent.
REPO_ROOT = Path(__file__).resolve().parent.parent

# Window for the rolling counters (seconds).
WINDOW_SEC = 300
# Poll interval (seconds).
POLL_SEC = 10


def find_runner_pids():
    """PIDs of any bobby explorer/auto-learn python processes.

    Cross-platform: POSIX uses ps; Windows uses PowerShell CIM (there is
    no ps.exe). Both filter for python processes whose command line runs
    bobby_explore.py or bobby_auto_learn.py.
    """
    pids = []
    if sys.platform == "win32":
        out = subprocess.run(
            ["powershell", "-NoProfile", "-Command",
             "Get-CimInstance Win32_Process -Filter \"Name like 'python%'\" | "
             "Where-Object { $_.CommandLine -match 'bobby_explore|bobby_auto' } | "
             "Select-Object -ExpandProperty ProcessId"],
            capture_output=True, text=True, timeout=15, check=True,
        )
        pids = [int(line.strip()) for line in out.stdout.splitlines()
                if line.strip().isdigit()]
        return pids
    out = subprocess.run(
        ["ps", "-eo", "pid=,comm=,args="],
        capture_output=True, text=True, timeout=15, check=True,
    )
    for line in out.stdout.splitlines():
        fields = line.strip().split(maxsplit=2)
        if len(fields) != 3 or not fields[0].isdigit():
            continue
        if not Path(fields[1]).name.startswith("python"):
            continue
        args = shlex.split(fields[2])
        if any(Path(arg).name in {"bobby_explore.py", "bobby_auto_learn.py"}
               for arg in args):
            pids.append(int(fields[0]))
    return pids


def main():
    p = argparse.ArgumentParser(description="Bobby stuck-supervisor")
    p.add_argument("--run-dir", required=True, help="the active runs/<...> folder")
    p.add_argument("--ip", default="192.168.254.105")
    p.add_argument("--avoid-loop", type=int, default=10,
                   help="avoids (with <=2 forwards) in window that trigger")
    p.add_argument("--no-progress-sec", type=int, default=300,
                   help="seconds without a forward move that trigger")
    p.add_argument("--blind-sec", type=int, default=180,
                   help="seconds of blind (no distance sensor) that trigger")
    p.add_argument("--reboot-storm", type=int, default=3,
                   help="reboots in window that trigger")
    p.add_argument("--corner-orbit", type=int, default=6,
                   help="corner escapes in window that trigger")
    # Settings re-applied after a detected reboot. The Uno's speed and servo
    # angle live in RAM and revert to their compile-time defaults on a
    # brownout — speed 250 and servo 90 (which points at the ceiling on this
    # robot). Re-applying here closes the gap until the next session boundary.
    p.add_argument("--speed", type=int, default=150,
                   help="motor speed to re-apply after a reboot")
    p.add_argument("--servo", type=int, default=42,
                   help="servo angle to re-apply after a reboot")
    p.add_argument("--llm", action="store_true",
                   help="on trigger, hand off to the local LLM agent "
                        "(tools/bobby_llm.py) instead of exiting. Requires "
                        "Ollama running locally.")
    p.add_argument("--llm-model", default="moondream",
                   help="Ollama model tag for the LLM agent")
    args = p.parse_args()
    # Hard floor: the replacement motors stall below 150.
    args.speed = max(args.speed, 150)

    run_dir = Path(args.run_dir)
    cam_log = run_dir / "cam.log"
    marker = run_dir / "INTERVENTION.md"
    status_url = f"http://{args.ip}/status"

    # Shared HTTP interface (fire-and-forget commands).
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from bobby_lib.robot import Bobby

    robot = Bobby(args.ip)

    def log(line):
        print(f"{datetime.now().strftime('%H:%M:%S')}  {line}", flush=True)

    log(f"SUPERVISOR watching {run_dir.name}  (poll {POLL_SEC}s, window {WINDOW_SEC}s)")

    # Rolling event log: (timestamp, kind) tuples within the window.
    events = []
    last_forward_at = time.monotonic()
    blind_since = None
    baseline_boot = None
    # Byte offset of the log already processed. The whole file is re-read
    # every poll (simplest way to catch a session restart that truncates
    # nothing), so this marks where counting left off.
    last_read_offset = 0

    def fire(trigger, detail):
        """Stop everything, capture evidence, write the marker, exit."""
        log(f"*** TRIGGER: {trigger} — {detail}")
        log("stopping robot...")
        robot.send_cmd("car", 3)

        log("killing runner processes...")
        try:
            runner_pids = find_runner_pids()
        except (OSError, subprocess.SubprocessError) as e:
            log(f"  process discovery failed: {e}")
            runner_pids = []
        for pid in runner_pids:
            try:
                if sys.platform == "win32":
                    # os.kill(pid, SIGTERM) on Windows terminates with exit
                    # code 1 (not a graceful signal); use taskkill for a
                    # clean tree kill of the runner and its explorer child.
                    subprocess.run(
                        ["taskkill", "/PID", str(pid), "/T", "/F"],
                        capture_output=True, timeout=10,
                    )
                else:
                    os.kill(pid, signal.SIGTERM)
                log(f"  killed PID {pid}")
            except ProcessLookupError:
                log(f"  PID {pid} already exited")
            except (OSError, subprocess.SubprocessError) as e:
                log(f"  could not stop PID {pid}: {e}")

        # Evidence: current status + frame + log tail.
        status = None
        try:
            r = requests.get(status_url, timeout=6)
            status = r.json()
        except (requests.RequestException, ValueError):
            pass

        frame_path = run_dir / "intervention-frame.jpg"
        try:
            r = requests.get(f"http://{args.ip}/capture",
                             params={"_cb": int(time.time())}, timeout=10)
            if r.status_code == 200 and len(r.content) > 2000:
                frame_path.write_bytes(r.content)
        except requests.RequestException:
            frame_path = None

        tail = ""
        try:
            lines = cam_log.read_text(encoding="utf-8", errors="replace").splitlines()
            tail = "\n".join(lines[-40:])
        except OSError:
            tail = "(cam.log unreadable)"

        with open(marker, "w", encoding="utf-8") as f:
            f.write(f"""# INTERVENTION REQUIRED — {trigger}

**Time:** {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}
**Trigger:** {trigger}
**Detail:** {detail}

## Robot status at trigger

```json
{json.dumps(status, indent=2) if status else "(unreachable)"}
```

## Current camera view

{"intervention-frame.jpg (in this folder)" if frame_path else "(capture failed)"}

## Last 40 log lines

```
{tail}
```

## What the AI should do

1. Read the status: which sensors are alive, how close is the obstacle,
   uptime (did it reboot?), motorSpeed (did the speed revert?).
2. Look at intervention-frame.jpg: what is the robot actually facing?
3. Decide an escape: reverse distance, turn direction and duration, speed.
   The motorgroup command (/control?var=motorgroup&val=<mask>,<speed>) is
   available for asymmetric pivots. Keep speed <= 180 near obstacles.
4. Execute the escape over HTTP, verify with /status that clearance improved.
5. Restart the run: python tools/bobby_auto_learn.py --speed 150
   --seed-model {run_dir}/learn.json
""")

        log(f"evidence written to {marker}")

        if args.llm:
            # Hand off to the local LLM agent: it reads the same evidence,
            # asks the local model for an escape, executes it, verifies the
            # result, and restarts the run. The supervisor exits here; the
            # agent owns the robot from this point.
            log(f"handing off to local LLM agent (model {args.llm_model})...")
            agent = Path(__file__).resolve().parent / "bobby_llm.py"
            try:
                result = subprocess.run(
                    [sys.executable, str(agent),
                     "--run-dir", str(run_dir),
                     "--ip", args.ip,
                     "--model", args.llm_model,
                     "--speed", str(args.speed)],
                    cwd=str(REPO_ROOT),
                    timeout=600,
                )
                if result.returncode == 0:
                    log("LLM agent succeeded; run restarted by the agent")
                else:
                    log("LLM agent failed; robot left stopped for manual handling")
            except subprocess.TimeoutExpired:
                log("LLM agent timed out; robot left stopped for manual handling")
            sys.exit(0)

        log("SUPERVISOR exiting — ping the AI to intervene")
        sys.exit(0)

    while True:
        time.sleep(POLL_SEC)
        now = time.monotonic()

        # Trim the window.
        events[:] = [e for e in events if now - e[0] <= WINDOW_SEC]

        # ---- read the log tail for new status lines ----
        try:
            text = cam_log.read_text(encoding="utf-8", errors="replace")
        except OSError:
            continue

        # Parse the most recent status line for counters.
        status_lines = re.findall(
            r"t=\s*(\d+)s (\w+)\s+(\S+)\s+.*?fwd=(\d+) avoid=(\d+) steer=(\d+) "
            r"stuck=(\d+) blind=(\d+) rearX=(\d+) corner=(\d+)", text)
        if not status_lines:
            continue

        # Session boundaries reset the counters, so counter deltas across a
        # boundary look like huge jumps. Track the last-seen counters per
        # session and only count increments within the same session. The
        # session marker is the "EXPLORER (python) START" line that precedes
        # each session's counters.
        #
        # Only lines BEYOND last_read_offset are processed: the whole file is
        # re-read every poll, and re-processing old lines would count the
        # same transition once per poll.
        session_starts = [m.start() for m in re.finditer(r"EXPLORER \(python\) START", text)]
        prev = None
        prev_session = 0
        for match in re.finditer(
            r"t=\s*\d+s (\w+)\s+(.*?)fwd=(\d+) avoid=(\d+) steer=(\d+) "
            r"stuck=(\d+) blind=(\d+) rearX=(\d+) corner=(\d+)", text):
            if match.start() <= last_read_offset:
                # Already counted in a previous poll. Still update prev so the
                # delta chain stays continuous across polls.
                kind = match.group(1)
                prev = (kind, int(match.group(3)), int(match.group(4)), int(match.group(9)))
                prev_session = sum(1 for s in session_starts if s < match.start()) - 1
                continue
            kind = match.group(1)
            fwd, avoid, corner = int(match.group(3)), int(match.group(4)), int(match.group(9))
            session = sum(1 for s in session_starts if s < match.start()) - 1
            cur = (kind, fwd, avoid, corner)
            if prev is not None and session == prev_session:
                if cur[1] > prev[1]:  # forward counter incremented
                    events.append((now, "forward"))
                    last_forward_at = now
                if cur[2] > prev[2]:
                    events.append((now, "avoid"))
                if cur[3] > prev[3]:
                    events.append((now, "corner"))
            prev = cur
            prev_session = session
        last_read_offset = len(text)

        # ---- live status for reboot/blind detection ----
        try:
            r = requests.get(status_url, timeout=6)
            st = r.json()
        except (requests.RequestException, ValueError):
            st = None

        if st is not None:
            boot = int(st.get("bootCount", 0))
            if baseline_boot is None:
                baseline_boot = boot
            elif boot != baseline_boot:
                # A reboot is only real when uptime is ALSO small. The
                # previous version counted a bootCount change alone, but a
                # transient /status fetch failure resets baseline_boot to
                # None and the next successful read then looks like a
                # "change" — three fetch hiccups in 5 minutes produced a
                # phantom reboot-storm on a robot that never rebooted
                # (bootCount=1, uptime climbing the whole time).
                uptime_ms = float(st.get("uptimeMs", 2**31))
                if uptime_ms < 120000:  # under 2 minutes: genuinely fresh boot
                    events.append((now, "reboot"))
                    # RE-APPLY SETTINGS: the Uno's speed and servo reverted
                    # to their compile-time defaults (250 / 90) on the
                    # reboot. Restore the run's values immediately rather
                    # than waiting for the next session boundary, where the
                    # runner's drift check would eventually catch it.
                    log(
                        f"  REBOOT detected (bootCount {baseline_boot} -> {boot}); "
                        f"re-applying speed={args.speed} servo={args.servo}"
                    )
                    robot.send_cmd("speed", args.speed)
                    robot.send_cmd("servo", args.servo)
                baseline_boot = boot

            us_age = st.get("ultrasonicAgeMs", 2**31)
            tof_age = st.get("tofAgeMs", 2**31)
            blind = (us_age > 4000) and (tof_age > 4000)
            if blind:
                if blind_since is None:
                    blind_since = now
            else:
                blind_since = None

        # ---- evaluate triggers ----
        window_events = [e for e in events if now - e[0] <= WINDOW_SEC]
        avoids_w = sum(1 for e in window_events if e[1] == "avoid")
        forwards_w = sum(1 for e in window_events if e[1] == "forward")
        corners_w = sum(1 for e in window_events if e[1] == "corner")
        reboots_w = sum(1 for e in window_events if e[1] == "reboot")

        if avoids_w >= args.avoid_loop and forwards_w <= 2:
            fire("avoid-loop",
                 f"{avoids_w} avoids with only {forwards_w} forwards in the last {WINDOW_SEC}s")

        if now - last_forward_at >= args.no_progress_sec:
            fire("no-progress",
                 f"no forward move for {int(now - last_forward_at)}s")

        if blind_since is not None and now - blind_since >= args.blind_sec:
            fire("blind-stall",
                 f"both distance sensors stale for {int(now - blind_since)}s")

        if reboots_w >= args.reboot_storm:
            fire("reboot-storm",
                 f"{reboots_w} reboots in the last {WINDOW_SEC}s — power problem")

        if corners_w >= args.corner_orbit:
            fire("corner-orbit",
                 f"{corners_w} corner escapes in the last {WINDOW_SEC}s — "
                 f"scripted escape is not solving the situation")


if __name__ == "__main__":
    main()
