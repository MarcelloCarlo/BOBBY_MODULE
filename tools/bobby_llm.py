#!/usr/bin/env python3
"""Bobby local-LLM intervention agent.

When the supervisor fires an intervention, this agent reads the same
evidence a human would (status JSON, log tail, the captured frame's
measured features), asks a LOCAL model (Ollama) to decide an escape,
executes that escape over HTTP, verifies the result, and restarts the
run. It replaces the "ping the AI to intervene" step with an automated
local-AI loop.

WHY A 1B MODEL IS ENOUGH
The scripted explorer already handles reflexes (30 ms OpenCV + YOLO
inference). The LLM's job is JUDGMENT on the rare ambiguous case the
scripts cannot solve: which direction to escape, how far to back out,
whether to just leave the area. Those decisions happen once every few
minutes, so 10-30 s of thinking is acceptable — and a small model,
given a compact structured summary (not the raw image), picks sensible
maneuvers reliably.

The model never sees pixels. It sees the MEASURED features of the
frame (edge density, brightness, side drops, motion percentage) plus
the sensor readings — the same numbers the explorer logs. This keeps
the prompt tiny (a 1B model's context is limited) and the decision
grounded in measurements rather than hallucinated scene descriptions.

USAGE
  # standalone (after a supervisor trigger):
  python bobby_llm.py --run-dir runs/2026-12-22-1346 --ip 192.168.254.105

  # or let the supervisor call it automatically (see bobby_supervisor.py
  # --llm flag): the supervisor fires, then invokes this agent instead of
  # exiting.

REQUIREMENTS
  Ollama running locally: https://ollama.com
    winget install Ollama.Ollama
    ollama pull gemma3:12b
"""

import argparse
import json
import re
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import requests

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "tools"))

from bobby_explore import measure_floor_band, FloorMapper, WallOrientation, MotionDetector  # noqa: E402

OLLAMA_URL = "http://localhost:11434/api/generate"
DEFAULT_MODEL = "gemma3:12b"
# Generous timeout: a 1B model on an old CPU can take 20-30 s for a
# structured answer. The robot is STOPPED while the LLM thinks, so this
# is safe.
LLM_TIMEOUT_SEC = 120


def log(line):
    print(f"{datetime.now().strftime('%H:%M:%S')}  {line}", flush=True)


# ---------------------------------------------------------------------------
# Evidence gathering — the same inputs the human AI reads.
# ---------------------------------------------------------------------------

def gather_evidence(ip, run_dir):
    """Collect everything the LLM needs to decide an escape."""
    status = None
    try:
        r = requests.get(f"http://{ip}/status", timeout=6)
        status = r.json()
    except (requests.RequestException, ValueError):
        pass

    frame_path = run_dir / "llm-frame.jpg"
    frame_ok = False
    try:
        r = requests.get(f"http://{ip}/capture",
                         params={"_cb": int(time.time())}, timeout=10)
        if r.status_code == 200 and len(r.content) > 2000:
            frame_path.write_bytes(r.content)
            frame_ok = True
    except requests.RequestException:
        pass

    # Measure the frame's features — the LLM sees numbers, not pixels.
    band = None
    if frame_ok:
        try:
            band = measure_floor_band(frame_path)
        except Exception:
            band = None

    # Semantic scene analysis: bird's-eye obstacle position, wall
    # direction, motion. These are the prose-friendly measurements the
    # LLM reasons over best.
    scene = {}
    if frame_ok:
        try:
            fm = FloorMapper(lambda s: None)
            result = fm.analyze(frame_path)
            if result is not None:
                ahead, off, cl, cr = result
                scene["obstacle_ahead_cm"] = ahead
                scene["obstacle_offset_cm"] = off
                scene["clear_left_cm"] = cl
                scene["clear_right_cm"] = cr
            wo = WallOrientation(lambda s: None)
            ang = wo.update(frame_path)
            if ang is not None:
                scene["wall_angle"] = ang
            md = MotionDetector(lambda s: None)
            # MOG2 needs history; feed the frame twice so the model has
            # something to compare (single-frame motion is approximate).
            md.update(frame_path)
            scene["motion_pct"] = md.update(frame_path)
        except Exception:
            pass

    cam_log = run_dir / "cam.log"
    tail = ""
    try:
        lines = cam_log.read_text(encoding="utf-8", errors="replace").splitlines()
        tail = "\n".join(lines[-25:])
    except OSError:
        tail = "(cam.log unreadable)"

    return {
        "status": status,
        "band": band,
        "scene": scene,
        "log_tail": tail,
        "frame_ok": frame_ok,
    }


def summarize(evidence):
    """Compact structured summary for a small model's context window.

    The summary is PROSE-like where it can be: a 1.5B model reasons better
    over 'obstacle 40cm ahead, 25cm left, wall running 18deg' than over
    raw pixel statistics. Every line is still a verified measurement —
    the LLM never sees pixels, only what OpenCV measured.
    """
    st = evidence["status"] or {}
    band = evidence["band"] or {}
    parts = [
        "ROBOT STATUS:",
        f"- ultrasonic front: {st.get('ultrasonicCm', '?')} cm (age {st.get('ultrasonicAgeMs', '?')} ms)",
        f"- tof front: {st.get('tofCm', '?')} cm (age {st.get('tofAgeMs', '?')} ms)",
        f"- rssi: {st.get('rssi', '?')} dBm",
        f"- motor speed: {st.get('motorSpeed', '?')}",
        f"- uptime: {round(float(st.get('uptimeMs', 0)) / 60000, 1)} min",
        f"- boot count: {st.get('bootCount', '?')}",
    ]
    if band:
        parts += [
            "CAMERA FLOOR BAND (measured):",
            f"- edge density: {band.get('edge_pct', '?')}%",
            f"- brightness: {band.get('mean', '?')}",
            f"- left third brightness: {band.get('left_mean', '?')}",
            f"- right third brightness: {band.get('right_mean', '?')}",
            f"- near/far ratio: {band.get('near_far', '?')} (below 1 = close obstacle)",
        ]
    else:
        parts.append("CAMERA: frame unavailable or unreadable")

    # Semantic scene description from the Tier-3/4 OpenCV features.
    scene = evidence.get("scene")
    if scene:
        parts.append("SCENE ANALYSIS:")
        if scene.get("obstacle_ahead_cm") is not None:
            off = scene.get("obstacle_offset_cm", 0)
            side = "right" if off > 5 else "left" if off < -5 else "centered"
            parts.append(
                f"- obstacle {scene['obstacle_ahead_cm']:.0f} cm ahead, "
                f"{abs(off):.0f} cm {side} (bird's-eye measurement)"
            )
            if scene.get("clear_left_cm") is not None:
                parts.append(
                    f"- clearance: {scene['clear_left_cm']:.0f} cm left, "
                    f"{scene['clear_right_cm']:.0f} cm right of the obstacle"
                )
        else:
            parts.append("- no significant obstacle in the camera band")
        if scene.get("wall_angle") is not None:
            parts.append(
                f"- dominant wall/structure direction: {scene['wall_angle']} deg "
                "(0 = across your path, 90 = along it)"
            )
        if scene.get("motion_pct") is not None:
            if scene["motion_pct"] >= 8:
                parts.append(
                    f"- {scene['motion_pct']}% of the view is MOVING - "
                    "probably a person or pet"
                )
            else:
                parts.append("- the obstacle is static")
        if scene.get("moved_cm") is not None:
            parts.append(
                f"- robot moved {scene['moved_cm']:.0f} cm forward and turned "
                f"{scene.get('turned_deg', 0):+.0f} deg since the last check"
            )
        if scene.get("place_visits", 1) > 1:
            parts.append(
                f"- this is visit number {scene['place_visits']} to this exact "
                "spot (SIFT-verified) - the area itself is the problem"
            )

    parts.append("RECENT LOG (last 25 lines):")
    parts.append(evidence["log_tail"])
    return "\n".join(parts)


# ---------------------------------------------------------------------------
# LLM query — Ollama local API.
# ---------------------------------------------------------------------------

PROMPT_TEMPLATE = """You control a small wheeled robot named Bobby that is stuck.
Decide an escape maneuver. You must answer with ONLY a JSON object, no other text.

Available commands (the robot executes them for you):
- reverse <seconds>: drive backwards (rear is unobserved; keep under 3)
- turn <left|right> <seconds>: spin in place (0.5-3 s)
- forward <seconds>: drive forward (only if sensors show clearance)
- wait <seconds>: do nothing
- leave: drive forward 3 s then turn 2 s (use when the area itself is the problem)

Rules:
- Speed is fixed at 150 (safe minimum). Do not mention speed.
- The ultrasonic and tof measure the FRONT distance. 255 or -1 means no reading.
- If front clearance is above 60 cm, forward or leave is usually right.
- If front is blocked under 30 cm, reverse first, then turn, then check.
- The camera band brightness tells you about shadows: a dark LEFT third means
  an obstacle on the left, so turn RIGHT, and vice versa.
- Keep the total maneuver under 15 seconds.
- Use AT MOST 4 steps. Be decisive: a short plan is a good plan.
- For turn steps include "direction": "left" or "right".

Answer with exactly this JSON format and nothing else:
{{"steps": [{{"action": "reverse", "seconds": 1.5}}, {{"action": "turn", "direction": "left", "seconds": 2.0}}], "reason": "<one short sentence>"}}

{summary}
"""


def ask_llm(summary, model):
    """Query the local Ollama model. Returns (plan_dict, raw_response)."""
    prompt = PROMPT_TEMPLATE.format(summary=summary)
    if model.startswith("qwen3"):
        prompt += "\n/no_think"
    plan_schema = {
        "type": "object",
        "properties": {
            "steps": {
                "type": "array",
                "minItems": 1,
                "maxItems": 4,
                "items": {
                    "type": "object",
                    "properties": {
                        "action": {
                            "type": "string",
                            "enum": sorted(ALLOWED_ACTIONS),
                        },
                        "direction": {"type": "string", "enum": ["left", "right"]},
                        "seconds": {"type": "number"},
                    },
                    "required": ["action", "seconds"],
                    "additionalProperties": False,
                },
            },
            "reason": {"type": "string"},
        },
        "required": ["steps", "reason"],
        "additionalProperties": False,
    }
    try:
        r = requests.post(
            OLLAMA_URL,
            json={
                "model": model,
                "prompt": prompt,
                "stream": False,
                "think": False,
                "format": plan_schema,
                "options": {
                    "temperature": 0.2,   # escapes should be deterministic
                    "num_predict": 200,   # keep the answer short
                },
            },
            timeout=LLM_TIMEOUT_SEC,
        )
        r.raise_for_status()
        raw = r.json().get("response", "")
    except (requests.RequestException, ValueError) as e:
        return None, f"(ollama error: {e})"

    # Extract the JSON object from the response — small models sometimes
    # wrap it in prose or markdown fences.
    try:
        parsed = json.loads(raw)
    except (json.JSONDecodeError, TypeError):
        parsed = None
    if isinstance(parsed, dict) and isinstance(parsed.get("steps"), list):
        reason = parsed.get("reason", "")
        return {
            "steps": parsed["steps"],
            "reason": reason if isinstance(reason, str) else "",
        }, raw

    # Small models frequently emit malformed JSON here (missing brackets,
    # multiple concatenated objects, reasons nested in steps). Rather than
    # fighting the format, extract every step-shaped object with a regex and
    # rebuild the plan from those. Steps are small flat objects:
    #   {"action": "...", "direction": "...", "seconds": N}
    step_re = re.compile(
        r'\{\s*"action"\s*:\s*"(?P<action>[a-z]+)"\s*'
        r'(?:,\s*"direction"\s*:\s*"(?P<direction>[a-z]+)"\s*)?'
        r'(?:,\s*"seconds"\s*:\s*(?P<seconds>[\d.]+)\s*)?'
        r'(?:,\s*"reason"\s*:\s*"[^"]*"\s*)?\}'
    )
    steps = []
    for m in step_re.finditer(raw):
        action = m.group("action")
        if action not in ALLOWED_ACTIONS:
            continue
        try:
            seconds = float(m.group("seconds") or 1.0)
        except ValueError:
            seconds = 1.0
        direction = m.group("direction")
        steps.append({
            "action": action,
            "seconds": seconds,
            "direction": direction if direction in ("left", "right") else None,
        })
    if not steps:
        return None, raw
    # The model sometimes repeats its plan (drafts concatenated); keep only
    # the first pass — the 15 s total cap in validate_plan would truncate
    # anyway, but stopping early keeps the log honest.
    if len(steps) > 4:
        steps = steps[:4]
    # Hoist a reason if the model wrote one anywhere.
    reason_m = re.search(r'"reason"\s*:\s*"([^"]{0,200})"', raw)
    return {"steps": steps, "reason": reason_m.group(1) if reason_m else ""}, raw


# ---------------------------------------------------------------------------
# Plan validation — never trust the model blindly.
# ---------------------------------------------------------------------------

ALLOWED_ACTIONS = {"reverse", "turn", "forward", "wait", "leave"}
MAX_STEP_SEC = 4.0
MAX_TOTAL_SEC = 15.0


def validate_plan(plan):
    """Sanitize the LLM's plan. Returns (steps, warnings)."""
    steps = []
    warnings = []
    total = 0.0
    for raw_step in plan.get("steps", []):
        if not isinstance(raw_step, dict):
            continue
        action = str(raw_step.get("action", "")).strip().lower()
        if action not in ALLOWED_ACTIONS:
            warnings.append(f"dropped unknown action {action!r}")
            continue
        try:
            seconds = float(raw_step.get("seconds", 1.0))
        except (TypeError, ValueError):
            seconds = 1.0
        seconds = max(0.2, min(seconds, MAX_STEP_SEC))
        if action == "turn":
            direction = str(raw_step.get("direction", "right")).strip().lower()
            if direction not in ("left", "right"):
                direction = "right"
        else:
            direction = None
        if total + seconds > MAX_TOTAL_SEC:
            warnings.append(f"truncated plan at {MAX_TOTAL_SEC}s total")
            break
        total += seconds
        steps.append({"action": action, "seconds": seconds, "direction": direction})
    if not steps:
        steps = [{"action": "wait", "seconds": 2.0, "direction": None}]
        warnings.append("plan was empty; defaulted to wait")
    return steps, warnings


# ---------------------------------------------------------------------------
# Execution — the same HTTP interface the explorer uses.
# ---------------------------------------------------------------------------

def execute_plan(steps, ip):
    """Run the validated plan against the robot. Returns True if it ran."""
    base = f"http://{ip}/control"

    def send(var, val):
        try:
            requests.get(base, params={"var": var, "val": str(val)}, timeout=3)
        except requests.RequestException:
            pass

    # Reverse gently: the rear is unobserved.
    send("speed", 150)
    for step in steps:
        action, seconds = step["action"], step["seconds"]
        log(f"  LLM step: {action} {seconds}s"
            + (f" {step['direction']}" if step["direction"] else ""))
        if action == "reverse":
            # Pulsed: short bursts with stops between them keep the
            # momentum low so the robot creeps back instead of bumping
            # whatever is behind it (the rear is unobserved).
            remaining = seconds
            while remaining > 0:
                pulse = min(0.3, remaining)
                send("car", 5)
                time.sleep(pulse)
                send("car", 3)
                remaining -= pulse
                if remaining > 0:
                    time.sleep(0.15)
        elif action == "turn":
            send("car", "2" if step["direction"] == "right" else "4")
            time.sleep(seconds)
            send("car", 3)
        elif action == "forward":
            send("car", 1)
            time.sleep(seconds)
            send("car", 3)
        elif action == "leave":
            send("car", 1)
            time.sleep(3.0)
            send("car", 3)
            time.sleep(0.3)
            send("car", "2")
            time.sleep(2.0)
            send("car", 3)
        elif action == "wait":
            time.sleep(seconds)
        time.sleep(0.3)
    return True


def verify_clearance(ip, before_cm):
    """Check whether the maneuver improved the front clearance."""
    try:
        r = requests.get(f"http://{ip}/status", timeout=6)
        st = r.json()
    except (requests.RequestException, ValueError):
        return None
    us, tof = st.get("ultrasonicCm"), st.get("tofCm")
    readings = [x for x in (us, tof) if isinstance(x, (int, float)) and 0 <= x < 255]
    return max(readings) if readings else None


# ---------------------------------------------------------------------------
# Main intervention flow.
# ---------------------------------------------------------------------------

def run_intervention(ip, run_dir, model, max_retries=2):
    """One full intervention: gather, think, act, verify, report."""
    log("gathering evidence...")
    evidence = gather_evidence(ip, run_dir)
    before = None
    if evidence["status"]:
        us = evidence["status"].get("ultrasonicCm")
        tof = evidence["status"].get("tofCm")
        readings = [x for x in (us, tof)
                    if isinstance(x, (int, float)) and 0 <= x < 255]
        before = max(readings) if readings else None
    log(f"front clearance before: {before if before is not None else 'unknown'}")

    summary = summarize(evidence)
    log(f"asking {model} for an escape plan...")
    plan, raw = ask_llm(summary, model)
    if plan is None:
        log(f"LLM did not return a usable plan: {raw[:200]}")
        return False
    reason = str(plan.get("reason", ""))[:200]
    log(f"LLM reason: {reason}")

    steps, warnings = validate_plan(plan)
    for w in warnings:
        log(f"  plan warning: {w}")

    execute_plan(steps, ip)

    after = verify_clearance(ip, before)
    log(f"front clearance after: {after if after is not None else 'unknown'}")

    # Retry once with a fresh evidence round if the maneuver did not help.
    if after is not None and before is not None and after <= before and max_retries > 0:
        log("no improvement; retrying with fresh evidence...")
        return run_intervention(ip, run_dir, model, max_retries - 1)

    # Write the decision record next to the supervisor's evidence.
    record = run_dir / "LLM-INTERVENTION.md"
    with open(record, "w", encoding="utf-8") as f:
        f.write(f"""# LLM intervention — {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}

**Model:** {model}
**Reason:** {reason}
**Clearance:** {before} cm -> {after} cm

## Plan executed

```json
{json.dumps(steps, indent=2)}
```

## Evidence summary given to the model

```
{summary}
```

## Raw model response

```
{raw}
```
""")
    log(f"decision record written to {record}")
    return True


def restart_run(ip, run_dir, speed):
    """Restart the auto-learn runner after a successful intervention."""
    cmd = [
        sys.executable, str(REPO_ROOT / "tools" / "bobby_auto_learn.py"),
        "--ip", ip,
        "--total-hours", "0.5",
        "--session-minutes", "10",
        "--speed", str(speed),
        "--seed-model", str(run_dir / "learn.json"),
    ]
    log(f"restarting run: {' '.join(cmd)}")
    subprocess.Popen(
        cmd,
        cwd=str(REPO_ROOT),
        stdout=open(run_dir / "llm-restart.log", "a", encoding="utf-8"),
        stderr=subprocess.STDOUT,
    )


def main():
    p = argparse.ArgumentParser(description="Bobby local-LLM intervention agent")
    p.add_argument("--run-dir", required=True, help="the run folder with INTERVENTION.md")
    p.add_argument("--ip", default="192.168.254.105")
    p.add_argument("--model", default=DEFAULT_MODEL,
                   help=f"Ollama model tag (default: {DEFAULT_MODEL})")
    p.add_argument("--speed", type=int, default=150,
                   help="motor speed for the restarted run")
    p.add_argument("--no-restart", action="store_true",
                   help="do not restart the run after intervening")
    args = p.parse_args()

    run_dir = Path(args.run_dir)
    log(f"LLM intervention for {run_dir.name} (model {args.model})")

    ok = run_intervention(args.ip, run_dir, args.model)
    if not ok:
        log("intervention failed; robot left stopped for manual handling")
        sys.exit(1)

    if not args.no_restart:
        restart_run(args.ip, run_dir, args.speed)
    log("done")


if __name__ == "__main__":
    main()
