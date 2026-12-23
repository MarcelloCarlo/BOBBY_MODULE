import math
import time
from pathlib import Path

import numpy as np

try:
    import cv2
    HAS_CV2 = True
except ImportError:
    HAS_CV2 = False

# ---------------------------------------------------------------------------
# LLM BEHAVIOR ADVISOR
#
# The two-speed architecture: the scripted layer keeps realtime reflexes
# (2s/cycle, all collision safety), while the local LLM picks the STRATEGY
# every ~20s. Strategy changes need judgment, not latency — so a 1.5B model
# on an old CPU (17-55s per decision) is fast enough to steer behavior
# continuously, not just intervene when stuck.
#
# The advisor sees the same semantic scene summary the intervention agent
# uses (obstacle position, wall direction, motion, revisits) plus the run's
# recent counters, and answers with ONE strategy tag from a fixed set. The
# decision ladder's parameters shift accordingly:
#
#   explore      - balanced defaults (the baseline)
#   cautious     - wider avoid threshold, shorter bursts, no tight cruise
#   aggressive   - lower avoid threshold, longer bursts, cruise more
#   leave_area   - prefer open headings, longer drive-outs
#   wait         - hold position (person/pet in the way)
#
# The LLM NEVER issues motor commands. It only shifts parameters; the
# scripted reflexes stay fully in control of every wheel movement.
# ---------------------------------------------------------------------------
STRATEGY_PROMPT = """Robot strategy check. The robot's sensors computed the strategy "{proposed}".
Situation: {summary}
Behavior: {stats}

Is "{proposed}" sensible for this situation? Reply YES or NO. If NO, reply with a better word from: explore, cautious, aggressive, leave_area, wait."""


class StrategyAdvisor:
    """Periodically consults the local LLM about the computed strategy.

    MEASURED (2026-12-22): qwen2.5:1.5b cannot reliably classify a
    multi-condition situation from scratch - it anchors on list position
    and answers near chance. But it CAN verify a computed proposal:
    given "the sensors computed cautious; obstacle 32cm ahead, clearance
    0cm left" it reliably answers YES, and flags genuinely wrong
    proposals.

    So the division of labor is: the scripted layer COMPUTES the
    strategy from the same thresholds it already uses (deterministic,
    instant, correct), and the LLM VETOES or adjusts when the computed
    choice looks wrong given the full context (e.g. the counters say
    explore, but the robot has revisited the same spot 4 times - the
    LLM can override to leave_area).

    The LLM never issues motor commands; it only shifts decision-ladder
    parameters via apply().
    """

    STRATEGIES = ("explore", "cautious", "aggressive", "leave_area", "wait")

    def __init__(self, model, log, interval_sec=20.0):
        self.model = model
        self.log = log
        self.interval = interval_sec
        self.strategy = "explore"
        self.last_ask = 0.0
        self.available = False
        try:
            import requests as _r
            _r.get("http://localhost:11434/api/version", timeout=3)
            self.available = True
        except Exception:
            self.log("strategy advisor: off (ollama unreachable)")

    def compute(self, scene_summary, stats_line):
        """Deterministic strategy from the measured conditions. This is
        the proposal the LLM verifies."""
        # Parse the numbers back out of the summary the caller built.
        import re as _re
        us_m = _re.search(r"us=(\d+)cm", scene_summary)
        tof_m = _re.search(r"tof=(\d+)cm", scene_summary)
        mot_m = _re.search(r"motion (\d+)%", scene_summary)
        rev_m = _re.search(r"revisits=(\d+)", stats_line)
        us = int(us_m.group(1)) if us_m else 255
        tof = int(tof_m.group(1)) if tof_m else 255
        mot = int(mot_m.group(1)) if mot_m else 0
        rev = int(rev_m.group(1)) if rev_m else 1
        front = min(x for x in (us, tof) if 0 <= x < 255) if any(0 <= x < 255 for x in (us, tof)) else 999
        if mot >= 8 and front < 100:
            return "wait"
        if rev > 2:
            return "leave_area"
        if front < 60:
            return "cautious"
        if front > 130:
            return "aggressive"
        return "explore"

    def maybe_advise(self, scene_summary, stats_line):
        """Compute the strategy, then let the LLM confirm or override.
        Returns the current strategy."""
        import time as _t
        now = _t.monotonic()
        if now - self.last_ask < self.interval:
            return self.strategy
        self.last_ask = now
        if not self.available:
            return self.strategy

        proposed = self.compute(scene_summary, stats_line)
        if proposed == self.strategy:
            return self.strategy   # no change to verify

        try:
            import requests as _r
            prompt = STRATEGY_PROMPT.format(
                proposed=proposed, summary=scene_summary, stats=stats_line
            )
            if self.model.startswith("qwen3"):
                prompt += "\n/no_think"
            r = _r.post(
                "http://localhost:11434/api/generate",
                json={
                    "model": self.model,
                    "prompt": prompt,
                    "stream": False,
                    "keep_alive": -1,
                    "think": False,
                    "format": {
                        "type": "string",
                        "enum": ["yes", *self.STRATEGIES],
                    },
                    "options": {"temperature": 0.2, "num_predict": 16},
                },
                timeout=90,
            )
            answer = r.json().get("response", "").strip().strip('"').lower()
            if answer.startswith("yes"):
                self.log(f"  STRATEGY: {self.strategy} -> {proposed} (llm confirmed)")
                self.strategy = proposed
            else:
                # The LLM disagreed; accept its alternative if valid.
                for s in self.STRATEGIES:
                    if s in answer:
                        self.log(f"  STRATEGY: {self.strategy} -> {s} (llm override of {proposed})")
                        self.strategy = s
                        break
                else:
                    # Unusable answer: trust the deterministic computation.
                    self.log(f"  STRATEGY: {self.strategy} -> {proposed} (llm unclear, computed)")
                    self.strategy = proposed
        except Exception:
            # LLM unreachable: fall back to the computed strategy.
            self.log(f"  STRATEGY: {self.strategy} -> {proposed} (llm offline, computed)")
            self.strategy = proposed
        return self.strategy

    def apply(self, args, conservative=False):
        """Shift the decision-ladder parameters for the current strategy.
        Mutates args in place; the ladder reads them every cycle."""
        if conservative and self.strategy == "aggressive":
            self.strategy = "cautious"
            self.log("  STRATEGY: aggressive rejected (conservative run)")
        if self.strategy == "cautious":
            args.ultrasonic_floor_cm = max(args.ultrasonic_floor_cm, 70)
            args.slow_approach_cm = max(args.slow_approach_cm, 110)
            args.burst_ms = min(args.burst_ms, 120)
        elif self.strategy == "aggressive":
            args.ultrasonic_floor_cm = min(args.ultrasonic_floor_cm, 50)
            args.slow_approach_cm = min(args.slow_approach_cm, 80)
            args.burst_ms = max(args.burst_ms, 250)
        elif self.strategy == "leave_area":
            # Longer drive-outs; the leave-area bias handles the rest.
            args.burst_ms = max(args.burst_ms, 200)
        # explore/wait: keep the caller's baseline.

#
# Backprojection answers a question the luma statistics cannot: WHICH pixels
# are floor, not just whether the band averages look odd. A dark shadow and a
# black chair leg have identical luma; in hue+value they are nothing alike.
#
# MEASURED on this room (2026-12-21): hue and saturation overlap heavily
# between clear floor and obstacles (hue 72-91, sat 71-120 across both
# classes) — the floor and the furniture are colour-similar. Value separates
# them far better, so the histogram is 3D over hue/sat/value rather than the
# conventional 2D hue/sat.
#
# The histogram is learned online from frames the classifier already judged
# "clear", so it adapts to the actual floor under the actual lighting — the
# same philosophy as the centroid model.
