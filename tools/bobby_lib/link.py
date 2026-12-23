import math
import time
from pathlib import Path

import numpy as np

try:
    import cv2
    HAS_CV2 = True
except ImportError:
    HAS_CV2 = False

class LinkAdapter:
    """Adaptive camera resolution/quality based on link quality.

    The firmware's autoquality already shrinks the JPEG at weak RSSI, but it
    only touches quality — not resolution — and it cannot know whether the
    CONSUMER can keep up. This controller watches three signals:

      rssi        — radio link strength (from /status)
      frame_ms    — how long a capture actually took (end-to-end latency)
      frame_bytes — payload size (proxy for bandwidth pressure)

    and steps framesize/quality between three profiles:

      STRONG  : framesize 8 (VGA),    quality 10   — full analysis fidelity
      NORMAL  : framesize 6 (SVGA/2), quality 12   — the usual balance
      WEAK    : framesize 4 (CIF),    quality 15   — keep the loop alive

    Hysteresis: two consecutive readings must cross a boundary before the
    profile changes, so a single slow frame does not thrash the camera
    settings (each change costs the sensor a re-init cycle).

    The analysis features are resolution-independent: the floor band is cut
    as percentages of frame height/width, so VGA and CIF produce comparable
    numbers. Lower resolution mainly costs edge-density precision.
    """

    # (rssi_floor, framesize, quality)
    #
    # framesize 8 = VGA 640x480 — the MINIMUM the analysis can use. The floor
    # band is cut as percentages of frame height, so lower resolutions still
    # produce numbers, but below VGA the band is only ~120 px tall and the
    # sampled grid (every 4th pixel) degenerates: edge density and the
    # near/far split lose the resolution to separate tile seams from noise.
    # So the profiles vary QUALITY, not resolution, below VGA.
    PROFILES = [
        ("weak",  -85, 8, 18),
        ("normal", -72, 8, 12),
        ("strong", -60, 8, 10),
    ]

    def __init__(self, bobby, log):
        self.bobby = bobby
        self.log = log
        self.current = None
        self._pending = None  # (name, count)
        # Cooldown: after a profile change, ignore further changes for this
        # many seconds. Each framesize change costs the sensor a re-init, and
        # RSSI near a boundary oscillates by +-3 dBm naturally.
        self._last_change_at = 0.0
        self.COOLDOWN_SEC = 60.0
        # Hysteresis: consecutive observations required before switching.
        self.HYSTERESIS = 4

    def _profile_for(self, rssi, frame_ms, frame_bytes):
        """Pick a profile from the current measurements."""
        # Latency dominates: a frame that took >4s means the pipeline is
        # saturated regardless of RSSI.
        if frame_ms is not None and frame_ms > 4000:
            return "weak"
        if rssi is None:
            return "normal"
        for name, floor, _, _ in reversed(self.PROFILES):
            if rssi >= floor:
                return name
        return "weak"

    def update(self, rssi, frame_ms, frame_bytes):
        """Feed one observation; returns True if the profile changed."""
        import time as _time

        target = self._profile_for(rssi, frame_ms, frame_bytes)

        if target == self.current:
            self._pending = None
            return False

        # Cooldown: a recent change must settle before another.
        if _time.monotonic() - self._last_change_at < self.COOLDOWN_SEC:
            return False

        # Hysteresis: require several consecutive observations of the new
        # target. RSSI near a boundary oscillates +-3 dBm frame to frame;
        # the explorer cycles every ~2s, so 4 observations spans ~8s of
        # consistent signal.
        if self._pending and self._pending[0] == target:
            self._pending = (target, self._pending[1] + 1)
        else:
            self._pending = (target, 1)
        if self._pending[1] < self.HYSTERESIS:
            return False

        for name, _, framesize, quality in self.PROFILES:
            if name == target:
                self.bobby.send_cmd("framesize", framesize)
                self.bobby.send_cmd("quality", quality)
                self.current = target
                self._pending = None
                self._last_change_at = _time.monotonic()
                self.log(
                    f"  link profile -> {target} "
                    f"(framesize={framesize} quality={quality} "
                    f"rssi={rssi} frame={frame_ms}ms/{frame_bytes}B)"
                )
                return True
        return False


