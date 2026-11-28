"""filtering.py — turns the target's nose position into the error sent to the ESP.

1. median over the last N raw samples (kills isolated keypoint jumps);
2. speed-adaptive low-pass (simplified One-Euro): smooth at rest, fast in motion;
3. lead (velocity extrapolation) ONLY in fine centring (|e| < lead_zone);
4. clamp to [-1, 1], optional deadband, per-frame rate limit, NaN guard.

Times come from the FRAME timestamp, not from when the code happens to run, so
the filter behaves identically regardless of processing jitter.
The stabiliser is reset whenever the target ID changes: never mix two faces.
"""

from __future__ import annotations

import math
from collections import deque

from .config import FilterConfig


def _clamp(v: float) -> float:
    return max(-1.0, min(1.0, v))


class ErrorFilter:
    def __init__(self, cfg: FilterConfig) -> None:
        self.cfg = cfg
        self.reset()

    def reset(self) -> None:
        self._hx: deque[float] = deque(maxlen=self.cfg.median_n)
        self._hy: deque[float] = deque(maxlen=self.cfg.median_n)
        self._t: float | None = None
        self.sx = self.sy = 0.0
        self._out: tuple[float, float] | None = None

    def update(self, ex: float, ey: float, t: float) -> tuple[float, float] | None:
        """Raw error in [-1,1] at frame time t -> filtered error, or None if invalid."""
        if not (math.isfinite(ex) and math.isfinite(ey)):
            return None
        c = self.cfg
        self._hx.append(_clamp(ex))
        self._hy.append(_clamp(ey))
        mx = sorted(self._hx)[len(self._hx) // 2]
        my = sorted(self._hy)[len(self._hy) // 2]

        if self._t is None or not 0.0 < t - self._t < 0.25:
            # first sample (or after a gap): start from the measurement
            self.sx, self.sy = mx, my
            vx = vy = 0.0
        else:
            dt = t - self._t
            speed = math.hypot(mx - self.sx, my - self.sy) / dt
            alpha = c.filt_min + (c.filt_max - c.filt_min) * speed / (speed + c.filt_speed)
            px, py = self.sx, self.sy
            self.sx += alpha * (mx - self.sx)
            self.sy += alpha * (my - self.sy)
            vx, vy = (self.sx - px) / dt, (self.sy - py) / dt
        self._t = t

        ox, oy = self.sx, self.sy
        if math.hypot(ox, oy) < c.lead_zone:
            ox += c.lead_s * vx
            oy += c.lead_s * vy
        ox, oy = _clamp(ox), _clamp(oy)
        if abs(ox) < c.deadband:
            ox = 0.0
        if abs(oy) < c.deadband:
            oy = 0.0
        if self._out is not None:
            px, py = self._out
            ox = px + max(-c.max_step, min(c.max_step, ox - px))
            oy = py + max(-c.max_step, min(c.max_step, oy - py))
        self._out = (ox, oy)
        return ox, oy


def nose_to_error(nose_x: float, nose_y: float) -> tuple[float, float]:
    """Normalised image coordinates [0,1] -> error [-1,1] from the image centre."""
    return 2.0 * nose_x - 1.0, 2.0 * nose_y - 1.0
