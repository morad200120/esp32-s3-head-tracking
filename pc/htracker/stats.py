"""stats.py — thread-safe per-stage latency and rate statistics."""

from __future__ import annotations

import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Callable


@dataclass(frozen=True)
class Summary:
    count: int
    rate_hz: float
    mean_ms: float
    p50_ms: float
    p95_ms: float
    max_ms: float


def _percentile(sorted_vals: list[float], q: float) -> float:
    if not sorted_vals:
        return 0.0
    k = (len(sorted_vals) - 1) * q
    lo = int(k)
    hi = min(lo + 1, len(sorted_vals) - 1)
    return sorted_vals[lo] + (sorted_vals[hi] - sorted_vals[lo]) * (k - lo)


class StageStats:
    """record(stage, ms) from any thread; summary() over a sliding time window."""

    def __init__(self, window_s: float = 2.0, clock: Callable[[], float] = time.perf_counter):
        self._window = window_s
        self._clock = clock
        self._lock = threading.Lock()
        self._data: dict[str, deque[tuple[float, float]]] = {}
        self._totals: dict[str, int] = {}

    def record(self, stage: str, ms: float, t: float | None = None) -> None:
        t = self._clock() if t is None else t
        with self._lock:
            q = self._data.setdefault(stage, deque(maxlen=4096))
            q.append((t, ms))
            self._totals[stage] = self._totals.get(stage, 0) + 1

    def summary(self, stage: str, now: float | None = None) -> Summary:
        now = self._clock() if now is None else now
        with self._lock:
            pts = [(t, v) for t, v in self._data.get(stage, ()) if t >= now - self._window]
        if not pts:
            return Summary(0, 0.0, 0.0, 0.0, 0.0, 0.0)
        vals = sorted(v for _, v in pts)
        span = pts[-1][0] - pts[0][0]
        rate = (len(pts) - 1) / span if span > 0 and len(pts) > 1 else 0.0
        return Summary(len(pts), rate, sum(vals) / len(vals), _percentile(vals, 0.5),
                       _percentile(vals, 0.95), vals[-1])

    def stages(self) -> list[str]:
        with self._lock:
            return list(self._data)

    def total(self, stage: str) -> int:
        with self._lock:
            return self._totals.get(stage, 0)

    def table(self, now: float | None = None) -> str:
        rows = [f"{'stage':<14}{'Hz':>8}{'mean':>9}{'p50':>9}{'p95':>9}{'max':>9}  (ms)"]
        for st in self.stages():
            s = self.summary(st, now)
            rows.append(f"{st:<14}{s.rate_hz:8.1f}{s.mean_ms:9.2f}{s.p50_ms:9.2f}"
                        f"{s.p95_ms:9.2f}{s.max_ms:9.2f}")
        return "\n".join(rows)
