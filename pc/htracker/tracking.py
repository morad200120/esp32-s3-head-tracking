"""tracking.py — multi-face tracker with persistent IDs.

Per frame:  predict (constant-velocity Kalman)  ->  gated cascade association
(Hungarian on a cost made of IoU, normalised centre distance and size ratio)
->  state machine update.

Track states:
    TENTATIVE  new, needs `confirm_hits` CONSECUTIVE hits; one miss = ghost, deleted
    CONFIRMED  matched this frame
    LOST       missed; coasts on the prediction (damped velocity) for `lost_s`
    HIBERNATED missed longer; frozen at the last measured box, re-acquirable only
               by a confident detection inside a gate that grows with time
    DELETED    gone; its ID is never reused. The number shown to the user (label) is:
               it goes back to the pool, so a face coming back is not "a new one"

Association priority (cascade): CONFIRMED/LOST first, then TENTATIVE, then
HIBERNATED, so a new or returning face can never steal a detection that an
active track explains. A confirmed track never changes ID: the only way to
"swap" would be a wrong association, which gating + prediction prevent.
"""

from __future__ import annotations

import heapq
import itertools
from collections import deque
from dataclasses import dataclass, field
from enum import Enum

import numpy as np

from .config import TrackingConfig
from .detection import Detection

INF_COST = 1e6


class TrackState(Enum):
    TENTATIVE = "tentative"
    CONFIRMED = "confirmed"
    LOST = "lost"
    HIBERNATED = "hibernated"
    DELETED = "deleted"


def hungarian(cost: np.ndarray) -> list[tuple[int, int]]:
    """Minimum-cost assignment for a rectangular matrix (rows, cols).

    O(n^3) potentials algorithm. Returns (row, col) pairs; pairs whose cost is
    >= INF_COST (gated out) are NOT returned.
    """
    n_rows, n_cols = cost.shape
    if n_rows == 0 or n_cols == 0:
        return []
    transposed = n_rows > n_cols
    a = cost.T if transposed else cost
    n, m = a.shape                       # n <= m
    u = np.zeros(n + 1)
    v = np.zeros(m + 1)
    p = np.zeros(m + 1, dtype=int)       # p[j] = row (1-based) assigned to col j
    way = np.zeros(m + 1, dtype=int)
    for i in range(1, n + 1):
        p[0] = i
        j0 = 0
        minv = np.full(m + 1, np.inf)
        used = np.zeros(m + 1, dtype=bool)
        while True:
            used[j0] = True
            i0 = p[j0]
            delta = np.inf
            j1 = 0
            for j in range(1, m + 1):
                if not used[j]:
                    cur = a[i0 - 1, j - 1] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j] = cur
                        way[j] = j0
                    if minv[j] < delta:
                        delta = minv[j]
                        j1 = j
            for j in range(m + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break
    pairs = []
    for j in range(1, m + 1):
        if p[j]:
            r, c = p[j] - 1, j - 1
            if transposed:
                r, c = c, r
            if cost[r, c] < INF_COST:
                pairs.append((r, c))
    return pairs


class KalmanBox:
    """State [cx, cy, h, vx, vy, vh], measurement [cx, cy, h]; normalised units."""

    def __init__(self, cx: float, cy: float, h: float, cfg: TrackingConfig) -> None:
        self.cfg = cfg
        self.x = np.array([cx, cy, h, 0.0, 0.0, 0.0])
        s_p = cfg.meas_noise * h
        s_v = 1.0 * h                     # unknown initial speed: ~1 face height / s
        self.P = np.diag([s_p, s_p, s_p, s_v, s_v, s_v]) ** 2
        self._H = np.hstack([np.eye(3), np.zeros((3, 3))])

    def predict(self, dt: float) -> None:
        if dt <= 0:
            return
        F = np.eye(6)
        F[0, 3] = F[1, 4] = F[2, 5] = dt
        # piecewise white acceleration: Q = G G^T sigma_a^2, G = [dt^2/2, dt]
        sa2 = (self.cfg.accel_noise * max(self.x[2], 1e-3)) ** 2
        q = np.array([[dt ** 4 / 4, dt ** 3 / 2], [dt ** 3 / 2, dt ** 2]]) * sa2
        Q = np.zeros((6, 6))
        for k in range(3):
            Q[np.ix_([k, k + 3], [k, k + 3])] = q
        self.x = F @ self.x
        self.x[2] = max(self.x[2], 1e-3)
        self.P = F @ self.P @ F.T + Q

    def update(self, cx: float, cy: float, h: float) -> None:
        s_m = self.cfg.meas_noise * max(h, 1e-3)
        R = np.eye(3) * s_m ** 2
        z = np.array([cx, cy, h])
        S = self._H @ self.P @ self._H.T + R
        K = self.P @ self._H.T @ np.linalg.inv(S)
        self.x = self.x + K @ (z - self._H @ self.x)
        self.P = (np.eye(6) - K @ self._H) @ self.P

    def mahalanobis2(self, cx: float, cy: float, h: float) -> float:
        s_m = self.cfg.meas_noise * max(h, 1e-3)
        S = self._H @ self.P @ self._H.T + np.eye(3) * s_m ** 2
        r = np.array([cx, cy, h]) - self._H @ self.x
        return float(r @ np.linalg.solve(S, r))

    def damp_velocity(self, factor: float) -> None:
        self.x[3:] *= factor

    def freeze(self, cx: float, cy: float, h: float) -> None:
        self.x[:3] = (cx, cy, h)
        self.x[3:] = 0.0


@dataclass
class Track:
    id: int
    state: TrackState
    kf: KalmanBox
    aspect: float                      # w / h, smoothed
    nose_off: tuple[float, float]      # nose - centre, in units of (w, h)
    score: float
    created: float
    last_seen: float
    label: int | None = None             # number shown to the user; unlike the id it is reused
    hits: int = 1
    reacquired: int = 0
    detection: Detection | None = None     # matched detection of THIS frame
    last_box: tuple[float, float, float] = (0.0, 0.0, 0.0)   # last measured cx, cy, h
    history: deque = field(default_factory=lambda: deque(maxlen=30))

    @property
    def cx(self) -> float:
        return float(self.kf.x[0])

    @property
    def cy(self) -> float:
        return float(self.kf.x[1])

    @property
    def h(self) -> float:
        return float(self.kf.x[2])

    @property
    def w(self) -> float:
        return self.h * self.aspect

    @property
    def velocity(self) -> tuple[float, float]:
        return float(self.kf.x[3]), float(self.kf.x[4])

    def box(self) -> tuple[float, float, float, float]:
        return self.cx - self.w / 2, self.cy - self.h / 2, self.w, self.h

    def nose(self) -> tuple[float, float]:
        """Measured nose if matched this frame, else the predicted nose."""
        if self.detection is not None:
            return self.detection.nose_x, self.detection.nose_y
        return (self.cx + self.nose_off[0] * self.w, self.cy + self.nose_off[1] * self.h)

    def contains(self, x: float, y: float) -> bool:
        bx, by, bw, bh = self.box()
        return bx <= x <= bx + bw and by <= y <= by + bh

    @property
    def active(self) -> bool:
        return self.state in (TrackState.CONFIRMED, TrackState.LOST)


def iou(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> float:
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    ix = max(0.0, min(ax + aw, bx + bw) - max(ax, bx))
    iy = max(0.0, min(ay + ah, by + bh) - max(ay, by))
    inter = ix * iy
    union = aw * ah + bw * bh - inter
    return inter / union if union > 0 else 0.0


@dataclass
class TrackerMetrics:
    created: int = 0
    confirmed: int = 0
    ghosts: int = 0          # tentative tracks deleted before confirmation
    deleted: int = 0         # confirmed tracks that expired
    reacquired: int = 0      # hibernated tracks matched again


class FaceTracker:
    def __init__(self, cfg: TrackingConfig) -> None:
        self.cfg = cfg
        self.tracks: list[Track] = []
        self.metrics = TrackerMetrics()
        self._ids = itertools.count(1)
        self._labels = itertools.count(1)      # numbers shown to the user ...
        self._free_labels: list[int] = []      # ... and the ones given back by deleted tracks
        self._last_t: float | None = None

    # --- cost -----------------------------------------------------------------
    def _cost(self, trk: Track, det: Detection, gate: float, motion_gate: bool) -> float:
        h_t = trk.h
        ratio = max(det.h / h_t, h_t / det.h) if h_t > 0 and det.h > 0 else INF_COST
        if ratio > self.cfg.max_size_ratio:
            return INF_COST
        dist = float(np.hypot(det.cx - trk.cx, det.cy - trk.cy)) / max(h_t, det.h)
        if dist > gate:
            return INF_COST
        # Motion gate: the detection must be where the Kalman prediction (with its
        # uncertainty) says the face can be. Stops a confirmed track from jumping
        # onto another face when its own detection is missing for a frame.
        if (motion_gate and dist > self.cfg.min_gate
                and trk.kf.mahalanobis2(det.cx, det.cy, det.h) > self.cfg.gate_chi2):
            return INF_COST
        ov = iou(trk.box(), (det.x, det.y, det.w, det.h))
        c = self.cfg
        return (c.iou_weight * (1.0 - ov) + c.dist_weight * dist / gate
                + c.size_weight * (ratio - 1.0) / (c.max_size_ratio - 1.0))

    def _match(self, tracks: list[Track], dets: list[Detection], det_idx: list[int],
               t: float, hibernated: bool = False) -> tuple[list[tuple[Track, int]], list[int]]:
        if not tracks or not det_idx:
            return [], det_idx
        cost = np.full((len(tracks), len(det_idx)), INF_COST)
        for i, trk in enumerate(tracks):
            gate = self.cfg.max_center_dist
            if hibernated:
                gate += self.cfg.hibernate_gate_growth * (t - trk.last_seen)
            for j, d in enumerate(det_idx):
                det = dets[d]
                if hibernated and det.score < self.cfg.confirm_min_score:
                    continue        # conservative re-identification
                cost[i, j] = self._cost(trk, det, gate, motion_gate=not hibernated)
        pairs = hungarian(cost)
        used = {j for _, j in pairs}
        matches = [(tracks[i], det_idx[j]) for i, j in pairs]
        return matches, [d for k, d in enumerate(det_idx) if k not in used]

    # --- update -----------------------------------------------------------------
    def update(self, dets: list[Detection], t: float) -> list[Track]:
        dt = 0.0 if self._last_t is None else max(0.0, t - self._last_t)
        self._last_t = t
        for trk in self.tracks:
            trk.detection = None
            if trk.state in (TrackState.CONFIRMED, TrackState.LOST, TrackState.TENTATIVE):
                trk.kf.predict(dt)
                if trk.state == TrackState.LOST:
                    trk.kf.damp_velocity(self.cfg.velocity_decay)

        remaining = list(range(len(dets)))
        by_state = lambda *s: [k for k in self.tracks if k.state in s]   # noqa: E731
        m1, remaining = self._match(by_state(TrackState.CONFIRMED, TrackState.LOST),
                                    dets, remaining, t)
        m2, remaining = self._match(by_state(TrackState.TENTATIVE), dets, remaining, t)
        m3, remaining = self._match(by_state(TrackState.HIBERNATED), dets, remaining, t,
                                    hibernated=True)
        matched = {id(trk) for trk, _ in m1 + m2 + m3}

        for trk, d in m1 + m2 + m3:
            self._apply_hit(trk, dets[d], t)
        for trk in self.tracks:
            if id(trk) not in matched:
                self._apply_miss(trk, t)
        for d in remaining:
            if dets[d].score >= self.cfg.confirm_min_score:
                self._spawn(dets[d], t)

        self.tracks = [k for k in self.tracks if k.state != TrackState.DELETED]
        return self.tracks

    def _apply_hit(self, trk: Track, det: Detection, t: float) -> None:
        if trk.state == TrackState.HIBERNATED:
            trk.kf.freeze(det.cx, det.cy, det.h)      # restart motion model cleanly
            trk.reacquired += 1
            self.metrics.reacquired += 1
            trk.state = TrackState.CONFIRMED
        else:
            trk.kf.update(det.cx, det.cy, det.h)
        trk.hits += 1
        trk.last_seen = t
        trk.score = det.score
        trk.detection = det
        trk.last_box = (det.cx, det.cy, det.h)
        a = det.w / det.h if det.h > 0 else trk.aspect
        trk.aspect += 0.2 * (a - trk.aspect)
        off = ((det.nose_x - det.cx) / det.w, (det.nose_y - det.cy) / det.h)
        trk.nose_off = (trk.nose_off[0] + 0.3 * (off[0] - trk.nose_off[0]),
                        trk.nose_off[1] + 0.3 * (off[1] - trk.nose_off[1]))
        if trk.state == TrackState.TENTATIVE:
            if det.score < self.cfg.confirm_min_score:
                trk.hits = 1         # confirmation needs CONSECUTIVE confident hits
            elif trk.hits >= self.cfg.confirm_hits:
                trk.state = TrackState.CONFIRMED
                self.metrics.confirmed += 1
                self._assign_label(trk)
        elif trk.state == TrackState.LOST:
            trk.state = TrackState.CONFIRMED
        trk.history.append((trk.cx, trk.cy))

    def _apply_miss(self, trk: Track, t: float) -> None:
        unseen = t - trk.last_seen
        if trk.state == TrackState.TENTATIVE:
            trk.state = TrackState.DELETED
            self.metrics.ghosts += 1
        elif trk.state == TrackState.CONFIRMED:
            trk.state = TrackState.LOST
        if trk.state == TrackState.LOST and unseen > self.cfg.lost_s:
            trk.state = TrackState.HIBERNATED
            trk.kf.freeze(*trk.last_box)
        if trk.state == TrackState.HIBERNATED and unseen > self.cfg.hibernate_s:
            trk.state = TrackState.DELETED
            self.metrics.deleted += 1
            self._release_label(trk)
        if trk.state == TrackState.LOST:
            trk.history.append((trk.cx, trk.cy))

    def _assign_label(self, trk: Track) -> None:
        # Given when the face is confirmed (a ghost never takes a number), back when the
        # track is deleted. The id must stay unique because the target lock refers to it;
        # the label is what the user sees, so a face coming back is not "a new one".
        trk.label = heapq.heappop(self._free_labels) if self._free_labels else next(self._labels)

    def _release_label(self, trk: Track) -> None:
        if trk.label is not None:
            heapq.heappush(self._free_labels, trk.label)
            trk.label = None

    def _spawn(self, det: Detection, t: float) -> None:
        trk = Track(
            id=next(self._ids),
            state=TrackState.TENTATIVE if self.cfg.confirm_hits > 1 else TrackState.CONFIRMED,
            kf=KalmanBox(det.cx, det.cy, det.h, self.cfg),
            aspect=det.w / det.h if det.h > 0 else 0.8,
            nose_off=((det.nose_x - det.cx) / det.w, (det.nose_y - det.cy) / det.h),
            score=det.score, created=t, last_seen=t, detection=det,
            last_box=(det.cx, det.cy, det.h),
            history=deque(maxlen=self.cfg.history),
        )
        trk.history.append((det.cx, det.cy))
        self.metrics.created += 1
        if trk.state == TrackState.CONFIRMED:
            self.metrics.confirmed += 1
            self._assign_label(trk)
        self.tracks.append(trk)
