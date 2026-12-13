"""pipeline.py — the inference worker: preprocess -> detect -> track -> target -> error.

Detection, tracking and target selection run in ONE worker thread on purpose:
the tracker costs well under a millisecond and must see detections strictly in
frame order, so a separate thread would only add a queue hop and a race.
Capture, serial I/O and display each have their own thread.
"""

from __future__ import annotations

import logging
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import TextIO

import numpy as np

from .camera import FramePacket, LatestSlot
from .config import Config
from .detection import Detection, Detector, preprocess
from .filtering import ErrorFilter, nose_to_error
from .servo_controller import ServoController
from .stats import StageStats
from .target import TargetSelector
from .tracking import FaceTracker, TrackState

log = logging.getLogger(__name__)


@dataclass(frozen=True)
class TrackView:
    """Immutable copy of a track for the display thread."""
    id: int
    label: int | None                     # the number shown to the user (None: not confirmed yet)
    state: TrackState
    box: tuple[float, float, float, float]
    nose: tuple[float, float]
    score: float
    velocity: tuple[float, float]
    matched: bool
    history: tuple[tuple[float, float], ...]


@dataclass
class Result:
    seq: int
    t_capture: float
    image: np.ndarray
    detections: list[Detection]
    tracks: list[TrackView]
    target_id: int | None
    raw_error: tuple[float, float] | None
    error: tuple[float, float] | None
    kicking: bool
    timings_ms: dict[str, float] = field(default_factory=dict)


class InferenceWorker(threading.Thread):
    def __init__(self, cfg: Config, frames: LatestSlot[FramePacket], detector: Detector,
                 results: LatestSlot[Result], stats: StageStats,
                 controller: ServoController | None = None,
                 csv_log: TextIO | None = None) -> None:
        super().__init__(name="inference", daemon=True)
        self.cfg = cfg
        self._frames = frames
        self._detector = detector
        self._results = results
        self._stats = stats
        self._controller = controller
        self._csv = csv_log
        self.tracker = FaceTracker(cfg.tracking)
        self.selector = TargetSelector(cfg.target)
        self.filter = ErrorFilter(cfg.filter)
        self._actions: deque[tuple] = deque()
        self._stop = threading.Event()
        self._kick_until = 0.0
        self._kick_axis = "x"
        self._last_target: int | None = None
        self._t0 = time.perf_counter()
        self.frames_processed = 0
        self.error: str | None = None
        if csv_log is not None:
            csv_log.write("t_s,face,raw_dx,raw_dy,sent_dx,sent_dy,kick\n")

    # thread-safe UI hooks: executed inside the worker, so no lock on the tracker
    def request_cycle(self) -> None:
        self._actions.append(("cycle",))

    def request_select(self, x: float, y: float) -> None:
        self._actions.append(("select", x, y))

    def request_kick(self, axis: str) -> None:
        self._actions.append(("kick", axis))

    def stop(self) -> None:
        self._stop.set()

    def _face(self, tid: int | None) -> str:
        """#<label>, as the overlay shows it (the bare id for a face that has none yet)."""
        trk = next((k for k in self.tracker.tracks if k.id == tid), None)
        return f"#{trk.label}" if trk is not None and trk.label is not None else str(tid)

    def _do_actions(self) -> None:
        while self._actions:
            act = self._actions.popleft()
            if act[0] == "cycle":
                log.info("TAB -> face %s", self._face(self.selector.cycle(self.tracker.tracks)))
            elif act[0] == "select":
                tid = self.selector.select_at(self.tracker.tracks, act[1], act[2])
                log.info("click -> face %s", self._face(tid))
            elif act[0] == "kick":
                self._kick_axis = act[1]
                self._kick_until = time.perf_counter() + self.cfg.kick.duration_s
                log.info("kick %s (%+.2f for %.1f s)", act[1], self.cfg.kick.amp,
                         self.cfg.kick.duration_s)

    def process(self, pkt: FramePacket) -> Result:
        t_start = time.perf_counter()
        self._stats.record("frame_age", (t_start - pkt.t_capture) * 1000.0)
        on_frame = getattr(self._detector, "on_frame", None)
        if on_frame is not None:
            on_frame(pkt)
        img = preprocess(pkt.image, self.cfg.detection.input_width, self.cfg.camera.rotate_180)
        t1 = time.perf_counter()
        dets = self._detector.detect(img)
        t2 = time.perf_counter()
        self._do_actions()
        tracks = self.tracker.update(dets, pkt.t_capture)
        target = self.selector.update(tracks, pkt.t_capture)
        tid = target.id if target is not None else None
        if tid != self._last_target:
            self.filter.reset()
            self._last_target = tid
        t3 = time.perf_counter()

        raw = out = None
        kicking = time.perf_counter() < self._kick_until
        if target is not None and target.detection is not None:
            raw = nose_to_error(*target.nose())
            out = self.filter.update(raw[0], raw[1], pkt.t_capture)
            if out is not None and kicking:
                dx, dy = out
                if self._kick_axis == "x":
                    dx = max(-1.0, min(1.0, dx + self.cfg.kick.amp))
                else:
                    dy = max(-1.0, min(1.0, dy + self.cfg.kick.amp))
                out = (dx, dy)
            if out is not None and self._controller is not None:
                age_ms = int((time.perf_counter() - pkt.t_capture) * 1000)
                self._controller.submit_error(out[0], out[1],
                                              int(time.monotonic() * 1000) - age_ms)
        t4 = time.perf_counter()

        self._stats.record("preprocess", (t1 - t_start) * 1000.0)
        self._stats.record("detect", (t2 - t1) * 1000.0)
        self._stats.record("track", (t3 - t2) * 1000.0)
        self._stats.record("control", (t4 - t3) * 1000.0)
        self._stats.record("pipeline", (t4 - pkt.t_capture) * 1000.0)
        if self._csv is not None:
            ts = pkt.t_capture - self._t0
            if raw is None or out is None:
                self._csv.write(f"{ts:.4f},0,,,,,\n")
            else:
                self._csv.write(f"{ts:.4f},1,{raw[0]:.4f},{raw[1]:.4f},{out[0]:.4f},"
                                f"{out[1]:.4f},{self._kick_axis if kicking else ''}\n")

        views = [TrackView(k.id, k.label, k.state, k.box(), k.nose(), k.score, k.velocity,
                           k.detection is not None, tuple(k.history)) for k in tracks]
        return Result(pkt.seq, pkt.t_capture, img, dets, views, tid, raw, out, kicking,
                      {"preprocess": (t1 - t_start) * 1000.0, "detect": (t2 - t1) * 1000.0,
                       "track": (t3 - t2) * 1000.0})

    def run(self) -> None:
        version = 0
        while not self._stop.is_set():
            version, pkt = self._frames.get(version, timeout=0.2)
            if pkt is None:
                continue
            try:
                result = self.process(pkt)
            except Exception as exc:   # noqa: BLE001 — log and keep the loop alive
                self.error = str(exc)
                log.exception("inference failed on frame %d", pkt.seq)
                continue
            self.frames_processed += 1
            self._results.put(result)
