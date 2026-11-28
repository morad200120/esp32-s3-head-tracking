"""sim.py — hardware-free simulation: synthetic faces, detector, camera and ESP32.

Used by the integration tests, by `main.py --sim` and by `benchmark.py tracking`.
The synthetic detector reproduces YuNet's failure modes that cause ID swaps:
position noise, random dropouts, occlusion when faces overlap, and ghosts.
"""

from __future__ import annotations

import math
import random
import time
from dataclasses import dataclass
from typing import Callable

import cv2
import numpy as np

from .camera import CameraInfo, FramePacket
from .config import TargetConfig, TrackingConfig
from .detection import Detection
from .esp32_protocol import (AckResult, EspState, FLAG_ARMED, FLAG_HW_OK, Frame,
                             FrameParser, MsgType, Status, ack_payload,
                             decode_error, encode)
from .target import TargetSelector
from .tracking import FaceTracker


# --- scene ----------------------------------------------------------------------
@dataclass
class SimFace:
    gid: int
    path: Callable[[float], tuple[float, float]]    # t -> (cx, cy), normalised
    h: float = 0.25
    aspect: float = 0.8


def crossing_scene(period_s: float = 4.0) -> list[SimFace]:
    """Two faces walking past each other (with overlap) back and forth."""
    def a(t: float) -> tuple[float, float]:
        return 0.5 + 0.35 * math.sin(2 * math.pi * t / period_s), 0.45
    def b(t: float) -> tuple[float, float]:
        return 0.5 - 0.35 * math.sin(2 * math.pi * t / period_s), 0.55
    return [SimFace(1, a, h=0.26), SimFace(2, b, h=0.22)]


@dataclass
class SimNoise:
    pos_sigma: float = 0.004
    dropout: float = 0.10
    occlusion_dropout: float = 0.6     # P(miss) of the smaller face when overlapping
    ghost_rate: float = 0.03
    seed: int = 1


class SimDetector:
    """Returns noisy detections of the scene; remembers which face made each one."""

    def __init__(self, faces: list[SimFace], noise: SimNoise | None = None) -> None:
        self.faces = faces
        self.noise = noise or SimNoise()
        self.rng = random.Random(self.noise.seed)
        self.t = 0.0
        self.provenance: dict[int, int] = {}    # id(Detection) -> gid (0 = ghost)

    def on_frame(self, pkt: FramePacket) -> None:
        self.t = pkt.t_capture

    def visible(self, t: float) -> list[tuple[SimFace, float, float]]:
        return [(f, *f.path(t)) for f in self.faces]

    def detect(self, image: np.ndarray | None = None) -> list[Detection]:
        n = self.noise
        self.provenance.clear()
        vis = self.visible(self.t)
        out: list[Detection] = []
        for f, cx, cy in vis:
            if self.rng.random() < n.dropout:
                continue
            occluded = any(o is not f and abs(cx - ox) < (f.h * f.aspect) * 0.8
                           and o.h > f.h for o, ox, _ in vis)
            if occluded and self.rng.random() < n.occlusion_dropout:
                continue
            cx += self.rng.gauss(0, n.pos_sigma)
            cy += self.rng.gauss(0, n.pos_sigma)
            h = f.h * (1 + self.rng.gauss(0, 0.02))
            w = h * f.aspect
            det = Detection(cx - w / 2, cy - h / 2, w, h, cx, cy + 0.05 * h,
                            min(0.99, 0.85 + self.rng.gauss(0, 0.05)))
            self.provenance[id(det)] = f.gid
            out.append(det)
        if self.rng.random() < n.ghost_rate:
            h = self.rng.uniform(0.05, 0.15)
            gx, gy = self.rng.uniform(0.1, 0.9), self.rng.uniform(0.1, 0.9)
            det = Detection(gx - h * 0.4, gy - h / 2, h * 0.8, h, gx, gy,
                            self.rng.uniform(0.6, 0.8))
            self.provenance[id(det)] = 0
            out.append(det)
        return out


class SimCamera:
    """FrameSource: renders the scene as a MONO 2-D image (like a GREY OV9281)."""

    def __init__(self, faces: list[SimFace], width: int = 640, height: int = 400,
                 fps: float = 60.0, realtime: bool = True) -> None:
        self.faces, self.w, self.h, self.fps, self.realtime = faces, width, height, fps, realtime
        self._t0 = time.perf_counter()
        self._next = self._t0
        self._n = 0

    def read(self) -> tuple[bool, np.ndarray]:
        if self.realtime:
            self._next += 1.0 / self.fps
            delay = self._next - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
        t = time.perf_counter()
        img = np.full((self.h, self.w), 60, np.uint8)
        self._n += 1
        img[:32, :32] = self._n % 200     # a real sensor's noise makes every frame distinct
        for f in self.faces:
            cx, cy = f.path(t)
            cv2.ellipse(img, (int(cx * self.w), int(cy * self.h)),
                        (int(f.h * f.aspect * self.w / 2), int(f.h * self.h / 2)),
                        0, 0, 360, 170 + 30 * f.gid, -1)
        return True, img

    def release(self) -> None:
        pass


def sim_opener(faces: list[SimFace]):
    def opener(cfg):
        cam = SimCamera(faces, cfg.width, cfg.height, cfg.fps)
        return cam, CameraInfo("sim", cfg.width, cfg.height, "GREY", cfg.fps,
                               0.0, 0.0, 0.0, 1, True)
    return opener


# --- offline evaluation (no threads, deterministic) ------------------------------
@dataclass
class EvalResult:
    frames: int
    idsw: int                  # a ground-truth face changed track ID (incl. fragmentation)
    swaps: int                 # a track ID moved from one real face to ANOTHER (the bug)
    target_switches: int       # followed face changed identity without user input
    ghost_tracks_confirmed: int
    tracks_created: int


class LegacySelector:
    """The pre-rebuild selection rule (nearest nose, no gate) — kept for comparison."""

    def __init__(self, acq_frames: int = 4, grace_s: float = 0.5) -> None:
        self.nose: tuple[float, float] | None = None
        self.seen = 0
        self.lost_since: float | None = None
        self.acq, self.grace = acq_frames, grace_s

    def step(self, dets: list[Detection], t: float) -> Detection | None:
        if dets:
            self.lost_since = None
            if self.nose is not None:
                d = min(dets, key=lambda f: (f.nose_x - self.nose[0]) ** 2
                        + (f.nose_y - self.nose[1]) ** 2)
            else:
                self.seen += 1
                d = max(dets, key=lambda f: f.w * f.h)
                if self.seen < self.acq:
                    return None
            self.nose = (d.nose_x, d.nose_y)
            return d
        self.seen = 0
        if self.lost_since is None:
            self.lost_since = t
        if t - self.lost_since > self.grace:
            self.nose = None
        return None


def evaluate(faces: list[SimFace], noise: SimNoise, seconds: float = 20.0, fps: float = 60.0,
             tracking: TrackingConfig | None = None, policy: str = "tracker") -> EvalResult:
    det = SimDetector(faces, noise)
    tracker = FaceTracker(tracking or TrackingConfig())
    selector = TargetSelector(TargetConfig())
    legacy = LegacySelector()
    gt_track: dict[int, int] = {}
    track_gt: dict[int, int] = {}
    idsw = 0
    swaps = 0
    target_gid: int | None = None
    target_switches = 0
    ghosts_confirmed: set[int] = set()
    n = int(seconds * fps)
    for i in range(n):
        t = i / fps
        det.t = t
        dets = det.detect()
        prov = dict(det.provenance)
        if policy == "legacy":
            chosen = legacy.step(dets, t)
            gid = prov.get(id(chosen)) if chosen is not None else None
        else:
            tracks = tracker.update(dets, t)
            for trk in tracks:
                if trk.detection is None:
                    continue
                g = prov.get(id(trk.detection), 0)
                if g == 0:
                    if trk.state.value == "confirmed":
                        ghosts_confirmed.add(trk.id)
                    continue
                if trk.state.value != "confirmed":
                    continue
                prev = gt_track.get(g)
                if prev is not None and prev != trk.id:
                    idsw += 1
                if track_gt.get(trk.id, g) != g:
                    swaps += 1
                gt_track[g] = trk.id
                track_gt[trk.id] = g
            tgt = selector.update(tracks, t)
            gid = track_gt.get(tgt.id) if tgt is not None and tgt.detection is not None else None
        if gid:
            if target_gid is not None and gid != target_gid:
                target_switches += 1
            target_gid = gid
    return EvalResult(n, idsw, swaps, target_switches, len(ghosts_confirmed),
                      tracker.metrics.created)


# --- fake ESP32 -------------------------------------------------------------------
class FakeEsp:
    """SerialPort double that speaks the real protocol (and its watchdog)."""

    def __init__(self, clock: Callable[[], float] = time.monotonic, hw_ok: bool = True,
                 link_timeout_s: float = 0.5, status_hz: float = 10.0) -> None:
        self.clock = clock
        self.hw_ok = hw_ok
        self.link_timeout_s = link_timeout_s
        self.status_period = 1.0 / status_hz
        self.parser = FrameParser()
        self.armed = False
        self.state = EspState.DISARMED
        self.errors: list[tuple[float, float, int]] = []
        self.commands: list[MsgType] = []
        self.rx_ok = 0
        self.last_rx = clock()
        self.last_ts = 0
        self.closed = False
        self.drop_acks = False
        self.fail_writes = False
        self._out = bytearray()
        self._seq = 0
        self._last_status = -1e9

    def _emit(self, typ: MsgType, payload: bytes) -> None:
        self._seq = (self._seq + 1) & 0xFF
        self._out += encode(Frame(self._seq, int(typ), payload))

    def _tick(self) -> None:
        now = self.clock()
        if self.armed and now - self.last_rx > self.link_timeout_s:
            self.armed = False
            self.state = EspState.LINK_LOST
        if now - self._last_status >= self.status_period:
            self._last_status = now
            flags = (FLAG_ARMED if self.armed else 0) | (FLAG_HW_OK if self.hw_ok else 0)
            st = Status(self.state, flags, 90.0, 90.0, 0, self.rx_ok & 0xFFFF,
                        self.parser.crc_errors & 0xFFFF, 0, self.last_ts)
            self._emit(MsgType.STATUS, st.pack())

    def write(self, data: bytes) -> int:
        if self.closed:
            raise OSError("port closed")
        if self.fail_writes:
            raise OSError("simulated write failure")
        for fr in self.parser.feed(data):
            self.rx_ok += 1
            self.last_rx = self.clock()
            typ = MsgType(fr.type)
            if typ == MsgType.ERROR:
                dx, dy, ts = decode_error(fr.payload)
                self.last_ts = ts
                if self.armed:
                    self.errors.append((dx, dy, ts))
                    self.state = EspState.TRK
                continue
            if typ == MsgType.HEARTBEAT:
                continue
            self.commands.append(typ)
            result = AckResult.OK
            if typ == MsgType.ARM:
                if self.hw_ok:
                    self.armed, self.state = True, EspState.HOLD
                else:
                    result = AckResult.REJECTED
            elif typ in (MsgType.DISARM, MsgType.HALT):
                self.armed, self.state = False, EspState.DISARMED
            if not self.drop_acks:
                self._emit(MsgType.ACK, ack_payload(fr.seq, fr.type, result))
        return len(data)

    @property
    def in_waiting(self) -> int:
        if self.closed:
            raise OSError("port closed")
        self._tick()
        return len(self._out)

    def read(self, n: int) -> bytes:
        data = bytes(self._out[:n])
        del self._out[:n]
        return data

    def close(self) -> None:
        self.closed = True

