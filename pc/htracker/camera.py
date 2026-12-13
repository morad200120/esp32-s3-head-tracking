"""camera.py — camera acquisition in a dedicated thread with a latest-only slot.

The capture thread only reads frames and timestamps them: no resize, no colour
conversion, no inference. Consumers always get the NEWEST frame; older ones are
dropped (and counted) so latency can never accumulate.

OV9281 notes: it is a monochrome global-shutter sensor. Over MJPG the decoder
returns 3-channel BGR with the gray value replicated; over GREY/Y800 it may be a
2-D array. Both are handled downstream without redundant conversions.
"""

from __future__ import annotations

import logging
import os
import threading
import time
from dataclasses import dataclass
from typing import Callable, Generic, Protocol, TypeVar

# MSMF with hardware transforms can take 10-20 s to deliver the first frame (or never
# does). Must be set BEFORE cv2 is imported.
os.environ.setdefault("OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS", "0")

import cv2
import numpy as np

from .config import CameraConfig

log = logging.getLogger(__name__)

T = TypeVar("T")

_BACKENDS = {
    "dshow": cv2.CAP_DSHOW,
    "msmf": cv2.CAP_MSMF,
    "v4l2": cv2.CAP_V4L2,
    "any": cv2.CAP_ANY,
}


@dataclass
class FramePacket:
    seq: int
    image: np.ndarray
    t_capture: float            # time.perf_counter() right after read() returned


class LatestSlot(Generic[T]):
    """Single-item mailbox: put() overwrites, get() waits for something newer."""

    def __init__(self) -> None:
        self._cond = threading.Condition()
        self._item: T | None = None
        self._version = 0
        self.dropped = 0
        self._consumed_version = 0

    def put(self, item: T) -> None:
        with self._cond:
            if self._version != self._consumed_version and self._item is not None:
                self.dropped += 1
            self._item = item
            self._version += 1
            self._cond.notify_all()

    def get(self, after: int, timeout: float) -> tuple[int, T | None]:
        """Return (version, item) with version > after, or (after, None) on timeout."""
        with self._cond:
            if not self._cond.wait_for(lambda: self._version > after, timeout):
                return after, None
            self._consumed_version = self._version
            return self._version, self._item

    def peek(self) -> T | None:
        with self._cond:
            return self._item


@dataclass
class CameraInfo:
    backend: str
    width: int
    height: int
    fourcc: str
    fps_reported: float
    auto_exposure: float
    exposure: float
    gain: float
    channels: int
    mono_replicated: bool

    def describe(self) -> str:
        if self.channels == 1:
            kind = "mono, 1 channel"
        elif self.mono_replicated:
            kind = "mono (gray replicated in 3 channels)"
        else:
            kind = f"{self.channels} channels (colour)"
        return (f"{self.width}x{self.height} {self.fourcc or '?'} via {self.backend}, "
                f"driver fps {self.fps_reported:.0f}, auto_exp {self.auto_exposure:g}, "
                f"exp {self.exposure:g}, gain {self.gain:g}, {kind}")


def fourcc_to_str(value: float) -> str:
    """FOURCC as text, or "?" when the driver does not report a real one
    (DSHOW often returns garbage for formats OpenCV does not map)."""
    v = int(value) & 0xFFFFFFFF
    chars = [(v >> (8 * i)) & 0xFF for i in range(4)]
    if not all(48 <= c <= 90 or c == 32 for c in chars):     # 0-9, A-Z, space
        return "?"
    return "".join(map(chr, chars)).strip()


def is_mono_replicated(image: np.ndarray) -> bool:
    if image.ndim == 2:
        return True
    if image.shape[2] != 3:
        return False
    sub = image[::8, ::8]
    return bool(np.array_equal(sub[..., 0], sub[..., 1])
                and np.array_equal(sub[..., 1], sub[..., 2]))


def _exposure_values(backend: str, mode: str) -> float:
    # CAP_PROP_AUTO_EXPOSURE has backend-specific meaning.
    if backend == "v4l2":
        return 3.0 if mode == "auto" else 1.0
    return 0.75 if mode == "auto" else 0.25       # DSHOW / MSMF convention


AUTO_BACKENDS = ("msmf", "dshow")


def measure_fps(cap, seconds: float = 1.0, min_frames: int = 10) -> float:
    """Distinct frames per second actually delivered (short sample)."""
    t0 = time.perf_counter()
    n, prev = 0, None
    while time.perf_counter() - t0 < seconds or n < 2:
        ok, frame = cap.read()
        if not ok or frame is None:
            if time.perf_counter() - t0 > seconds * 3:
                break
            continue
        thumb = frame[::32, ::32]
        if prev is None or not np.array_equal(thumb, prev):
            n += 1
        prev = thumb.copy()
        if n >= min_frames and time.perf_counter() - t0 >= seconds / 2:
            break
    dt = time.perf_counter() - t0
    return n / dt if dt > 0 else 0.0


def open_capture(cfg: CameraConfig) -> tuple[cv2.VideoCapture, CameraInfo]:
    """Open the camera. backend 'auto': try MSMF and DSHOW, keep the faster one
    (some OpenCV builds negotiate MJPG on one backend and fall back to YUY2 — ~5 fps
    on USB2 — on the other)."""
    if cfg.backend != "auto":
        return _open_backend(cfg, cfg.backend)
    best: tuple[float, cv2.VideoCapture, CameraInfo] | None = None
    errors = []
    for backend in AUTO_BACKENDS:
        try:
            cap, info = _open_backend(cfg, backend)
        except Exception as exc:   # noqa: BLE001
            errors.append(f"{backend}: {exc}")
            continue
        fps = measure_fps(cap)
        log.info("camera auto: %s -> %.1f fps (%s %dx%d)", backend, fps, info.fourcc,
                 info.width, info.height)
        if best is None or fps > best[0]:
            if best is not None:
                best[1].release()
            best = (fps, cap, info)
        else:
            cap.release()
        if fps >= 0.8 * cfg.fps:
            break
    if best is None:
        raise RuntimeError("camera does not open: " + "; ".join(errors))
    log.info("camera auto: using %s (%.1f fps)", best[2].backend, best[0])
    return best[1], best[2]


def _open_backend(cfg: CameraConfig, backend: str) -> tuple[cv2.VideoCapture, CameraInfo]:
    cap = cv2.VideoCapture(cfg.index, _BACKENDS[backend])
    if not cap.isOpened():
        raise RuntimeError(f"camera {cfg.index} ({backend}) does not open")
    # Order matters on DSHOW/MSMF: FOURCC before size, size before FPS. DSHOW may
    # renegotiate the media type when the size changes, so FOURCC is set again after.
    fourcc_ok = True
    if cfg.fourcc:
        fourcc_ok = cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*cfg.fourcc))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.height)
    if cfg.fourcc:
        fourcc_ok = cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*cfg.fourcc)) or fourcc_ok
        if not fourcc_ok:
            # MSMF always returns False here and picks the mode from size + fps instead
            log.debug("driver refused FOURCC %s at %dx%d", cfg.fourcc, cfg.width, cfg.height)
    cap.set(cv2.CAP_PROP_FPS, cfg.fps)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, cfg.buffer_size)
    if cfg.exposure_mode != "unchanged":
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, _exposure_values(backend, cfg.exposure_mode))
        if cfg.exposure_mode == "manual":
            cap.set(cv2.CAP_PROP_EXPOSURE, cfg.exposure)
    if cfg.gain is not None:
        cap.set(cv2.CAP_PROP_GAIN, cfg.gain)
    if cfg.show_settings and backend == "dshow":
        cap.set(cv2.CAP_PROP_SETTINGS, 1)
        cfg.show_settings = False          # only once, not on every reconnect

    deadline = time.perf_counter() + cfg.open_timeout_s
    frame = None
    while time.perf_counter() < deadline:
        ok, frame = cap.read()
        if ok and frame is not None:
            break
        frame = None
    if frame is None:
        cap.release()
        raise RuntimeError("camera opened but delivers no frames (in use by another app?)")

    info = CameraInfo(
        backend=backend,
        width=frame.shape[1], height=frame.shape[0],
        fourcc=fourcc_to_str(cap.get(cv2.CAP_PROP_FOURCC)),
        fps_reported=float(cap.get(cv2.CAP_PROP_FPS)),
        auto_exposure=float(cap.get(cv2.CAP_PROP_AUTO_EXPOSURE)),
        exposure=float(cap.get(cv2.CAP_PROP_EXPOSURE)),
        gain=float(cap.get(cv2.CAP_PROP_GAIN)),
        channels=1 if frame.ndim == 2 else frame.shape[2],
        mono_replicated=is_mono_replicated(frame),
    )
    if (info.width, info.height) != (cfg.width, cfg.height):
        log.warning("camera negotiated %dx%d instead of %dx%d: the mode is not native",
                    info.width, info.height, cfg.width, cfg.height)
    if cfg.fourcc and info.fourcc not in ("?", cfg.fourcc):
        log.warning("camera negotiated %s instead of %s (bandwidth/fps may drop)",
                    info.fourcc, cfg.fourcc)
    return cap, info


class FrameSource(Protocol):
    def read(self) -> tuple[bool, np.ndarray | None]: ...
    def release(self) -> None: ...


class RateMeter:
    """Events per second over a sliding window, using an injectable clock."""

    def __init__(self, window_s: float = 1.0, clock: Callable[[], float] = time.perf_counter):
        self._window = window_s
        self._clock = clock
        self._times: list[float] = []

    def mark(self, t: float | None = None) -> None:
        t = self._clock() if t is None else t
        self._times.append(t)
        cutoff = t - self._window
        i = 0
        while i < len(self._times) and self._times[i] < cutoff:
            i += 1
        del self._times[:i]

    def rate(self, now: float | None = None) -> float:
        now = self._clock() if now is None else now
        recent = [x for x in self._times if x >= now - self._window]
        if len(recent) < 2:
            return 0.0
        span = recent[-1] - recent[0]
        return (len(recent) - 1) / span if span > 0 else 0.0


class CaptureThread(threading.Thread):
    """Reads frames as fast as the camera delivers them; reconnects on failure."""

    def __init__(self, cfg: CameraConfig, slot: LatestSlot[FramePacket],
                 opener: Callable[[CameraConfig], tuple[FrameSource, CameraInfo]] = open_capture):
        super().__init__(name="capture", daemon=True)
        self._cfg = cfg
        self._slot = slot
        self._opener = opener
        self._stop = threading.Event()
        self.info: CameraInfo | None = None
        self.error: str | None = None
        self.read_rate = RateMeter()
        self.distinct_rate = RateMeter()
        self.read_ms = 0.0
        self.lum = 0.0          # mean gray level of the last frames (0-255)
        self.contrast = 0.0     # std dev: ~0 means a flat (black/white/frozen) image
        self._lock = threading.Lock()

    def stop(self) -> None:
        self._stop.set()

    def stats(self) -> dict[str, float]:
        with self._lock:
            return {"capture_fps": self.read_rate.rate(),
                    "distinct_fps": self.distinct_rate.rate(),
                    "read_ms": self.read_ms,
                    "lum": self.lum,
                    "contrast": self.contrast,
                    "dropped": float(self._slot.dropped)}

    def run(self) -> None:
        seq = 0
        while not self._stop.is_set():
            try:
                cap, self.info = self._opener(self._cfg)
                self.error = None
                log.info("camera: %s", self.info.describe())
            except Exception as exc:       # noqa: BLE001 — keep retrying, never crash
                self.error = str(exc)
                log.error("camera: %s — retry in %.1f s", exc, self._cfg.reconnect_s)
                self._stop.wait(self._cfg.reconnect_s)
                continue
            failures = 0
            prev_thumb = None
            last_pub = 0.0
            try:
                while not self._stop.is_set():
                    t0 = time.perf_counter()
                    ok, frame = cap.read()
                    t1 = time.perf_counter()
                    if not ok or frame is None:
                        failures += 1
                        if failures >= 10:
                            raise RuntimeError("camera stopped delivering frames")
                        continue
                    failures = 0
                    seq += 1
                    thumb = frame[::32, ::32]
                    with self._lock:
                        self.read_ms = (t1 - t0) * 1000.0
                        self.read_rate.mark(t1)
                        distinct = prev_thumb is None or not np.array_equal(thumb, prev_thumb)
                        if distinct:
                            self.distinct_rate.mark(t1)
                        if seq % 15 == 1:
                            self.lum = float(thumb.mean())
                            self.contrast = float(thumb.std())
                    prev_thumb = thumb.copy()
                    # Drivers often repeat frames (120 reads/s, 60 real when the exposure
                    # is ~16 ms): a repeat carries no new information, so it is not
                    # published. A truly static scene still gets a frame every 100 ms.
                    if distinct or t1 - last_pub >= 0.1:
                        last_pub = t1
                        self._slot.put(FramePacket(seq, frame, t1))
            except Exception as exc:       # noqa: BLE001
                self.error = str(exc)
                log.error("camera: %s — reopening", exc)
            finally:
                cap.release()
            self._stop.wait(self._cfg.reconnect_s)
