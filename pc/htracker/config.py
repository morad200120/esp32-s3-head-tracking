"""config.py — typed configuration loaded from YAML (default: pc/config.yaml).

Every field has a safe default, so a partial YAML only overrides what it names.
Unknown keys are an error: a typo must not silently fall back to a default.
"""

from __future__ import annotations

import dataclasses
import shutil
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

PC_DIR = Path(getattr(sys, "_MEIPASS", Path(__file__).resolve().parent.parent))
DEFAULT_CONFIG = PC_DIR / "config.yaml"


def user_config() -> Path:
    """The config to load when no --config is given. As a frozen .exe it is the copy next to
    the .exe, created on the first run, so the tunings stay editable without the sources."""
    if not getattr(sys, "frozen", False):
        return DEFAULT_CONFIG
    p = Path(sys.executable).resolve().parent / "config.yaml"
    if not p.exists():
        try:
            shutil.copyfile(DEFAULT_CONFIG, p)
        except OSError:              # read-only folder: the bundled copy still works
            return DEFAULT_CONFIG
    return p


@dataclass
class CameraConfig:
    index: int = 0
    backend: str = "auto"           # auto (try msmf+dshow, keep faster) | dshow | msmf | v4l2 | any
    fourcc: str = "MJPG"            # MJPG | YUY2 | GREY | "" (driver default)
    width: int = 1280
    height: int = 800
    fps: float = 120.0             # OV9281: 120 selects MJPG; 60 selects YUY2 (5 fps)
    exposure_mode: str = "unchanged"  # unchanged | auto | manual
    exposure: float = -7.0          # Windows: log2(seconds), -7 = 1/128 s
    gain: float | None = None       # None = leave as is
    buffer_size: int = 1
    rotate_180: bool = True
    open_timeout_s: float = 15.0    # MSMF can take >10 s to deliver the first frame
    reconnect_s: float = 2.0
    show_settings: bool = False     # open the DSHOW driver dialog once at start


@dataclass
class DetectionConfig:
    model: str = "face_detection_yunet_2023mar.onnx"
    input_width: int = 640          # frames are downscaled to this width first
    score_threshold: float = 0.6
    nms_threshold: float = 0.3
    top_k: int = 50
    min_face_h: float = 0.04        # fraction of the frame height


@dataclass
class TrackingConfig:
    confirm_hits: int = 4           # consecutive hits TENTATIVE -> CONFIRMED
    confirm_min_score: float = 0.7
    lost_s: float = 0.5             # LOST: coasting on prediction, still associable
    hibernate_s: float = 3.0        # HIBERNATED: re-acquirable near last position
    gate_chi2: float = 11.34        # Mahalanobis gate on (cx, cy, h), chi2 3 dof 99%
    min_gate: float = 0.3           # always accept within this centre distance / h
    max_center_dist: float = 1.0    # hard cap: centre distance / track height
    max_size_ratio: float = 1.6     # gate: max(h_det/h_trk, h_trk/h_det)
    iou_weight: float = 0.5
    dist_weight: float = 0.4
    size_weight: float = 0.1
    hibernate_gate_growth: float = 0.5   # gate grows by this * h per second
    velocity_decay: float = 0.85    # per-frame velocity damping while coasting
    # Kalman noise, scale-aware (in units of the face height h):
    accel_noise: float = 8.0        # white-acceleration std, h / s^2
    meas_noise: float = 0.03        # detector jitter std, h
    history: int = 30


@dataclass
class TargetConfig:
    release_s: float = 2.0          # AUTOMATIC lock: unseen this long -> another face.
                                    # A face chosen with TAB/click keeps the lock until its track is deleted
    pick: str = "largest"           # policy when acquiring: largest | center


@dataclass
class FilterConfig:
    median_n: int = 5
    filt_min: float = 0.02
    filt_max: float = 0.55
    filt_speed: float = 0.15
    lead_s: float = 0.06
    lead_zone: float = 0.25
    deadband: float = 0.0           # ESP already applies a soft deadband
    max_step: float = 0.5           # rate limit: max change of the error per frame


@dataclass
class SerialConfig:
    port: str | None = None         # None = video only
    baud: int = 115200
    send_hz: float = 60.0
    heartbeat_hz: float = 10.0
    write_timeout_s: float = 0.25
    boot_delay_s: float = 2.0       # after open (it resets the ESP32): no writes while it boots
    ack_timeout_s: float = 0.1
    ack_retries: int = 5
    link_timeout_s: float = 1.0     # no STATUS this long -> link down
    reconnect_s: float = 1.0
    command_log: str | None = None  # CSV of every frame sent/received


@dataclass
class KickConfig:
    amp: float = 0.25
    duration_s: float = 0.2


@dataclass
class DisplayConfig:
    enabled: bool = True
    width: int = 960
    max_fps: float = 30.0
    debug: bool = False
    history: bool = True


@dataclass
class LoggingConfig:
    level: str = "INFO"
    file: str | None = None


@dataclass
class Config:
    camera: CameraConfig = field(default_factory=CameraConfig)
    detection: DetectionConfig = field(default_factory=DetectionConfig)
    tracking: TrackingConfig = field(default_factory=TrackingConfig)
    target: TargetConfig = field(default_factory=TargetConfig)
    filter: FilterConfig = field(default_factory=FilterConfig)
    serial: SerialConfig = field(default_factory=SerialConfig)
    kick: KickConfig = field(default_factory=KickConfig)
    display: DisplayConfig = field(default_factory=DisplayConfig)
    logging: LoggingConfig = field(default_factory=LoggingConfig)

    def model_path(self) -> Path:
        p = Path(self.detection.model)
        return p if p.is_absolute() else PC_DIR / p

    def validate(self) -> None:
        c, t, s, f = self.camera, self.tracking, self.serial, self.filter
        checks = [
            (c.backend in ("auto", "dshow", "msmf", "v4l2", "any"), "camera.backend"),
            (c.exposure_mode in ("manual", "auto", "unchanged"), "camera.exposure_mode"),
            (c.width > 0 and c.height > 0 and c.fps > 0, "camera.width/height/fps"),
            (len(c.fourcc) in (0, 4), "camera.fourcc must be 4 chars or empty"),
            (self.detection.input_width >= 160, "detection.input_width >= 160"),
            (0 < self.detection.score_threshold < 1, "detection.score_threshold"),
            (t.confirm_hits >= 1, "tracking.confirm_hits >= 1"),
            (0 < t.lost_s <= t.hibernate_s, "tracking: 0 < lost_s <= hibernate_s"),
            (t.max_size_ratio > 1, "tracking.max_size_ratio > 1"),
            (0 < t.velocity_decay <= 1, "tracking.velocity_decay in (0,1]"),
            (self.target.pick in ("largest", "center"), "target.pick"),
            (f.median_n >= 1 and 0 < f.filt_min <= f.filt_max <= 1, "filter alphas"),
            (0 <= f.deadband < 0.5, "filter.deadband"),
            (0 < f.max_step <= 2, "filter.max_step"),
            (s.send_hz > 0 and s.heartbeat_hz > 0, "serial rates"),
            (s.ack_retries >= 1, "serial.ack_retries"),
            (0 < self.kick.amp <= 0.5, "kick.amp"),
        ]
        bad = [name for ok, name in checks if not ok]
        if bad:
            raise ValueError("invalid configuration: " + ", ".join(bad))


def _apply(obj: Any, data: dict, path: str) -> None:
    fields = {f.name: f for f in dataclasses.fields(obj)}
    for key, value in data.items():
        if key not in fields:
            raise ValueError(f"unknown config key: {path}{key}")
        current = getattr(obj, key)
        if dataclasses.is_dataclass(current):
            if not isinstance(value, dict):
                raise ValueError(f"{path}{key} must be a mapping")
            _apply(current, value, f"{path}{key}.")
        else:
            if isinstance(current, float) and isinstance(value, int):
                value = float(value)
            setattr(obj, key, value)


def load_config(path: str | Path | None = None) -> Config:
    cfg = Config()
    p = Path(path) if path else user_config()
    if p.exists():
        data = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
        if not isinstance(data, dict):
            raise ValueError(f"{p}: top level must be a mapping")
        _apply(cfg, data, "")
    elif path:
        raise FileNotFoundError(p)
    cfg.validate()
    return cfg
