import cv2
import numpy as np
import pytest

from htracker import detection
from htracker.camera import LatestSlot, RateMeter, is_mono_replicated
from htracker.config import Config, load_config
from htracker.detection import preprocess
from htracker.stats import StageStats


# --- colour handling (OV9281 is monochrome) -------------------------------------------
def test_gray_2d_expanded_once_to_3ch():
    img = np.random.default_rng(0).integers(0, 255, (800, 1280), dtype=np.uint8)
    out = preprocess(img, 640, False)
    assert out.shape == (400, 640, 3) and out.dtype == np.uint8
    assert is_mono_replicated(out)


def test_3ch_gray_replicated_passes_without_conversion(monkeypatch):
    gray = np.random.default_rng(1).integers(0, 255, (400, 640), dtype=np.uint8)
    bgr = cv2.merge([gray, gray, gray])          # what MJPG from a mono sensor looks like
    calls = []
    monkeypatch.setattr(detection.cv2, "cvtColor",
                        lambda *a, **k: calls.append(a[1]) or cv2.cvtColor(*a, **k))
    out = preprocess(bgr, 640, False)
    assert calls == []                           # no BGR->GRAY->BGR round trip
    assert np.shares_memory(out, bgr) or np.array_equal(out, bgr)


def test_resize_happens_before_colour_expansion(monkeypatch):
    gray = np.zeros((800, 1280), np.uint8)
    seen = []
    real = cv2.cvtColor
    monkeypatch.setattr(detection.cv2, "cvtColor",
                        lambda src, code: seen.append(src.shape) or real(src, code))
    preprocess(gray, 320, True)
    assert seen == [(200, 320)]                  # converted at the small size only


def test_rotation_is_180():
    img = np.zeros((10, 20), np.uint8)
    img[0, 0] = 255
    out = preprocess(img, 20, True)
    assert out[9, 19, 0] == 255


def test_colour_frame_detected_as_not_mono():
    img = np.zeros((40, 40, 3), np.uint8)
    img[..., 2] = 200
    assert not is_mono_replicated(img)


# --- fps / latency -----------------------------------------------------------------------
def test_rate_meter():
    m = RateMeter(window_s=1.0, clock=lambda: 0.0)
    for i in range(61):
        m.mark(i / 60)
    assert m.rate(now=1.0) == pytest.approx(60.0, rel=0.02)
    assert m.rate(now=5.0) == 0.0


def test_stage_stats_percentiles_and_rate():
    t = [0.0]
    s = StageStats(window_s=10.0, clock=lambda: t[0])
    for i in range(100):
        t[0] = i / 50
        s.record("detect", float(i % 10))
    sm = s.summary("detect")
    assert sm.count == 100
    assert sm.rate_hz == pytest.approx(50.0, rel=0.01)
    assert sm.mean_ms == pytest.approx(4.5)
    assert sm.max_ms == 9.0 and 8.0 <= sm.p95_ms <= 9.0
    assert "detect" in s.table()


def test_latest_slot_drops_old_frames():
    slot: LatestSlot[int] = LatestSlot()
    for i in range(5):
        slot.put(i)
    ver, item = slot.get(0, timeout=0.1)
    assert item == 4 and slot.dropped == 4
    assert slot.get(ver, timeout=0.01) == (ver, None)


# --- configuration -----------------------------------------------------------------------
def test_shipped_config_loads():
    cfg = load_config()
    assert cfg.camera.width == 1280 and cfg.camera.height == 800
    assert cfg.camera.fps == 120          # 60 makes the OV9281 driver pick YUY2 = 5 fps
    assert cfg.camera.exposure_mode == "unchanged"     # never overwrite driver exposure by default
    assert cfg.model_path().exists()


def test_unknown_key_rejected(tmp_path):
    p = tmp_path / "c.yaml"
    p.write_text("tracking:\n  confrim_hits: 3\n")
    with pytest.raises(ValueError, match="confrim_hits"):
        load_config(p)


def test_invalid_value_rejected(tmp_path):
    p = tmp_path / "c.yaml"
    p.write_text("camera:\n  backend: firewire\n")
    with pytest.raises(ValueError, match="camera.backend"):
        load_config(p)


def test_partial_yaml_keeps_defaults(tmp_path):
    p = tmp_path / "c.yaml"
    p.write_text("serial:\n  baud: 230400\n")
    cfg = load_config(p)
    assert cfg.serial.baud == 230400 and cfg.tracking.confirm_hits == Config().tracking.confirm_hits


def test_fourcc_garbage_reported_as_unknown():
    from htracker.camera import fourcc_to_str
    assert fourcc_to_str(cv2.VideoWriter_fourcc(*"MJPG")) == "MJPG"
    assert fourcc_to_str(0xE4369B7D) == "?"          # what DSHOW returned on the OV9281
    assert fourcc_to_str(0) == "?"


def test_auto_backend_keeps_the_faster_one(monkeypatch):
    from htracker import camera
    from htracker.config import CameraConfig

    class FakeCap:
        def __init__(self, name):
            self.name, self.released = name, False

        def release(self):
            self.released = True

    caps = {}

    def fake_open(cfg, backend):
        caps[backend] = FakeCap(backend)
        return caps[backend], camera.CameraInfo(backend, 1280, 720, "MJPG", 60, 0, 0, 0, 3, True)

    speeds = {"msmf": 5.0, "dshow": 118.0}
    monkeypatch.setattr(camera, "_open_backend", fake_open)
    monkeypatch.setattr(camera, "measure_fps", lambda cap, **k: speeds[cap.name])
    cap, info = camera.open_capture(CameraConfig(backend="auto", fps=120))
    assert info.backend == "dshow" and caps["msmf"].released and not cap.released


def test_repeated_driver_frames_are_not_published():
    import threading
    from htracker import camera
    from htracker.config import CameraConfig

    a = np.zeros((64, 64), np.uint8)
    b = np.full((64, 64), 200, np.uint8)
    seq = [a, a, b, b] * 8                # 16 real frames, each delivered twice

    class Src:
        def __init__(self):
            self.i = 0

        def read(self):
            if self.i >= len(seq):
                threading.Event().wait(0.05)
                return False, None
            self.i += 1
            return True, seq[self.i - 1]

        def release(self):
            pass

    slot = camera.LatestSlot()
    published = []
    orig_put = slot.put
    slot.put = lambda item: (published.append(item.seq), orig_put(item))
    info = camera.CameraInfo("fake", 64, 64, "GREY", 120, 0, 0, 0, 1, True)
    th = camera.CaptureThread(CameraConfig(reconnect_s=5), slot, lambda c: (Src(), info))
    th.start()
    threading.Event().wait(0.3)
    th.stop()
    assert len(published) == 16            # 16 distinct frames out of 32 reads
