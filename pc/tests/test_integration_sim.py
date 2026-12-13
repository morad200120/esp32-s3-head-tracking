"""End-to-end with every thread running, no hardware: SimCamera -> worker -> FakeEsp."""

import time

from htracker.camera import CaptureThread, LatestSlot
from htracker.config import Config
from htracker.pipeline import InferenceWorker
from htracker.servo_controller import ServoController
from htracker.sim import FakeEsp, SimDetector, SimNoise, crossing_scene, sim_opener
from htracker.stats import StageStats


def test_full_pipeline_simulated():
    cfg = Config()
    cfg.camera.rotate_180 = False
    cfg.camera.width, cfg.camera.height, cfg.camera.fps = 640, 400, 60.0
    cfg.serial.port = "SIM"
    cfg.serial.heartbeat_hz = 20
    cfg.serial.boot_delay_s = 0.0      # simulated ESP: no boot to wait for
    faces = crossing_scene(4.0)
    esp = FakeEsp()
    stats = StageStats()
    frames, results = LatestSlot(), LatestSlot()
    ctl = ServoController(cfg.serial, opener=lambda _c: esp)
    ctl.on_send = lambda ts: stats.record("e2e", float(int(time.monotonic() * 1000) - ts))
    cap = CaptureThread(cfg.camera, frames, sim_opener(faces))
    worker = InferenceWorker(cfg, frames, SimDetector(faces, SimNoise(seed=3)), results,
                             stats, ctl)
    ctl.start()
    cap.start()
    worker.start()
    try:
        time.sleep(0.4)
        ctl.arm()
        time.sleep(2.0)
    finally:
        ctl.stop()
        worker.stop()
        cap.stop()
        worker.join(1)
        cap.join(1)

    assert worker.error is None
    assert worker.frames_processed > 80                 # ~60 fps for 2.4 s
    assert cap.stats()["capture_fps"] > 40
    assert esp.armed is False                           # stop() leaves it halted
    assert MsgType_HALT_in(esp)
    assert len(esp.errors) > 50                         # steering reached the ESP
    assert all(-1 <= dx <= 1 and -1 <= dy <= 1 for dx, dy, _ in esp.errors)
    assert worker.selector.auto_switches == 0
    assert worker.selector.target_id is not None
    e2e = stats.summary("e2e")
    assert e2e.count > 0 and e2e.p95_ms < 100


def MsgType_HALT_in(esp):
    from htracker.esp32_protocol import MsgType
    return MsgType.HALT in esp.commands
