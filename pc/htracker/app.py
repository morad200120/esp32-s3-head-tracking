"""app.py — wires the threads together and runs the UI loop (main thread).

Threads:  capture -> [LatestSlot] -> inference -> [LatestSlot] -> UI (main)
                                         \\-> ServoController (serial thread)
"""

from __future__ import annotations

import argparse
import logging
import time

import cv2

from .camera import CaptureThread, FramePacket, LatestSlot, open_capture
from .config import Config, load_config
from .debug_overlay import render
from .detection import YuNetDetector
from .pipeline import InferenceWorker, Result
from .servo_controller import ServoController, open_serial
from .stats import StageStats

log = logging.getLogger("htracker")
WINDOW = "head tracking"


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Head tracking - PC side (OV9281 rebuild)")
    p.add_argument("--config", help="YAML config (default: pc/config.yaml)")
    p.add_argument("--port", help="ESP32 serial port, e.g. COM7 (overrides config)")
    p.add_argument("--camera", type=int, help="camera index")
    p.add_argument("--backend", choices=["auto", "dshow", "msmf", "v4l2", "any"])
    p.add_argument("--width", type=int)
    p.add_argument("--height", type=int)
    p.add_argument("--fps", type=float)
    p.add_argument("--fourcc", help="MJPG, YUY2, GREY or '' for driver default")
    p.add_argument("--exposure", type=float, help="manual exposure (Windows: log2 s)")
    p.add_argument("--auto-exposure", action="store_true", help="let the camera decide")
    p.add_argument("--debug", action="store_true", help="debug overlay")
    p.add_argument("--headless", action="store_true", help="no window")
    p.add_argument("--sim", action="store_true", help="simulated camera, faces and ESP32")
    p.add_argument("--benchmark", type=float, metavar="SECONDS",
                   help="run headless for SECONDS and print the per-stage report")
    p.add_argument("--log", metavar="FILE.csv", help="error log for tools/analizza_calci.py")
    p.add_argument("--command-log", metavar="FILE.csv", help="every serial frame")
    p.add_argument("--camera-settings", action="store_true",
                   help="open the driver's settings dialog (DSHOW only)")
    p.add_argument("--log-level", help="DEBUG, INFO, WARNING")
    return p


def apply_args(cfg: Config, a: argparse.Namespace) -> Config:
    c = cfg.camera
    for name in ("backend", "width", "height", "fps", "fourcc"):
        v = getattr(a, name)
        if v is not None:
            setattr(c, name, v)
    if a.camera is not None:
        c.index = a.camera
    if a.exposure is not None:
        c.exposure_mode, c.exposure = "manual", a.exposure
    if a.auto_exposure:
        c.exposure_mode = "auto"
    if a.port:
        cfg.serial.port = a.port
    if a.command_log:
        cfg.serial.command_log = a.command_log
    if a.debug:
        cfg.display.debug = True
    if a.headless or a.benchmark:
        cfg.display.enabled = False
    if a.log_level:
        cfg.logging.level = a.log_level
    cfg.validate()
    return cfg


def setup_logging(cfg: Config) -> None:
    handlers: list[logging.Handler] = [logging.StreamHandler()]
    if cfg.logging.file:
        handlers.append(logging.FileHandler(cfg.logging.file, encoding="utf-8"))
    logging.basicConfig(level=cfg.logging.level.upper(), handlers=handlers, force=True,
                        format="%(asctime)s %(levelname)-7s %(name)s: %(message)s")


def stage_lines(stats: StageStats, capture: CaptureThread, link: dict) -> list[str]:
    cs = capture.stats()
    det = stats.summary("detect")
    e2e = stats.summary("e2e")
    pipe = stats.summary("pipeline")
    head = (f"cam {cs['distinct_fps']:.0f} fps lum {cs['lum']:.0f} | proc {det.rate_hz:.0f} fps | "
            f"lat {pipe.p50_ms:.0f} ms | tx {link.get('send_rate', 0):.0f} Hz")
    lines = [head]
    for st in ("frame_age", "preprocess", "detect", "track", "control", "pipeline", "e2e"):
        s = stats.summary(st)
        lines.append(f"{st:<10} {s.rate_hz:5.1f} Hz  mean {s.mean_ms:6.2f}  p95 {s.p95_ms:6.2f} ms")
    lines.append(f"capture read {cs['read_ms']:.1f} ms, dropped {cs['dropped']:.0f} | "
                 f"e2e p95 {e2e.p95_ms:.0f} ms | rtt {link.get('rtt_ms', 0):.0f} ms | "
                 f"crc {link.get('crc_errors', 0)} txerr {link.get('tx_errors', 0)}")
    return lines


def report(stats: StageStats, capture: CaptureThread, worker: InferenceWorker,
           controller: ServoController | None) -> str:
    cs = capture.stats()
    m = worker.tracker.metrics
    sel = worker.selector
    out = [
        "=== benchmark report ===",
        f"camera: {capture.info.describe() if capture.info else capture.error}",
        f"capture: {cs['capture_fps']:.1f} reads/s, {cs['distinct_fps']:.1f} distinct fps, "
        f"read {cs['read_ms']:.1f} ms, frames dropped (newer arrived first) {cs['dropped']:.0f}",
        f"image: mean level {cs['lum']:.0f}/255, contrast {cs['contrast']:.1f} "
        f"(contrast < 3 = flat image: black, white or frozen)",
        stats.table(),
        f"tracks created {m.created}, confirmed {m.confirmed}, ghosts {m.ghosts}, "
        f"expired {m.deleted}, re-acquired {m.reacquired}",
        f"target: auto switches {sel.auto_switches}, user switches {sel.user_switches}, "
        f"releases {sel.releases}",
    ]
    if controller is not None:
        s = controller.stats
        out.append(f"serial: tx {s.tx_frames} (errors {s.tx_errors}), errors sent "
                   f"{s.errors_sent}, rx {s.rx_frames}, crc {s.crc_errors}, nacks {s.nacks}, "
                   f"retries {s.retries}, failed {s.failed_commands}, reconnects {s.reconnects}")
    out.append(bottleneck_hint(stats, cs))
    return "\n".join(out)


def bottleneck_hint(stats: StageStats, cs: dict) -> str:
    cam = cs["distinct_fps"]
    if cs["capture_fps"] > 0 and (cs["contrast"] < 3 or cam < 1):
        what = ("WHITE (overexposed)" if cs["lum"] > 200 else
                "BLACK (lens cap / no exposure)" if cs["lum"] < 20 else "FROZEN")
        return (f"PROBLEM: frames arrive ({cs['capture_fps']:.0f}/s) but the image is {what} "
                f"(level {cs['lum']:.0f}, contrast {cs['contrast']:.1f}). Exposure: set "
                "camera.exposure_mode: unchanged, run face_tracker.py --camera-settings and "
                "re-enable auto exposure in the driver dialog (or reset it in OBS).")
    proc = stats.summary("detect").rate_hz
    busy = {k: stats.summary(k).mean_ms for k in ("preprocess", "detect", "track", "control")}
    worst = max(busy, key=busy.get) if busy else "-"
    if cam and proc < 0.9 * cam:
        return (f"BOTTLENECK: processing ({proc:.0f} fps < camera {cam:.0f} fps); slowest stage "
                f"'{worst}' {busy[worst]:.1f} ms -> lower detection.input_width")
    if cam and cs["capture_fps"] and cam < 0.9 * cs["capture_fps"]:
        return ("BOTTLENECK: the camera repeats frames (distinct < reads): exposure too "
                "long -> camera.exposure_mode manual with a shorter exposure, or more light")
    return (f"pipeline keeps up with the camera ({cam:.0f} fps). If that is below the mode's "
            f"nominal fps, the limit is the camera mode/exposure/USB: run benchmark.py probe")


def run(cfg: Config, sim: bool = False, duration: float | None = None,
        csv_path: str | None = None, camera_settings: bool = False) -> int:
    stats = StageStats()
    frames: LatestSlot[FramePacket] = LatestSlot()
    results: LatestSlot[Result] = LatestSlot()

    if sim:
        from .sim import FakeEsp, SimDetector, SimNoise, crossing_scene, sim_opener
        faces = crossing_scene()
        cfg.camera.rotate_180 = False
        cfg.camera.width, cfg.camera.height = cfg.detection.input_width, 400
        opener = sim_opener(faces)
        detector = SimDetector(faces, SimNoise())
        serial_opener = lambda _cfg: FakeEsp()   # noqa: E731
        cfg.serial.port = cfg.serial.port or "SIM"
    else:
        opener = open_capture
        detector = YuNetDetector(cfg.detection, cfg.model_path())
        serial_opener = open_serial

    controller = None
    if cfg.serial.port:
        controller = ServoController(cfg.serial, serial_opener)
        controller.on_send = lambda ts: stats.record(
            "e2e", float((int(time.monotonic() * 1000) - ts) & 0xFFFFFFFF))
        controller.start()

    csv_f = open(csv_path, "w", encoding="utf-8") if csv_path else None
    if camera_settings:
        if cfg.camera.backend in ("dshow", "auto"):
            cfg.camera.backend = "dshow"      # the driver dialog exists only on DSHOW
            cfg.camera.show_settings = True
        else:
            log.warning("--camera-settings works only with the DSHOW backend")
    capture = CaptureThread(cfg.camera, frames, opener)
    worker = InferenceWorker(cfg, frames, detector, results, stats, controller, csv_f)
    capture.start()
    worker.start()

    disp = cfg.display
    if disp.enabled:
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)   # resizable, never stretched
        clicks: list[tuple[int, int]] = []
        cv2.setMouseCallback(WINDOW, lambda e, x, y, f, p: clicks.append((x, y))
                             if e == cv2.EVENT_LBUTTONDOWN else None)

    t_end = time.perf_counter() + duration if duration else None
    t_report = time.perf_counter() + 5.0
    fullscreen = False
    debug = disp.debug
    version = 0
    last_draw = 0.0
    shape = (1, 1)
    try:
        while t_end is None or time.perf_counter() < t_end:
            version, res = results.get(version, timeout=0.1)
            link = controller.snapshot() if controller else {"disabled": True}
            if res is not None and disp.enabled and \
                    time.perf_counter() - last_draw >= 1.0 / disp.max_fps:
                last_draw = time.perf_counter()
                armed_ui = controller.desired_armed if controller else False
                img = render(res, disp.width, debug, link, stage_lines(stats, capture, link),
                             armed_ui, disp.history)
                shape = img.shape[:2]
                cv2.imshow(WINDOW, img)
            if not disp.enabled:
                if time.perf_counter() >= t_report and duration is None:
                    t_report = time.perf_counter() + 5.0
                    log.info(stage_lines(stats, capture, link)[0])
                continue
            key = cv2.waitKey(1) & 0xFF
            while clicks:
                x, y = clicks.pop(0)
                worker.request_select(x / shape[1], y / shape[0])
            if key == ord("q"):
                break
            if key == ord(" ") and controller:
                controller.toggle_arm()
            elif key == 27 and controller:
                controller.halt()
                log.warning("HALT: disarm + centre")
            elif key == ord("c") and controller:
                controller.center()
            elif key == 9:
                worker.request_cycle()
            elif key == ord("d"):
                debug = not debug
            elif key in (ord("x"), ord("y")):
                worker.request_kick(chr(key))
            elif key == ord("f"):
                fullscreen = not fullscreen
                cv2.setWindowProperty(WINDOW, cv2.WND_PROP_FULLSCREEN,
                                      cv2.WINDOW_FULLSCREEN if fullscreen else cv2.WINDOW_NORMAL)
            if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
    except KeyboardInterrupt:
        pass
    finally:
        if duration:
            print(report(stats, capture, worker, controller))
        if controller:
            controller.stop()       # HALT (disarm + centre) before closing
        worker.stop()
        capture.stop()
        worker.join(timeout=1.0)
        capture.join(timeout=2.0)
        if disp.enabled:
            cv2.destroyAllWindows()
        if csv_f:
            csv_f.close()
    return 0


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    cfg = apply_args(load_config(args.config), args)
    setup_logging(cfg)
    return run(cfg, sim=args.sim, duration=args.benchmark, csv_path=args.log,
               camera_settings=args.camera_settings)
