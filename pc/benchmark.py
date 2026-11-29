#!/usr/bin/env python3
"""benchmark.py — isolate the bottleneck one stage at a time.

    python benchmark.py probe    [--camera N]      # which camera modes really deliver fps
    python benchmark.py camera   [--seconds 10]    # capture only, with config.yaml settings
    python benchmark.py detect   [--image F.png]   # YuNet only, several input widths, no camera
    python benchmark.py pipeline [--seconds 20]    # full pipeline headless (+ --port COMx)
    python benchmark.py tracking                   # simulated crossings: ID swaps, new vs old

Reading order: probe -> camera -> detect -> pipeline. The first stage whose fps
is below the camera's nominal fps is the bottleneck.
"""

from __future__ import annotations

import argparse
import itertools
import logging
import sys
import time

import cv2
import numpy as np

from htracker.app import apply_args, build_parser, run, setup_logging
from htracker.camera import RateMeter, is_mono_replicated, open_capture
from htracker.config import load_config
from htracker.detection import YuNetDetector, preprocess

PROBE_MODES = [
    # (fourcc, width, height, fps) — common generic UVC OV9281 modes
    ("MJPG", 1280, 720, 120), ("MJPG", 1280, 720, 60), ("MJPG", 1280, 800, 120),
    ("MJPG", 640, 400, 120), ("MJPG", 640, 480, 120),
    ("YUY2", 1280, 800, 60), ("YUY2", 640, 400, 120),
    ("GREY", 1280, 800, 60),
]


def measure(cap, seconds: float) -> dict:
    reads, distinct = RateMeter(window_s=seconds + 1), RateMeter(window_s=seconds + 1)
    prev = None
    read_ms = []
    frame = None
    t_end = time.perf_counter() + seconds
    while time.perf_counter() < t_end:
        t0 = time.perf_counter()
        ok, frame = cap.read()
        t1 = time.perf_counter()
        if not ok or frame is None:
            continue
        read_ms.append((t1 - t0) * 1000)
        reads.mark(t1)
        thumb = frame[::32, ::32]
        if prev is None or not np.array_equal(thumb, prev):
            distinct.mark(t1)
        prev = thumb.copy()
    return {"reads": reads.rate(), "distinct": distinct.rate(),
            "read_ms": float(np.median(read_ms)) if read_ms else 0.0,
            "lum": float(frame.mean()) if frame is not None else 0.0,
            "contrast": float(frame[::8, ::8].std()) if frame is not None else 0.0}


def cmd_probe(args, extra: list[str]) -> None:
    cfg = _cfg(args, extra)
    backends = [args.backend] if args.backend not in (None, "auto") else ["msmf", "dshow"]
    print(f"camera {cfg.camera.index}: {args.seconds:.0f} s per mode, exposure "
          f"{cfg.camera.exposure_mode} {cfg.camera.exposure:g}")
    print(f"{'requested':<28}{'negotiated':<22}{'reads':>7}{'distinct':>9}{'read ms':>9}"
          f"{'lum':>6}{'contr':>7}  mono")
    for backend, (fcc, w, h, fps) in itertools.product(backends, PROBE_MODES):
        c = cfg.camera
        c.backend, c.fourcc, c.width, c.height, c.fps = backend, fcc, w, h, float(fps)
        label = f"{backend} {fcc} {w}x{h}@{fps}"
        try:
            cap, info = open_capture(c)
        except Exception as exc:   # noqa: BLE001
            print(f"{label:<28}FAILED: {exc}")
            continue
        try:
            for _ in range(10):
                cap.read()
            m = measure(cap, args.seconds)
            ok, frame = cap.read()
            mono = is_mono_replicated(frame) if ok else False
            if ok:
                cv2.imwrite(f"probe_{backend}_{fcc}_{w}x{h}_{fps}.png", frame)
        finally:
            cap.release()
        neg = f"{info.fourcc or '?'} {info.width}x{info.height}"
        print(f"{label:<28}{neg:<22}{m['reads']:7.1f}{m['distinct']:9.1f}"
              f"{m['read_ms']:9.2f}{m['lum']:6.0f}{m['contrast']:7.1f}  {'yes' if mono else 'no'}")
        time.sleep(0.3)
    print("\nPick the mode with the highest DISTINCT fps and put it in config.yaml.\n"
          "distinct < reads -> the exposure is longer than the frame period.\n"
          "contr < 3 -> flat image (white/black): exposure misconfigured, see docs/rebuild.md.\n"
          "One frame per mode saved as probe_*.png: black ones = wrong mode/exposure.")


def _cfg(args, extra: list[str]):
    """config.yaml + the same overrides face_tracker.py accepts (--fourcc, --auto-exposure...)."""
    return apply_args(load_config(args.config), build_parser().parse_args(extra))


def cmd_camera(args, extra: list[str]) -> None:
    cfg = _cfg(args, extra)
    cap, info = open_capture(cfg.camera)
    print("camera:", info.describe())
    try:
        m = measure(cap, args.seconds)
        ok, frame = cap.read()
        t0 = time.perf_counter()
        for _ in range(50):
            preprocess(frame, cfg.detection.input_width, cfg.camera.rotate_180)
        pre_ms = (time.perf_counter() - t0) * 1000 / 50
    finally:
        cap.release()
    print(f"capture only: {m['reads']:.1f} reads/s, {m['distinct']:.1f} distinct fps, "
          f"read {m['read_ms']:.2f} ms (median), mean level {m['lum']:.0f}, "
          f"contrast {m['contrast']:.1f}")
    if m["contrast"] < 3:
        print("PROBLEM: flat image (white/black/frozen) -> exposure. Run "
              "face_tracker.py --camera-settings and re-enable auto exposure.")
    if ok:
        cv2.imwrite("benchmark_frame.png", frame)
        print("saved one frame to benchmark_frame.png: open it and check it is a real image")
    print(f"preprocess (resize+rotate[+gray->3ch]): {pre_ms:.2f} ms/frame "
          f"-> max {1000 / pre_ms if pre_ms else 0:.0f} fps")
    if cfg.camera.fourcc and info.fourcc != cfg.camera.fourcc:
        print(f"WARNING: requested {cfg.camera.fourcc}, camera delivers {info.fourcc}")


def cmd_detect(args) -> None:
    cfg = load_config(args.config)
    if args.image:
        img = cv2.imread(args.image, cv2.IMREAD_UNCHANGED)
        if img is None:
            sys.exit(f"cannot read {args.image}")
    else:
        rng = np.random.default_rng(0)
        img = rng.integers(0, 255, (800, 1280), dtype=np.uint8)   # mono, worst case
    print(f"source {img.shape}, {args.frames} frames per width")
    for width in (960, 640, 480, 320):
        cfg.detection.input_width = width
        det = YuNetDetector(cfg.detection, cfg.model_path())
        small = preprocess(img, width, False)
        det.detect(small)                              # warm-up / lazy init
        t0 = time.perf_counter()
        n = 0
        for _ in range(args.frames):
            n += len(det.detect(small))
        ms = (time.perf_counter() - t0) * 1000 / args.frames
        print(f"YuNet {small.shape[1]}x{small.shape[0]}: {ms:6.2f} ms -> max "
              f"{1000 / ms:5.0f} fps ({n / args.frames:.1f} faces/frame)")


def cmd_pipeline(args, extra: list[str]) -> None:
    a = build_parser().parse_args(extra + ["--benchmark", str(args.seconds)])
    cfg = apply_args(load_config(args.config), a)
    setup_logging(cfg)
    run(cfg, sim=a.sim, duration=args.seconds)


def cmd_tracking(args) -> None:
    from htracker.sim import SimNoise, crossing_scene, evaluate
    print(f"{'scenario':<22}{'policy':<9}{'target sw':>10}{'ID swaps':>10}{'IDSW':>6}"
          f"{'ghost conf':>11}")
    for period in (4.0, 2.0):
        for policy in ("legacy", "tracker"):
            tot = [0, 0, 0, 0]
            for seed in range(1, 6):
                r = evaluate(crossing_scene(period), SimNoise(seed=seed), seconds=20,
                             policy=policy)
                for i, v in enumerate((r.target_switches, r.swaps, r.idsw,
                                       r.ghost_tracks_confirmed)):
                    tot[i] += v
            name = f"crossing {period:.0f}s x5"
            print(f"{name:<22}{policy:<9}{tot[0]:>10}{tot[1]:>10}{tot[2]:>6}{tot[3]:>11}")
    print("\ntarget sw = followed face changed person without a user command (the bug).")


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument("stage", choices=["probe", "camera", "detect", "pipeline", "tracking"])
    p.add_argument("--config")
    p.add_argument("--camera", type=int)
    p.add_argument("--backend", choices=["auto", "dshow", "msmf", "any"],
                   help="probe: test only this backend; camera/pipeline: use it")
    p.add_argument("--seconds", type=float, default=None)
    p.add_argument("--image")
    p.add_argument("--frames", type=int, default=100)
    args, extra = p.parse_known_args()
    logging.basicConfig(level=logging.WARNING)
    if args.seconds is None:
        args.seconds = {"probe": 3.0, "camera": 10.0, "pipeline": 20.0}.get(args.stage, 0)
    if args.camera is not None:
        extra += ["--camera", str(args.camera)]
    if args.backend and args.stage != "probe":
        extra += ["--backend", args.backend]
    if args.stage in ("detect", "tracking"):
        {"detect": cmd_detect, "tracking": cmd_tracking}[args.stage](args)
    else:
        {"probe": cmd_probe, "camera": cmd_camera, "pipeline": cmd_pipeline}[args.stage](args, extra)


if __name__ == "__main__":
    main()
