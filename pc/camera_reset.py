"""camera_reset.py — recover a camera that shows a flat grey/white/black image.

Cause: on generic UVC modules a manual exposure value is stored in the camera and
the image stays flat afterwards. This script tries several auto-exposure settings
on the MSMF backend and prints, for each, how much picture there is
(contrast = standard deviation of the grey levels; < 3 means flat).

    python camera_reset.py --camera 1            # try the settings, stop at the first that works
    python camera_reset.py --camera 1 --dialog   # open the DirectShow driver panel instead
    python camera_reset.py --camera 1 --save out.png

Close face_tracker.py / OBS / the Camera app first.
"""

from __future__ import annotations

import argparse
import sys
import time

import cv2
import numpy as np

# (AUTO_EXPOSURE, EXPOSURE or None). MSMF/DSHOW/V4L2 each use a different convention,
# so several are tried. EXPOSURE is log2(seconds) on Windows.
ATTEMPTS = [
    ("untouched", None, None),
    ("auto 0.75 (DSHOW convention)", 0.75, None),
    ("auto 1 (MSMF: on)", 1.0, None),
    ("auto 3 (V4L2 convention)", 3.0, None),
    ("manual -7 after auto", 0.25, -7.0),
    ("manual -5 (31 ms)", 0.25, -5.0),
    ("manual -9 (2 ms)", 0.25, -9.0),
]


def grab(cap: cv2.VideoCapture, n: int = 15) -> np.ndarray | None:
    frame = None
    for _ in range(n):            # drop a few frames: settings take time to apply
        ok, f = cap.read()
        if ok and f is not None:
            frame = f
        time.sleep(0.02)
    return frame


def stats(frame: np.ndarray) -> tuple[float, float]:
    g = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    return float(g.mean()), float(g.std())


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--camera", type=int, default=0)
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=800)
    p.add_argument("--fps", type=float, default=120.0)
    p.add_argument("--dialog", action="store_true",
                   help="open the DirectShow driver panel (tick 'Auto' next to Exposure, or 'Default')")
    p.add_argument("--save", help="save the first good frame here")
    a = p.parse_args()

    if a.dialog:
        cap = cv2.VideoCapture(a.camera, cv2.CAP_DSHOW)
        if not cap.isOpened():
            print("DirectShow cannot open the camera")
            return 1
        print("Panel opened: Camera Control tab -> Exposure: tick Auto (or press Default). "
              "Close the panel, then press Enter here.")
        cap.set(cv2.CAP_PROP_SETTINGS, 1)
        input()
        cap.release()
        return 0

    cap = cv2.VideoCapture(a.camera, cv2.CAP_MSMF)
    if not cap.isOpened():
        print(f"camera {a.camera} does not open (wrong index? used by another app?)")
        return 1
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height)
    cap.set(cv2.CAP_PROP_FPS, a.fps)

    good = None
    for name, auto, exp in ATTEMPTS:
        if auto is not None:
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, auto)
        if exp is not None:
            cap.set(cv2.CAP_PROP_EXPOSURE, exp)
        frame = grab(cap)
        if frame is None:
            print(f"{name:<32} no frames")
            continue
        mean, std = stats(frame)
        ok = std >= 8 and 20 <= mean <= 235
        print(f"{name:<32} mean {mean:6.1f}  contrast {std:5.1f}  {'OK' if ok else 'flat'}")
        if ok and good is None:
            good = (name, frame)
            break

    cap.release()
    if good is None:
        print("\nNo setting gave a usable picture. Next: unplug the camera, wait 10 s, replug "
              "(try another USB port), or run with --dialog.")
        return 1
    print(f"\nWorks with: {good[0]}. Put the matching value in config.yaml "
          "(exposure_mode: auto / unchanged) and start the tracker.")
    if a.save:
        cv2.imwrite(a.save, good[1])
        print("saved", a.save)
    return 0


if __name__ == "__main__":
    sys.exit(main())
