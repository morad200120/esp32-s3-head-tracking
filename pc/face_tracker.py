#!/usr/bin/env python3
"""Head tracker - PC side. Entry point (kept under the historical name).

    python face_tracker.py --port COM7              # normal run
    python face_tracker.py --port COM7 --debug      # debug overlay
    python face_tracker.py --benchmark 20           # headless per-stage report
    python face_tracker.py --sim --debug            # no camera, no ESP32

Keys: SPACE arm/disarm (explicit, from the ESP's real state) - ESC halt -
C centre - TAB next face - click select - D debug - X/Y kick - F fullscreen - Q quit.
All tuning lives in config.yaml (see docs/rebuild.md).
"""

import sys

from htracker.app import main

if __name__ == "__main__":
    sys.exit(main())
