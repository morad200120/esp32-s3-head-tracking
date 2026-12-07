"""center_servos.py — put pan and tilt at 90 deg (1500 us) and HOLD them there.

Use it while assembling: with the servos powered and held at the centre you
fit the horns / the structure so that the mechanical centre = servo centre.

    python center_servos.py --port COM7
    python center_servos.py --port COM7 --pan 90 --tilt 90     # other angles (0..180)

Keep this window open while you work: the script keeps the link alive
(heartbeat) and the ESP holds the position. Ctrl+C = HALT (disarm + centre) and exit.
Close face_tracker.py, idf monitor and any serial terminal first: only one program
can use the COM port.

Safety: the servo moves as soon as it is armed, so keep hands and cables away
from the mechanism until the status line says "holding".
"""

from __future__ import annotations

import argparse
import logging
import sys
import time

from htracker.config import SerialConfig
from htracker.esp32_protocol import Axis
from htracker.servo_controller import ServoController


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", required=True, help="e.g. COM7")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--pan", type=float, default=90.0, help="pan angle, 0..180 (default 90)")
    p.add_argument("--tilt", type=float, default=90.0, help="tilt angle, 0..180 (default 90)")
    p.add_argument("--connect-timeout", type=float, default=10.0)
    args = p.parse_args()

    for name, v in (("pan", args.pan), ("tilt", args.tilt)):
        if not 0.0 <= v <= 180.0:
            print(f"--{name} must be between 0 and 180")
            return 2

    logging.basicConfig(level=logging.WARNING, format="%(levelname)s %(message)s")
    sc = ServoController(SerialConfig(port=args.port, baud=args.baud))
    sc.start()
    try:
        t0 = time.monotonic()
        while not sc.stats.alive:
            if time.monotonic() - t0 > args.connect_timeout:
                print("ESP32 not answering:", sc.silence_reason())
                return 1
            time.sleep(0.05)
        # the controller sends DISARM first on connect: wait for it to finish
        time.sleep(0.4)
        snap = sc.snapshot()
        if not snap["hw_ok"]:
            print("PCA9685 not responding (hw_ok = false): check SDA/SCL, V+ and the board power.")
            return 1

        print("ESP32 connected. ARM -> servo movement starts, keep clear of the mechanism.")
        sc.arm()
        t0 = time.monotonic()
        while not (sc.status and sc.status.armed):
            if time.monotonic() - t0 > 3.0:
                print("ARM was not accepted (see warnings above).")
                return 1
            time.sleep(0.05)

        if args.pan == 90.0 and args.tilt == 90.0:
            sc.center()
        else:
            sc.set_angle(Axis.PAN, args.pan)
            sc.set_angle(Axis.TILT, args.tilt)

        print("Holding. Fit the horns / structure now. Ctrl+C to release.")
        while True:
            s = sc.snapshot()
            print(f"\r{s['esp_state']:<9} armed={s['esp_armed']!s:<5} "
                  f"pan={s['pan']:6.1f}  tilt={s['tilt']:6.1f}  link={'ok' if s['alive'] else 'LOST'}   ",
                  end="", flush=True)
            if not s["alive"]:
                print("\nLink lost: the servos are released.")
                return 1
            time.sleep(0.2)
    except KeyboardInterrupt:
        print("\nReleasing (HALT).")
        return 0
    finally:
        sc.stop()


if __name__ == "__main__":
    sys.exit(main())
