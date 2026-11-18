#!/usr/bin/env python3
"""flash.py -- flasha l'ESP32-S3 senza ESP-IDF: serve solo Python + esptool.

Uso:
    python flash.py COM7              # flasha sulla COM7
    python flash.py --list            # elenca le porte disponibili

Funziona anche come .exe (PyInstaller): i .bin sono inclusi.
"""

import argparse
import sys
from pathlib import Path

# Trova i firmware: accanto allo script, o nel bundle PyInstaller
if getattr(sys, "frozen", False):
    FIRMWARE = Path(sys._MEIPASS) / "firmware"
else:
    FIRMWARE = Path(__file__).resolve().parent / "firmware"

FLASH_ARGS = [
    "--chip", "esp32s3",
    "-b", "460800",
    "--before", "default-reset",
    "--after", "hard-reset",
    "write-flash",
    "--flash-mode", "dio",
    "--flash-size", "16MB",
    "--flash-freq", "80m",
    "0x0", str(FIRMWARE / "bootloader.bin"),
    "0x8000", str(FIRMWARE / "partition-table.bin"),
    "0x10000", str(FIRMWARE / "esp32-s3.bin"),
]


def check_firmware() -> bool:
    bins = ["bootloader.bin", "partition-table.bin", "esp32-s3.bin"]
    for b in bins:
        if not (FIRMWARE / b).exists():
            print(f"ERRORE: manca {FIRMWARE / b}")
            return False
    print("firmware: OK (3 file .bin)")
    return True


def list_ports() -> None:
    try:
        import serial.tools.list_ports
        ports = list(serial.tools.list_ports.comports())
        if not ports:
            print("nessuna porta seriale trovata")
        for p in ports:
            print(f"  {p.device}: {p.description}")
    except ImportError:
        print("pip install pyserial per elencare le porte")


def do_flash(port: str) -> int:
    """Flasha usando l'API Python di esptool (niente subprocess)."""
    import esptool
    argv = ["--port", port] + FLASH_ARGS
    print(f"flasho su {port}...")
    try:
        esptool.main(argv)
        print("\nflash completato! Riavvia la scheda (bottone EN).")
        return 0
    except SystemExit as e:
        # esptool chiama sys.exit(): cattura e riporta
        if e.code == 0:
            print("\nflash completato! Riavvia la scheda (bottone EN).")
            return 0
        print(f"\nflash FALLITO (exit {e.code})")
        return 1
    except Exception as e:
        print(f"\nflash FALLITO: {e}")
        return 1


def main() -> None:
    parser = argparse.ArgumentParser(description="Flash ESP32-S3")
    parser.add_argument("port", nargs="?", help="porta COM (es. COM7)")
    parser.add_argument("--list", action="store_true", help="elenca le porte")
    args = parser.parse_args()

    if args.list or not args.port:
        list_ports()
        if not args.port:
            print("\nuso: flash.exe COM<N>")
        return

    if not check_firmware():
        sys.exit(1)

    sys.exit(do_flash(args.port))


if __name__ == "__main__":
    main()
