#!/usr/bin/env python3
"""flash.py — flasha l'ESP32-S3 senza ESP-IDF: serve solo Python + esptool.

Uso:
    python flash.py COM7              # flasha sulla COM7
    python flash.py --list            # elenca le porte disponibili

I file .bin sono gia' compilati in firmware/ (commit 8ba71f1).
Se serve ricompilare: vedi SETUP.md (serve ESP-IDF completo).
"""

import argparse
import subprocess
import sys
from pathlib import Path

FIRMWARE = Path(__file__).resolve().parent / "firmware"

# Indirizzi di flash (fissi per ESP32-S3, partizione factory 1MB)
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
            print(f"ERRORE: manca firmware/{b}")
            return False
    print("firmware: OK (3 file .bin presenti)")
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


def main() -> None:
    parser = argparse.ArgumentParser(description="Flash ESP32-S3 (kit portabile)")
    parser.add_argument("port", nargs="?", help="porta COM (es. COM7)")
    parser.add_argument("--list", action="store_true", help="elenca le porte")
    args = parser.parse_args()

    if not check_firmware():
        sys.exit(1)

    # assicurati che esptool ci sia
    try:
        import esptool  # noqa: F401
    except ImportError:
        print("installo esptool...")
        subprocess.run([sys.executable, "-m", "pip", "install", "-q", "esptool"], check=True)

    if args.list or not args.port:
        list_ports()
        if not args.port:
            print("\nuso: python flash.py COM<N>")
        return

    print(f"flasho su {args.port}...")
    cmd = [sys.executable, "-m", "esptool"] + ["--port", args.port] + FLASH_ARGS
    result = subprocess.run(cmd)
    if result.returncode == 0:
        print("\nflash completato — riavvia la scheda (bottone EN) e premi SPAZIO nel tracker")
    else:
        print(f"\nflash FALLITO (exit {result.returncode})")
        print("controlli: cavo USB dati? porta giusta? driver CP210x installati?")


if __name__ == "__main__":
    main()
