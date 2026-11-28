"""Cross-check the FIRMWARE codec (main/protocol.cpp) against the Python one.

Needs a host C++ compiler: `zig c++` (pip install ziglang) or g++/clang++.
Skipped when none is available.
"""

import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from htracker.esp32_protocol import (Frame, FrameParser, MsgType, ack_payload, encode,
                                     error_payload, set_angle_payload, Axis)

ROOT = Path(__file__).resolve().parents[2]
SRC = [ROOT / "main" / "protocol.cpp", ROOT / "main" / "host_test" / "protocol_host_test.cpp"]


def _compiler():
    for cxx in ("g++", "clang++"):
        if shutil.which(cxx):
            return [cxx]
    try:
        import ziglang  # noqa: F401
        return [sys.executable, "-m", "ziglang", "c++"]
    except ImportError:
        return None


@pytest.fixture(scope="module")
def binary(tmp_path_factory):
    cxx = _compiler()
    if cxx is None:
        pytest.skip("no host C++ compiler")
    exe = tmp_path_factory.mktemp("fw") / ("proto_test.exe" if sys.platform == "win32"
                                           else "proto_test")
    subprocess.run(cxx + ["-std=c++17", "-O1", "-Wall", "-Wextra", "-Werror", "-o", str(exe),
                          *map(str, SRC)], check=True, capture_output=True, timeout=300)
    return exe


def test_firmware_parses_python_frames(binary):
    good = [encode(Frame(1, MsgType.ERROR, error_payload(0.5, -0.25, 4242))),
            encode(Frame(2, MsgType.ARM)),
            encode(Frame(3, MsgType.SET_ANGLE, set_angle_payload(Axis.TILT, 95.5, 30)))]
    bad = bytearray(encode(Frame(4, MsgType.HALT)))
    bad[-2] ^= 1
    stream = [b"head> D 0.1 0.2\r\n" + good[0], bytes(bad), b"\xAA\xAA" + good[1], good[2]]
    inp = "\n".join(s.hex() for s in stream) + "\n"
    out = subprocess.run([str(binary)], input=inp, capture_output=True, text=True,
                         timeout=30, check=True).stdout.splitlines()
    frames = [line.split() for line in out if line.startswith("F ")]
    assert [(int(f[1]), int(f[2])) for f in frames] == [(1, 0x01), (2, 0x02), (3, 0x07)]
    assert frames[0][4] == error_payload(0.5, -0.25, 4242).hex()
    assert "CRCERR 1" in out


def test_python_parses_firmware_frames(binary):
    out = subprocess.run([str(binary)], input="", capture_output=True, text=True,
                         timeout=30, check=True).stdout.splitlines()
    enc = bytes.fromhex(next(line for line in out if line.startswith("E ")).split()[1])
    assert enc == encode(Frame(9, MsgType.ACK, ack_payload(7, MsgType.ARM, 0)))
    frames = FrameParser().feed(enc)
    assert len(frames) == 1 and frames[0].type == MsgType.ACK
    assert "C 29b1" in out
