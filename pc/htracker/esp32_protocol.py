"""esp32_protocol.py — framed binary protocol PC <-> ESP32 (spec: docs/protocollo.md).

Frame:  0xAA 0x55 | ver | seq | type | len | payload[len] | crc16_lo crc16_hi
CRC16-CCITT-FALSE (poly 0x1021, init 0xFFFF) over ver..payload. Little endian.

The parser resynchronises on the 2-byte header and validates length + CRC, so
ASCII noise (ESP boot ROM text, an old REPL firmware) is skipped, never executed.
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass
from enum import IntEnum

HEADER = b"\xAA\x55"
VERSION = 1
MAX_PAYLOAD = 32
_OVERHEAD = 2 + 4 + 2           # header + (ver seq type len) + crc


class MsgType(IntEnum):
    # PC -> ESP
    ERROR = 0x01        # int16 dx*1e4, int16 dy*1e4, uint32 pc_ts_ms
    ARM = 0x02
    DISARM = 0x03
    HALT = 0x04         # emergency stop: disarm + centre
    CENTER = 0x05
    HEARTBEAT = 0x06
    SET_ANGLE = 0x07    # uint8 axis, int16 deg*10, uint16 speed deg/s (0 = default)
    # ESP -> PC
    ACK = 0x81          # uint8 acked_seq, uint8 acked_type, uint8 result
    STATUS = 0x82       # see Status
    LOG = 0x83          # utf-8 text


# Commands that the ESP must acknowledge (the PC retries them until ACK).
ACKED_TYPES = frozenset({MsgType.ARM, MsgType.DISARM, MsgType.HALT,
                         MsgType.CENTER, MsgType.SET_ANGLE})


class AckResult(IntEnum):
    OK = 0
    REJECTED = 1        # e.g. ARM refused because the PCA9685 is not responding
    BAD_PAYLOAD = 2


class Axis(IntEnum):
    PAN = 0
    TILT = 1


class EspState(IntEnum):
    BOOT = 0
    DISARMED = 1
    TRK = 2
    HOLD = 3
    SEARCH = 4
    LINK_LOST = 5
    MANUAL = 6


FLAG_ARMED = 0x01
FLAG_HW_OK = 0x02


def crc16_ccitt(data: bytes, crc: int = 0xFFFF) -> int:
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


@dataclass(frozen=True)
class Frame:
    seq: int
    type: int
    payload: bytes = b""
    version: int = VERSION


@dataclass(frozen=True)
class Status:
    state: EspState
    flags: int
    pan_deg: float
    tilt_deg: float
    err_age_ms: int
    rx_ok: int
    rx_bad: int
    i2c_err: int
    last_pc_ts_ms: int

    _FMT = "<BBhhHHHHI"

    @property
    def armed(self) -> bool:
        return bool(self.flags & FLAG_ARMED)

    @property
    def hw_ok(self) -> bool:
        return bool(self.flags & FLAG_HW_OK)

    def pack(self) -> bytes:
        return struct.pack(self._FMT, int(self.state), self.flags,
                           round(self.pan_deg * 10), round(self.tilt_deg * 10),
                           self.err_age_ms, self.rx_ok, self.rx_bad,
                           self.i2c_err, self.last_pc_ts_ms)

    @classmethod
    def unpack(cls, payload: bytes) -> "Status":
        st, fl, pan, tilt, age, ok, bad, i2c, ts = struct.unpack(cls._FMT, payload)
        try:
            state = EspState(st)
        except ValueError:
            state = EspState.BOOT
        return cls(state, fl, pan / 10.0, tilt / 10.0, age, ok, bad, i2c, ts)


STATUS_SIZE = struct.calcsize(Status._FMT)


def encode(frame: Frame) -> bytes:
    if len(frame.payload) > MAX_PAYLOAD:
        raise ValueError(f"payload {len(frame.payload)} B > {MAX_PAYLOAD}")
    body = bytes((frame.version & 0xFF, frame.seq & 0xFF, frame.type & 0xFF,
                  len(frame.payload))) + frame.payload
    return HEADER + body + struct.pack("<H", crc16_ccitt(body))


def _q(value: float, name: str) -> int:
    if not math.isfinite(value):
        raise ValueError(f"{name} is not finite: {value!r}")
    return round(max(-1.0, min(1.0, value)) * 10000)


def error_payload(dx: float, dy: float, pc_ts_ms: int) -> bytes:
    """dx, dy in [-1, 1] (clamped); non-finite values raise ValueError."""
    return struct.pack("<hhI", _q(dx, "dx"), _q(dy, "dy"), pc_ts_ms & 0xFFFFFFFF)


def decode_error(payload: bytes) -> tuple[float, float, int]:
    dx, dy, ts = struct.unpack("<hhI", payload)
    return dx / 10000.0, dy / 10000.0, ts


def set_angle_payload(axis: Axis, degrees: float, speed_dps: float = 0.0) -> bytes:
    if not (math.isfinite(degrees) and math.isfinite(speed_dps)):
        raise ValueError("angle/speed must be finite")
    if not 0.0 <= degrees <= 180.0:
        raise ValueError(f"angle {degrees} outside 0..180")
    return struct.pack("<BhH", int(axis), round(degrees * 10),
                       max(0, min(0xFFFF, round(speed_dps))))


def ack_payload(acked_seq: int, acked_type: int, result: AckResult) -> bytes:
    return bytes((acked_seq & 0xFF, acked_type & 0xFF, int(result)))


def decode_ack(payload: bytes) -> tuple[int, int, AckResult]:
    seq, typ, res = payload[0], payload[1], payload[2]
    try:
        result = AckResult(res)
    except ValueError:
        result = AckResult.BAD_PAYLOAD
    return seq, typ, result


class FrameParser:
    """Incremental stream parser: feed() arbitrary chunks, get whole frames."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.crc_errors = 0
        self.resync_bytes = 0      # bytes skipped while hunting for a header
        self.ascii_seen = bytearray()   # last skipped printable bytes (diagnostics)

    def _skip(self, n: int) -> None:
        for b in self._buf[:n]:
            if 32 <= b < 127 or b in (10, 13):
                self.ascii_seen.append(b)
        del self.ascii_seen[:-256]
        self.resync_bytes += n
        del self._buf[:n]

    def feed(self, data: bytes) -> list[Frame]:
        self._buf += data
        out: list[Frame] = []
        while True:
            idx = self._buf.find(HEADER)
            if idx < 0:
                # keep a trailing 0xAA: it may be the first header byte
                keep = 1 if self._buf[-1:] == HEADER[:1] else 0
                self._skip(len(self._buf) - keep)
                return out
            if idx:
                self._skip(idx)
            if len(self._buf) < 6:
                return out
            length = self._buf[5]
            if length > MAX_PAYLOAD or self._buf[2] != VERSION:
                self._skip(1)          # not a real header: hunt again
                continue
            total = _OVERHEAD + length
            if len(self._buf) < total:
                return out
            body = bytes(self._buf[2:6 + length])
            (crc,) = struct.unpack_from("<H", self._buf, 6 + length)
            if crc != crc16_ccitt(body):
                self.crc_errors += 1
                self._skip(1)
                continue
            out.append(Frame(seq=body[1], type=body[2], payload=body[4:],
                             version=body[0]))
            del self._buf[:total]

    def looks_like_old_firmware(self) -> bool:
        """The pre-rebuild firmware speaks an ASCII REPL: 'head>' prompt, 1 Hz lines
        'X <state> pan <p> tilt <t> eta <ms> ms' and 'S <pan> <tilt> <state>'."""
        a = bytes(self.ascii_seen)
        return b"head>" in a or (b" pan " in a and b" tilt " in a) or b" eta " in a
