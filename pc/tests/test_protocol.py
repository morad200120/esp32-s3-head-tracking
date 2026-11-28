import math
import struct

import pytest

from htracker.esp32_protocol import (AckResult, Axis, EspState, FLAG_ARMED, FLAG_HW_OK,
                                     Frame, FrameParser, MAX_PAYLOAD, MsgType, Status,
                                     ack_payload, crc16_ccitt, decode_ack, decode_error,
                                     encode, error_payload, set_angle_payload)


def test_crc_reference_vector():
    assert crc16_ccitt(b"123456789") == 0x29B1     # CRC-16/CCITT-FALSE check value


def test_roundtrip_and_layout():
    raw = encode(Frame(7, MsgType.ERROR, error_payload(0.5, -0.25, 1234)))
    assert raw[:2] == b"\xAA\x55" and raw[2] == 1 and raw[3] == 7 and raw[5] == 8
    frames = FrameParser().feed(raw)
    assert len(frames) == 1 and frames[0].seq == 7
    dx, dy, ts = decode_error(frames[0].payload)
    assert (dx, dy, ts) == (0.5, -0.25, 1234)


def test_byte_by_byte_and_split_chunks():
    raw = encode(Frame(1, MsgType.ARM)) + encode(Frame(2, MsgType.HALT))
    p = FrameParser()
    out = []
    for b in raw:
        out += p.feed(bytes([b]))
    assert [f.type for f in out] == [MsgType.ARM, MsgType.HALT]


def test_resync_after_garbage_and_ascii():
    p = FrameParser()
    junk = b"ets Jun  8 2016 boot\r\nhead> \xAA\x00\xAA"
    out = p.feed(junk + encode(Frame(3, MsgType.CENTER)) + b"\x55\x55")
    assert [f.seq for f in out] == [3]
    assert p.resync_bytes > 0
    assert p.looks_like_old_firmware()


def test_bad_crc_rejected_then_next_frame_ok():
    good = encode(Frame(4, MsgType.DISARM))
    bad = bytearray(encode(Frame(5, MsgType.ARM)))
    bad[-1] ^= 0xFF
    p = FrameParser()
    out = p.feed(bytes(bad) + good)
    assert [f.seq for f in out] == [4]
    assert p.crc_errors == 1


def test_corrupted_payload_never_executes():
    raw = bytearray(encode(Frame(9, MsgType.ERROR, error_payload(0.1, 0.1, 0))))
    raw[7] ^= 0x40          # flip a bit inside dx
    assert FrameParser().feed(bytes(raw)) == []


def test_oversized_length_is_not_a_header():
    p = FrameParser()
    fake = b"\xAA\x55\x01\x00\x01\xFF"     # len 255 > MAX_PAYLOAD
    out = p.feed(fake + encode(Frame(1, MsgType.HEARTBEAT)))
    assert [f.type for f in out] == [MsgType.HEARTBEAT]


def test_partial_frame_waits():
    raw = encode(Frame(1, MsgType.ERROR, error_payload(0, 0, 0)))
    p = FrameParser()
    assert p.feed(raw[:5]) == []
    assert p.feed(raw[5:-1]) == []
    assert len(p.feed(raw[-1:])) == 1


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_error_payload_rejects_non_finite(bad):
    with pytest.raises(ValueError):
        error_payload(bad, 0.0, 0)


def test_error_payload_clamps_range():
    dx, dy, _ = decode_error(error_payload(3.0, -7.0, 0))
    assert (dx, dy) == (1.0, -1.0)


def test_set_angle_limits():
    assert len(set_angle_payload(Axis.PAN, 90.0, 30)) == 5
    for bad in (-1.0, 181.0, math.nan):
        with pytest.raises(ValueError):
            set_angle_payload(Axis.TILT, bad)


def test_payload_size_limit():
    with pytest.raises(ValueError):
        encode(Frame(1, MsgType.LOG, b"x" * (MAX_PAYLOAD + 1)))


def test_status_and_ack_roundtrip():
    st = Status(EspState.TRK, FLAG_ARMED | FLAG_HW_OK, 91.5, 88.0, 12, 100, 2, 0, 777)
    payload = st.pack()
    assert len(payload) == 18          # must match link.cpp send_status
    back = Status.unpack(payload)
    assert back.armed and back.hw_ok and back.state == EspState.TRK
    assert back.pan_deg == 91.5 and back.last_pc_ts_ms == 777
    assert decode_ack(ack_payload(5, MsgType.ARM, AckResult.REJECTED)) == (
        5, MsgType.ARM, AckResult.REJECTED)


def test_wire_format_matches_firmware_layout():
    # ERROR payload as parsed by link.cpp: int16 dx*1e4, int16 dy*1e4, uint32 ts
    assert error_payload(0.1234, -0.5, 0xDEADBEEF) == struct.pack("<hhI", 1234, -5000,
                                                                   0xDEADBEEF)
