"""servo_controller.py — the PC side of the ESP32 link, in its own thread.

The vision thread only calls non-blocking methods (submit_error, arm, ...):
every serial read/write happens here, so a stalled or unplugged USB-UART can
never freeze the video. Guarantees:
  * errors: latest-wins, each one sent at most once, rate-limited to send_hz;
  * commands (ARM/DISARM/HALT/CENTER/SET_ANGLE): sent with a sequence number
    and retried until ACKed (HALT jumps the queue and is retried until ACK);
  * heartbeat at heartbeat_hz so the ESP watchdog knows the PC is alive;
  * link down (no STATUS for link_timeout_s, or a serial exception): the PC
    drops its ARM intention and reconnects; on every (re)connect it sends
    DISARM first, so the head never resumes moving without a human re-arming.
"""

from __future__ import annotations

import csv
import logging
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Callable, Protocol

from .config import SerialConfig
from .esp32_protocol import (AckResult, Axis, Frame, FrameParser,
                             MsgType, Status, decode_ack, encode, error_payload,
                             set_angle_payload)

log = logging.getLogger(__name__)


class SerialPort(Protocol):
    in_waiting: int
    def write(self, data: bytes) -> int | None: ...
    def read(self, n: int) -> bytes: ...
    def close(self) -> None: ...


def open_serial(cfg: SerialConfig) -> SerialPort:
    import serial  # local import: video-only mode does not need pyserial
    return serial.Serial(cfg.port, cfg.baud, timeout=0, write_timeout=cfg.write_timeout_s)


@dataclass
class _Pending:
    type: MsgType
    payload: bytes
    seq: int = -1
    sent_at: float = 0.0
    attempts: int = 0


@dataclass
class LinkStats:
    connected: bool = False
    alive: bool = False
    old_firmware: bool = False
    tx_frames: int = 0
    tx_errors: int = 0
    errors_sent: int = 0
    rx_frames: int = 0
    crc_errors: int = 0
    nacks: int = 0
    retries: int = 0
    failed_commands: int = 0
    reconnects: int = 0
    rtt_ms: float = 0.0          # PC timestamp echoed back in STATUS
    send_rate: float = 0.0       # ERROR frames per second


class ServoController:
    def __init__(self, cfg: SerialConfig,
                 opener: Callable[[SerialConfig], SerialPort] = open_serial,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self.cfg = cfg
        self._opener = opener
        self._clock = clock
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._port: SerialPort | None = None
        self._parser = FrameParser()
        self._seq = 0
        self._error: tuple[float, float, int] | None = None   # latest unsent error
        self._commands: deque[_Pending] = deque()
        self._inflight: _Pending | None = None
        self._last_tx = 0.0
        self._last_error_tx = 0.0
        self._last_status = 0.0
        self._last_open_try = -1e9
        self._consecutive_tx_errors = 0
        self._dead_connects = 0          # connections closed by write failures, 0 bytes received
        self._rx_bytes = 0
        self._silence_reported = False
        self._connected_at = 0.0
        self._error_times: deque[float] = deque(maxlen=120)
        self._csv = None
        self._csv_file = None
        self.status: Status | None = None
        self.stats = LinkStats()
        self.desired_armed = False
        self.on_send: Callable[[int], None] | None = None    # called with pc_ts_ms

    # --- API for the vision / UI thread (never blocks on I/O) -----------------
    def start(self) -> None:
        if self.cfg.command_log:
            self._csv_file = open(self.cfg.command_log, "w", newline="", encoding="utf-8")
            self._csv = csv.writer(self._csv_file)
            self._csv.writerow(["t_s", "dir", "seq", "type", "payload_hex"])
        self._thread = threading.Thread(target=self._run, name="serial", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        if self._thread is not None:
            # best effort: leave the head disarmed and centred
            self.halt()
            deadline = time.monotonic() + 0.5
            while time.monotonic() < deadline and self._has_work():
                time.sleep(0.01)
            self._stop.set()
            self._wake.set()
            self._thread.join(timeout=1.0)
        self._close()
        if self._csv_file:
            self._csv_file.close()

    def submit_error(self, dx: float, dy: float, pc_ts_ms: int) -> None:
        with self._lock:
            self._error = (dx, dy, pc_ts_ms)
        self._wake.set()

    def arm(self) -> None:
        if not self.stats.alive:
            log.error("cannot ARM: the ESP32 is not answering (no STATUS). %s",
                      self.silence_reason())
            return
        self.desired_armed = True
        self._enqueue(MsgType.ARM)

    def disarm(self) -> None:
        self.desired_armed = False
        self._enqueue(MsgType.DISARM)

    def silence_reason(self) -> str:
        if not self.stats.connected:
            return "Serial port not open (wrong COM? used by a serial monitor?)."
        if self.stats.old_firmware:
            return "It runs the OLD ASCII firmware: build and flash the new one."
        if self._rx_bytes == 0:
            return ("Zero bytes received: firmware not flashed/not running, board in "
                    "download mode, or wrong COM port. Press RESET on the board.")
        text = bytes(self._parser.ascii_seen[-80:]).decode("ascii", "replace").strip()
        return (f"{self._rx_bytes} bytes received but no valid frame"
                + (f" (text seen: {text!r})" if text else "")
                + ". Check baud 115200 and that the NEW firmware is flashed.")

    def toggle_arm(self) -> None:
        # explicit command derived from the ESP's REAL state, never a blind toggle
        armed = self.status.armed if (self.status and self.stats.alive) else self.desired_armed
        self.disarm() if armed else self.arm()

    def halt(self) -> None:
        self.desired_armed = False
        with self._lock:
            self._commands = deque(c for c in self._commands if c.type != MsgType.ARM)
            self._commands.appendleft(_Pending(MsgType.HALT, b""))
            self._error = None
        self._wake.set()

    def center(self) -> None:
        self._enqueue(MsgType.CENTER)

    def set_angle(self, axis: Axis, degrees: float, speed_dps: float = 0.0) -> None:
        self._enqueue(MsgType.SET_ANGLE, set_angle_payload(axis, degrees, speed_dps))

    def snapshot(self) -> dict:
        with self._lock:
            s = self.stats
            return {"connected": s.connected, "alive": s.alive,
                    "old_firmware": s.old_firmware,
                    "esp_armed": bool(self.status and self.status.armed),
                    "esp_state": self.status.state.name if self.status else "-",
                    "hw_ok": bool(self.status and self.status.hw_ok),
                    "pan": self.status.pan_deg if self.status else 0.0,
                    "tilt": self.status.tilt_deg if self.status else 0.0,
                    "rtt_ms": s.rtt_ms, "send_rate": s.send_rate,
                    "crc_errors": s.crc_errors, "tx_errors": s.tx_errors,
                    "reconnects": s.reconnects,
                    "esp_rx_bad": self.status.rx_bad if self.status else 0}

    # --- internals ---------------------------------------------------------------
    def _has_work(self) -> bool:
        with self._lock:
            return bool(self._commands) or self._inflight is not None

    def _enqueue(self, typ: MsgType, payload: bytes = b"") -> None:
        with self._lock:
            self._commands.append(_Pending(typ, payload))
        self._wake.set()

    def _close(self) -> None:
        if self._port is not None:
            try:
                self._port.close()
            except Exception:   # noqa: BLE001
                pass
        self._port = None
        if self._consecutive_tx_errors >= 3 and self._rx_bytes == 0:
            self._dead_connects += 1
            if self._dead_connects == 3:
                log.error("serial: %s opens but EVERY write times out and nothing is "
                          "received (3 times in a row). Most likely the wrong COM port "
                          "(the ESP32-S3 has two USB ports: use the one wired to UART0, "
                          "not the native USB one), or the board is stuck in download "
                          "mode / a boot loop. Check Device Manager and press RESET.",
                          self.cfg.port)
        if self.stats.connected:
            log.warning("serial: link closed")
        self.stats.connected = False
        self.stats.alive = False
        self.desired_armed = False

    def _log_frame(self, direction: str, frame: Frame) -> None:
        if self._csv is not None:
            self._csv.writerow([f"{self._clock():.4f}", direction, frame.seq,
                                MsgType(frame.type).name if frame.type in MsgType._value2member_map_
                                else frame.type, frame.payload.hex()])

    def _send(self, typ: MsgType, payload: bytes = b"") -> int | None:
        assert self._port is not None
        seq = self._seq = (self._seq + 1) & 0xFF
        frame = Frame(seq, int(typ), payload)
        try:
            self._port.write(encode(frame))
        except Exception as exc:   # noqa: BLE001 — SerialTimeoutException, OSError...
            self.stats.tx_errors += 1
            self._consecutive_tx_errors += 1
            log.warning("serial: write failed (%s)", exc)
            if self._consecutive_tx_errors >= 3:
                self._close()
            return None
        self._consecutive_tx_errors = 0
        self.stats.tx_frames += 1
        self._last_tx = self._clock()
        self._log_frame("tx", frame)
        if typ != MsgType.ERROR and typ != MsgType.HEARTBEAT:
            log.info("serial: -> %s seq %d", typ.name, seq)
        return seq

    def _connect(self, now: float) -> None:
        if not self.cfg.port or now - self._last_open_try < self.cfg.reconnect_s:
            return
        self._last_open_try = now
        try:
            self._port = self._opener(self.cfg)
        except Exception as exc:   # noqa: BLE001
            log.debug("serial: open %s failed: %s", self.cfg.port, exc)
            return
        self.stats.connected = True
        self._rx_bytes = 0
        self._consecutive_tx_errors = 0   # a stale count made ONE failed write close the new link
        self._silence_reported = False
        self._connected_at = now
        self.stats.reconnects += 1
        self._parser = FrameParser()
        self._last_status = now
        with self._lock:
            self._inflight = None
            self._commands = deque(c for c in self._commands if c.type == MsgType.HALT)
            self._commands.append(_Pending(MsgType.DISARM, b""))
        log.info("serial: connected to %s @ %d — sending DISARM (safe state)",
                 self.cfg.port, self.cfg.baud)

    def _receive(self, now: float) -> None:
        assert self._port is not None
        try:
            n = self._port.in_waiting
            data = self._port.read(n) if n else b""
        except Exception as exc:   # noqa: BLE001
            log.warning("serial: read failed (%s)", exc)
            self._close()
            return
        if not data:
            return
        self._rx_bytes += len(data)
        for frame in self._parser.feed(data):
            self.stats.rx_frames += 1
            self._log_frame("rx", frame)
            self._handle(frame, now)
        self.stats.crc_errors = self._parser.crc_errors
        if not self.stats.old_firmware and self._parser.looks_like_old_firmware():
            self.stats.old_firmware = True
            log.error("serial: the ESP32 answers with the OLD ASCII firmware "
                      "('head>' prompt). Flash the new firmware (docs/rebuild.md).")

    def _handle(self, frame: Frame, now: float) -> None:
        if frame.type == MsgType.STATUS:
            try:
                st = Status.unpack(frame.payload)
            except Exception:   # noqa: BLE001
                return
            with self._lock:
                self.status = st
            if not self.stats.alive:
                log.info("serial: ESP alive (%s, armed=%s, hw_ok=%s)",
                         st.state.name, st.armed, st.hw_ok)
            self.stats.alive = True
            self._dead_connects = 0
            self._last_status = now
            if st.last_pc_ts_ms:
                self.stats.rtt_ms = float((int(now * 1000) - st.last_pc_ts_ms) & 0xFFFFFFFF)
        elif frame.type == MsgType.ACK and len(frame.payload) >= 3:
            seq, typ, result = decode_ack(frame.payload)
            inf = self._inflight
            if inf is not None and inf.seq == seq and int(inf.type) == typ:
                if result != AckResult.OK:
                    self.stats.nacks += 1
                    log.error("serial: ESP rejected %s (%s)", inf.type.name, result.name)
                    if inf.type == MsgType.ARM:
                        self.desired_armed = False
                self._inflight = None
        elif frame.type == MsgType.LOG:
            log.info("esp: %s", frame.payload.decode("utf-8", "replace"))

    def _service_commands(self, now: float) -> None:
        inf = self._inflight
        if inf is not None and now - inf.sent_at >= self.cfg.ack_timeout_s:
            if inf.attempts >= self.cfg.ack_retries and inf.type != MsgType.HALT:
                self.stats.failed_commands += 1
                log.error("serial: %s not acknowledged after %d attempts",
                          inf.type.name, inf.attempts)
                if inf.type == MsgType.ARM:
                    self.desired_armed = False
                self._inflight = inf = None
            else:
                self.stats.retries += 1
                self._transmit(inf, now)
                return
        if inf is None:
            with self._lock:
                nxt = self._commands.popleft() if self._commands else None
            if nxt is not None:
                self._inflight = nxt
                self._transmit(nxt, now)

    def _transmit(self, cmd: _Pending, now: float) -> None:
        seq = self._send(cmd.type, cmd.payload)
        cmd.attempts += 1
        cmd.sent_at = now
        if seq is not None:
            cmd.seq = seq

    def _service_error(self, now: float) -> None:
        if now - self._last_error_tx < 1.0 / self.cfg.send_hz:
            return
        with self._lock:
            err, self._error = self._error, None
        if err is None or not self.desired_armed:
            return   # disarmed: nothing to steer; heartbeats keep the link up
        dx, dy, ts = err
        try:
            payload = error_payload(dx, dy, ts)
        except ValueError as exc:
            log.warning("serial: dropped invalid error (%s)", exc)
            return
        if self._send(MsgType.ERROR, payload) is not None:
            self._last_error_tx = now
            self.stats.errors_sent += 1
            self._error_times.append(now)
            if self.on_send:
                self.on_send(ts)

    def _run(self) -> None:
        while not self._stop.is_set():
            now = self._clock()
            if self._port is None:
                self._connect(now)
                if self._port is None:
                    self._stop.wait(0.05)
                    continue
            self._receive(now)
            if self._port is None:
                continue
            if (not self.stats.alive and not self._silence_reported
                    and now - self._connected_at > 2.0):
                self._silence_reported = True
                log.error("serial: no valid frame from the ESP32 in 2 s. %s",
                          self.silence_reason())
            if self.stats.alive and now - self._last_status > self.cfg.link_timeout_s:
                self.stats.alive = False
                if self.desired_armed:
                    log.error("serial: no STATUS for %.1f s — link considered lost, "
                              "PC drops ARM", self.cfg.link_timeout_s)
                self.desired_armed = False
            if now - self._connected_at < self.cfg.boot_delay_s:
                # opening the port resets the ESP32: let it boot before writing
                self._wake.wait(0.01)
                self._wake.clear()
                continue
            self._service_commands(now)
            if self._port is not None:
                self._service_error(now)
            if self._port is not None and now - self._last_tx >= 1.0 / self.cfg.heartbeat_hz:
                self._send(MsgType.HEARTBEAT)
            recent = [t for t in self._error_times if t >= now - 1.0]
            self.stats.send_rate = float(len(recent))
            self._wake.wait(0.002)
            self._wake.clear()
