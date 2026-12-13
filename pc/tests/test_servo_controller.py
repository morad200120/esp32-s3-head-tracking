import time

import pytest

from htracker.config import SerialConfig
from htracker.esp32_protocol import MsgType
from htracker.servo_controller import ServoController
from htracker.sim import FakeEsp


def wait_until(cond, timeout=2.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.005)
    return False


@pytest.fixture
def link():
    esp = FakeEsp()
    ports = [esp]
    cfg = SerialConfig(port="FAKE", send_hz=60, heartbeat_hz=20, ack_timeout_s=0.05,
                       link_timeout_s=0.4, reconnect_s=0.05, boot_delay_s=0.0)
    ctl = ServoController(cfg, opener=lambda _c: ports[-1])
    ctl.start()
    assert wait_until(lambda: ctl.stats.alive)
    yield ctl, esp, ports
    ctl.stop()


def test_connect_sends_disarm_first(link):
    ctl, esp, _ = link
    assert wait_until(lambda: MsgType.DISARM in esp.commands)
    assert esp.commands[0] == MsgType.DISARM


def test_arm_is_explicit_and_acked(link):
    ctl, esp, _ = link
    ctl.arm()
    assert wait_until(lambda: esp.armed)
    assert wait_until(lambda: ctl.status is not None and ctl.status.armed)
    ctl.toggle_arm()                       # derived from the ESP's real state
    assert wait_until(lambda: not esp.armed)


def test_errors_only_sent_when_armed_and_rate_limited(link):
    ctl, esp, _ = link
    for _ in range(50):
        ctl.submit_error(0.2, -0.1, 1)
    time.sleep(0.1)
    assert esp.errors == []                # disarmed: nothing to steer
    ctl.arm()
    assert wait_until(lambda: esp.armed)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 0.5:
        ctl.submit_error(0.2, -0.1, 1)
        time.sleep(0.001)
    n = len(esp.errors)
    assert 8 <= n <= 40                    # ~60 Hz cap over 0.5 s (unlimited would be ~500)
    assert esp.errors[-1][:2] == pytest.approx((0.2, -0.1), abs=1e-4)


def test_non_finite_error_never_reaches_wire(link):
    ctl, esp, _ = link
    ctl.arm()
    assert wait_until(lambda: esp.armed)
    ctl.submit_error(float("nan"), 0.0, 1)
    time.sleep(0.1)
    assert esp.errors == []


def test_halt_has_priority_and_drops_pending_arm(link):
    ctl, esp, _ = link
    esp.drop_acks = True                   # keep commands in flight
    ctl.arm()
    ctl.halt()
    esp.drop_acks = False
    assert wait_until(lambda: MsgType.HALT in esp.commands)
    assert not ctl.desired_armed
    assert wait_until(lambda: not esp.armed)


def test_unacked_command_is_retried_then_fails(link):
    ctl, esp, _ = link
    esp.drop_acks = True
    ctl.center()
    assert wait_until(lambda: ctl.stats.failed_commands == 1)
    assert esp.commands.count(MsgType.CENTER) == ctl.cfg.ack_retries


def test_arm_rejected_when_hardware_not_ok():
    esp = FakeEsp(hw_ok=False)
    ctl = ServoController(SerialConfig(port="FAKE", boot_delay_s=0.0), opener=lambda _c: esp)
    ctl.start()
    try:
        assert wait_until(lambda: ctl.stats.alive)
        ctl.arm()
        assert wait_until(lambda: ctl.stats.nacks == 1)
        assert not ctl.desired_armed and not esp.armed
    finally:
        ctl.stop()


def test_write_failures_close_and_reconnect_disarmed(link):
    ctl, esp, ports = link
    ctl.arm()
    assert wait_until(lambda: esp.armed)
    esp.fail_writes = True
    assert wait_until(lambda: not ctl.stats.connected)
    assert not ctl.desired_armed           # never resume moving on its own
    fresh = FakeEsp()
    ports.append(fresh)
    assert wait_until(lambda: ctl.stats.connected and ctl.stats.alive)
    assert wait_until(lambda: MsgType.DISARM in fresh.commands)
    assert ctl.stats.reconnects == 2


def test_submit_never_blocks_even_if_port_is_dead(link):
    ctl, esp, _ = link
    esp.fail_writes = True
    t0 = time.perf_counter()
    for _ in range(1000):
        ctl.submit_error(0.1, 0.1, 1)
    assert time.perf_counter() - t0 < 0.1


def test_esp_watchdog_disarms_when_pc_goes_silent():
    t = [0.0]
    esp = FakeEsp(clock=lambda: t[0], link_timeout_s=0.5)
    esp.write(b"")
    from htracker.esp32_protocol import Frame, encode
    esp.write(encode(Frame(1, MsgType.ARM)))
    assert esp.armed
    t[0] = 0.6
    _ = esp.in_waiting
    assert not esp.armed and esp.state.name == "LINK_LOST"


def test_link_loss_detected_when_status_stops(link):
    ctl, esp, _ = link
    ctl.arm()
    assert wait_until(lambda: esp.armed)
    esp.status_period = 10.0               # ESP stops sending STATUS
    assert wait_until(lambda: not ctl.stats.alive, timeout=2.0)
    assert not ctl.desired_armed


class SilentPort:
    """A port where nothing answers (firmware not flashed / old firmware)."""

    def __init__(self, reply: bytes = b""):
        self.reply = reply
        self.written = 0

    @property
    def in_waiting(self):
        return len(self.reply)

    def read(self, n):
        data, self.reply = self.reply[:n], self.reply[n:]
        return data

    def write(self, data):
        self.written += len(data)
        return len(data)

    def close(self):
        pass


def test_arm_refused_when_esp_silent(caplog):
    port = SilentPort()
    ctl = ServoController(SerialConfig(port="X", boot_delay_s=0.0), opener=lambda _c: port)
    ctl.start()
    try:
        assert wait_until(lambda: ctl.stats.connected)
        ctl.arm()
        assert not ctl.desired_armed
        assert "Zero bytes received" in caplog.text
    finally:
        ctl.stop()


def test_old_ascii_firmware_detected_from_diagnostic_lines():
    port = SilentPort(b"X DISARMED pan 90 tilt 90 eta 4294967 ms\r\n" * 2)
    ctl = ServoController(SerialConfig(port="X", boot_delay_s=0.0), opener=lambda _c: port)
    ctl.start()
    try:
        assert wait_until(lambda: ctl.stats.old_firmware)
        assert "OLD ASCII firmware" in ctl.silence_reason()
    finally:
        ctl.stop()
