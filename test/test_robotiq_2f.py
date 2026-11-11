"""Robotiq 2F-85 Modbus RTU driver against a fake gripper on a fake serial
port -- no hardware. The fake decodes real request frames (checking their
CRC and layout), so these also pin the wire format."""
import pytest

from gen2_torque_control.robotiq_2f import (
    GripperError, Robotiq2F, STA_ACTIVATED, crc16_modbus,
)


def test_crc_matches_published_example():
    # Robotiq manual's activation-clear request: 09 10 03 E8 00 03 06 00 00 00 00 00 00 -> CRC 73 30
    frame = bytes.fromhex("091003E8000306000000000000")
    assert crc16_modbus(frame) == bytes.fromhex("7330")
    # ...and its status read: 09 04 07 D0 00 03 -> CRC B1 CE
    assert crc16_modbus(bytes.fromhex("090407D00003")) == bytes.fromhex("B1CE")


class FakeGripper:
    """Serial-port stand-in that behaves like a 2F-85 at slave id 9."""

    def __init__(self, activation_polls=2, slave_id=9, object_at=None):
        self.slave_id = slave_id
        # Closing past this position stops on an "object" (gOBJ 2).
        self.object_at = object_at
        self.request = bytes(6)
        self.activation_polls = activation_polls
        self._polls_since_act = None
        self.position = 0
        self.fault = 0
        self._reply = b""
        self.writes = []
        self.mute = False
        self.closed = False

    # serial.Serial API used by the driver
    def reset_input_buffer(self):
        self._reply = b""

    def write(self, data):
        self.writes.append(bytes(data))
        assert crc16_modbus(data[:-2]) == data[-2:], "bad request CRC"
        assert data[0] == self.slave_id
        if self.mute:
            return
        if data[1] == 0x10:
            assert data[2:7] == bytes.fromhex("03E8000306")
            prev_act = self.request[0] & 1
            self.request = data[7:13]
            if self.request[0] & 1 and not prev_act:
                self._polls_since_act = 0
            if not self.request[0] & 1:
                self._polls_since_act = None
            body = data[:6]
        elif data[1] == 0x04:
            assert data[2:6] == bytes.fromhex("07D00003")
            body = bytes((self.slave_id, 0x04, 6)) + self._status()
        else:
            raise AssertionError(f"unexpected function {data[1]}")
        self._reply = body + crc16_modbus(body)

    def read(self, n):
        out, self._reply = self._reply[:n], self._reply[n:]
        return out

    def close(self):
        self.closed = True

    def _status(self):
        act = self.request[0] & 1
        sta = 0
        if act and self._polls_since_act is not None:
            self._polls_since_act += 1
            sta = 3 if self._polls_since_act > self.activation_polls else 1
        gto = self.request[0] & 0x08
        obj = 3 if gto else 0
        current = 0
        if gto:
            self.position = self.request[3]
            if self.object_at is not None and self.position > self.object_at:
                self.position, obj, current = self.object_at, 2, 5
        b0 = act | gto | (sta << 4) | (obj << 6)
        return bytes((b0, 0, self.fault, self.request[3], self.position, current))


def make(fake=None):
    fake = fake or FakeGripper()
    return Robotiq2F("/dev/fake", serial_factory=lambda *a, **k: fake), fake


def test_activate_resets_then_activates_and_waits():
    g, fake = make(FakeGripper(activation_polls=3))
    status = g.activate(sleep=lambda s: None)
    assert status.ready and status.state == STA_ACTIVATED
    # rACT=0 first, then rACT=1
    assert fake.writes[0][7] == 0x00
    assert fake.writes[1][7] == 0x01


def test_activation_times_out():
    g, _ = make(FakeGripper(activation_polls=10**6))
    t = [0.0]

    def clock():
        t[0] += 1.0
        return t[0]

    with pytest.raises(GripperError, match="not complete"):
        g.activate(timeout_sec=5, sleep=lambda s: None, clock=clock)


def test_go_to_sets_gto_position_speed_force():
    g, fake = make()
    g.activate(sleep=lambda s: None)
    g.go_to(255, speed=128, force=64)
    assert fake.request == bytes((0x09, 0, 0, 255, 128, 64))
    status = g.read_status()
    assert status.position == 255
    assert status.as_dict()["object"] == "at target"


def test_out_of_range_values_rejected_before_sending():
    g, fake = make()
    with pytest.raises(ValueError):
        g.go_to(256, speed=10, force=10)
    assert fake.writes == []


def test_silent_gripper_reports_and_drops_nothing_open():
    g, fake = make()
    fake.mute = True
    with pytest.raises(GripperError, match="no/short reply"):
        g.read_status()


def test_open_failure_is_a_gripper_error():
    def boom(*a, **k):
        raise PermissionError("[Errno 13] Permission denied: '/dev/ttyUSB0'")

    g = Robotiq2F("/dev/ttyUSB0", serial_factory=boom)
    with pytest.raises(GripperError, match="Permission denied"):
        g.read_status()
    assert not g.is_open


def test_serial_exception_closes_port_for_reopen():
    g, fake = make()

    def broken_write(data):
        raise OSError("device disconnected")

    fake.write = broken_write
    with pytest.raises(GripperError, match="device disconnected"):
        g.read_status()
    assert fake.closed and not g.is_open


def test_modbus_exception_reply():
    g, fake = make()

    def write(data):
        body = bytes((9, data[1] | 0x80, 0x02))
        fake._reply = body + crc16_modbus(body)

    fake.write = write
    with pytest.raises(GripperError, match="Modbus exception 2"):
        g.read_status()


# ── GripperManager (the node's wrapper) ─────────────────────────────────────

class _Log:
    def __init__(self):
        self.lines = []

    def info(self, m):
        self.lines.append(("info", m))

    def warn(self, m):
        self.lines.append(("warn", m))

    def error(self, m):
        self.lines.append(("error", m))


def manager(fake=None):
    from gen2_torque_control.gripper import GripperManager
    g, fake = make(fake)
    published = []
    m = GripperManager(g, speed=100, force=50, poll_sec=0.01, log=_Log(),
                       on_status=published.append)
    return m, fake, published


def test_command_refused_until_activated():
    m, fake, _ = manager()
    ok, msg = m.command(close=True)
    assert not ok and "gripper_activate" in msg
    assert not any(w[1] == 0x10 for w in fake.writes), "nothing may be written"


def test_activate_then_close_and_open():
    m, fake, published = manager()
    m._activate()
    ok, msg = m.command(close=True)
    assert ok, msg
    assert fake.request == bytes((0x09, 0, 0, 255, 100, 50))
    ok, _ = m.command(close=False)
    assert ok and fake.request[3] == 0
    m._poll()
    assert published[-1]["activated"] and published[-1]["connected"]


def test_unplugged_gripper_publishes_disconnected_and_logs_once():
    m, fake, published = manager()
    fake.mute = True
    m._poll()
    m._poll()
    assert published[-1]["connected"] is False
    assert "no/short reply" in published[-1]["error"]
    warns = [line for line in m._log.lines if line[0] == "warn"]
    assert len(warns) == 1
    ok, msg = m.command(close=True)
    assert not ok and "Gripper command failed" in msg


def test_thread_starts_and_stops():
    m, fake, published = manager()
    m.start()
    ok, _ = m.request_activate()
    assert ok
    import time
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline and not (published and published[-1].get("activated")):
        time.sleep(0.01)
    m.stop()
    assert published[-1]["activated"]
    assert fake.closed


# ── Logging: every Modbus write, and each change of gOBJ ────────────────────

def _infos(m, needle):
    return [line for kind, line in m._log.lines if kind == "info" and needle in line]


def test_every_write_is_logged_and_polls_write_nothing():
    m, fake, _ = manager(FakeGripper(object_at=106))
    m._activate()
    m.command(close=True)
    writes = _infos(m, "Modbus write")
    assert len(writes) == 3  # activation reset, activation, close
    assert writes[-1] == ("Gripper Modbus write #3: rACT=1 rGTO=1 "
                          "position=255 speed=100 force=50")
    for _ in range(20):  # holding: ten seconds of 0.5 s polls
        m._poll()
    assert len(_infos(m, "Modbus write")) == 3
    assert not any(w[1] == 0x10 for w in fake.writes[-20:]), "polls must only read"


def test_object_state_logged_once_per_change():
    m, fake, published = manager(FakeGripper(object_at=106))
    m._activate()
    m.command(close=True)
    for _ in range(5):
        m._poll()
    held = _infos(m, "gOBJ 2")
    assert held == ["Gripper object state: detected while closing (gOBJ 2) "
                    "at position 106/255, current 5."]
    assert published[-1]["object_code"] == 2
    m.command(close=False)
    for _ in range(5):
        m._poll()
    assert len(_infos(m, "gOBJ 3")) == 1
    assert len(_infos(m, "gOBJ 2")) == 1


def test_object_state_logged_again_after_reconnect():
    m, fake, _ = manager(FakeGripper(object_at=106))
    m._activate()
    m.command(close=True)
    m._poll()
    fake.mute = True
    m._poll()
    fake.mute = False
    m._poll()
    assert len(_infos(m, "gOBJ 2")) == 2
