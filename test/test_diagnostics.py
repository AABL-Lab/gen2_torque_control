"""Diagnostics: temperatures/currents read at a low rate, published, and quoted on drop-outs."""

from fake_sdk import FakeSdk
from gen2_torque_control.controller import ControllerConfig, Gen2Controller


class _Log:
    def __init__(self):
        self.lines = []

    def info(self, m):
        self.lines.append(("info", m))

    def warn(self, m):
        self.lines.append(("warn", m))

    def error(self, m):
        self.lines.append(("error", m))


def _make(**cfg):
    sdk = FakeSdk()
    fb, log = [], _Log()
    ctrl = Gen2Controller(lambda: sdk, ControllerConfig(**cfg), log,
                          lambda e: None, lambda s: None, fb.append)
    assert ctrl._connect()
    ctrl.set_torque_command([0.0] * 7)
    return ctrl, sdk, fb, log


def test_read_every_nth_tick_and_carried_in_feedback():
    ctrl, sdk, fb, _ = _make(diagnostics_every=5)
    sdk.temps = [31, 32, 33, 34, 35, 36, 37]
    for _ in range(4):
        ctrl.step()
    assert sdk.calls.count("get_sensors_info") == 0 and fb[-1].diagnostics is None
    ctrl.step()                                  # tick 5
    assert sdk.calls.count("get_sensors_info") == 1
    d = fb[-1].diagnostics
    assert d["actuator_temp_c"] == [31, 32, 33, 34, 35, 36, 37]
    assert len(d["motor_current_a"]) == 7 and "time" in d
    ctrl.step()
    assert fb[-1].diagnostics is d               # same object until the next reading


def test_failure_turns_diagnostics_off_without_disconnecting():
    ctrl, sdk, fb, log = _make(diagnostics_every=1)
    sdk.fail.add("get_sensors_info")
    for _ in range(10):
        ctrl.step()
    assert sdk.calls.count("get_sensors_info") == 1
    assert any("Diagnostics unavailable" in m for lvl, m in log.lines if lvl == "warn")
    assert ctrl._connected and fb[-1].diagnostics is None


def test_drop_message_quotes_temperatures():
    ctrl, sdk, _, log = _make(diagnostics_every=1, mode_check_every=1)
    sdk.temps = [40.0] * 7
    ctrl.step()
    assert ctrl.enable()[0]
    sdk.torque_mode = 0                          # firmware leaves torque mode
    ctrl.step()
    err = [m for lvl, m in log.lines if lvl == "error"]
    assert err and "left torque mode on its own" in err[-1]
    assert "Last actuator temps (C): [40.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0]" in err[-1]


def test_off_when_zero():
    ctrl, sdk, _, _ = _make(diagnostics_every=0)
    for _ in range(300):
        ctrl.step()
    assert "get_sensors_info" not in sdk.calls
