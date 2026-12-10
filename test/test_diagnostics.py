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
    drop = [m for lvl, m in log.lines if lvl == "error" and "left torque mode on its own" in m]
    assert drop
    assert "Last actuator temps (C): [40.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0]" in drop[-1]


def test_off_when_zero():
    ctrl, sdk, _, _ = _make(diagnostics_every=0)
    for _ in range(300):
        ctrl.step()
    assert "get_sensors_info" not in sdk.calls


def _zero_at_candle(ctrl, sdk):
    import time as _t
    sdk.position = [180.0] * 7
    ctrl.step()
    now = _t.perf_counter()
    ctrl._recent.clear()
    rate = ctrl._cfg.control_rate_hz       # one sample per control tick
    for k in range(int(1.2 * rate)):
        ctrl._recent.append((now - 1.2 + k / rate, [180.0] * 7, [0.0] * 7, [0.0] * 7))
    return ctrl.zero_torque_sensors()


def test_zero_records_temps_and_warns_on_drift():
    ctrl, sdk, fb, log = _make(diagnostics_every=1)
    sdk.temps = [30.0, 25.0, 28.0, 28.0, 30.0, 30.0, 30.0]
    ok, msg = _zero_at_candle(ctrl, sdk)
    assert ok and "zeroed at actuator temps (C) [30.0, 25.0" in msg
    sdk.temps[1] = 34.0                                  # +9 C: under the 10 C limit
    ctrl.step()
    assert ctrl.zero_temp_drift() is None
    assert fb[-1].diagnostics["zero_temp_c"][1] == 25.0
    sdk.temps[1] = 37.0                                  # +12 C
    ctrl.step()
    assert ctrl.zero_temp_drift()[:1] == (2,)
    warns = [m for lvl, m in log.lines if lvl == "warn" and "zeroed" in m]
    assert len(warns) == 1 and "Joint 2 is +12 C" in warns[0] and "25 -> 37" in warns[0]
    ctrl.step()                                          # throttled: no second warning
    assert len([m for lvl, m in log.lines if lvl == "warn" and "zeroed" in m]) == 1
    ok, msg = ctrl.enable()
    assert ok and "Joint 2 is +12 C" in msg
    ctrl.disable()
    ok, _ = _zero_at_candle(ctrl, sdk)                   # re-zero clears it
    assert ok and ctrl.zero_temp_drift() is None


def test_zero_without_temps_or_warning_off():
    ctrl, sdk, _, _ = _make(diagnostics_every=0)         # no diagnostics read
    ok, msg = _zero_at_candle(ctrl, sdk)
    assert ok and "temperatures unknown" in msg and ctrl.zero_temp_drift() is None
    ctrl, sdk, _, _ = _make(diagnostics_every=1, zero_temp_warn_c=0.0)
    _zero_at_candle(ctrl, sdk)
    sdk.temps = [60.0] * 7
    ctrl.step()
    assert ctrl.zero_temp_drift() is None


def test_drop_message_logs_joint_angles_and_followup(monkeypatch):
    import time as _t
    import gen2_torque_control.controller as c
    monkeypatch.setattr(c, "DROP_FOLLOWUP_SEC", 0.1)
    ctrl, sdk, _, log = _make(mode_check_every=1, auto_reenable_per_min=0)
    sdk.position = [156.0, 153.0, 260.0, 229.0, 337.0, 164.0, 299.0]
    assert ctrl.enable()[0]
    ctrl.step()                                  # still in torque mode
    sdk.position = [156.0, 152.0, 260.0, 229.0, 337.0, 164.0, 299.0]
    sdk.torque_mode = 0
    ctrl.step()                                  # drop-out detected
    drop = [m for lvl, m in log.lines if "left torque mode" in m][-1]
    assert "Joint angles (deg): [156.0, 152.0," in drop
    assert "still in torque mode" in drop and "[156.0, 153.0," in drop
    sdk.position = [156.0, 147.0, 260.0, 229.0, 337.0, 164.0, 299.0]   # sags on
    ctrl.step()
    _t.sleep(0.3)
    follow = [m for lvl, m in log.lines if lvl == "warn" and "after the drop-out: joint angles" in m]
    assert follow and "joint 2 6.0 deg" in follow[-1] and "[156.0, 147.0," in follow[-1]
