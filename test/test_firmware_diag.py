"""Firmware error-log / status logging (firmware_diag.py + controller), fake SDK, no ROS."""

from fake_sdk import FakeSdk
from gen2_torque_control.controller import ControllerConfig, Gen2Controller, Mode
from gen2_torque_control.firmware_diag import FirmwareMonitor, describe_error
from gen2_torque_control.kinova_sdk import SystemError


class ListLog:
    def __init__(self):
        self.lines = []

    def info(self, m): self.lines.append(("info", m))
    def warn(self, m): self.lines.append(("warn", m))
    def error(self, m): self.lines.append(("error", m))

    def text(self, level=None):
        return "\n".join(m for lv, m in self.lines if level in (None, lv))


def make(**cfg):
    sdk = FakeSdk()
    log = ListLog()
    ctrl = Gen2Controller(lambda: sdk, ControllerConfig(**cfg), log,
                          lambda e: None, lambda s: None, lambda f: None)
    return ctrl, sdk, log


def test_describe_error_names_type_and_data():
    err = SystemError()
    err.ErrorType = 5
    err.DataCount = 3
    for i, d in enumerate((7, 81, 2)):
        err.Data[i] = d
    text = describe_error(12, err)
    assert text.startswith("#12 Actuator_Temperature") and "[7, 81, 2]" in text


def test_connect_reports_existing_log_without_flagging_it_new():
    ctrl, sdk, log = make()
    sdk.error_log = [(9, [1]), (14, [3, 4])]
    assert ctrl._connect()
    info = log.text("info")
    assert "Firmware error log holds 2 entries" in info
    ctrl.step()
    for _ in range(100):
        ctrl.step()
    assert "Firmware error log:" not in log.text("warn")      # nothing new


def test_new_error_logged_once_when_flagged():
    ctrl, sdk, log = make(firmware_check_every=10)
    assert ctrl._connect()
    for _ in range(10):
        ctrl.step()
    sdk.error_log.append((5, [4, 82]))                          # actuator over-temperature
    for _ in range(30):
        ctrl.step()
    warns = [m for lv, m in log.lines if lv == "warn" and "Firmware error log:" in m]
    assert len(warns) == 1 and "Actuator_Temperature" in warns[0] and "[4, 82]" in warns[0]


def test_status_flag_change_logged():
    ctrl, sdk, log = make(firmware_check_every=10)
    assert ctrl._connect()
    for _ in range(10):
        ctrl.step()
    sdk.status_fields = {"CurrentLimitationStatus": 1}
    for _ in range(10):
        ctrl.step()
    assert "CurrentLimitationStatus 0->1" in log.text("info")


def test_torque_drop_logs_firmware_snapshot_before_position_mode():
    ctrl, sdk, log = make(firmware_check_every=0)
    assert ctrl._connect()
    ctrl.set_torque_command([0.0] * 7)
    ctrl.step()
    assert ctrl.enable()[0]
    sdk.error_log.append((14, [2]))                             # actuator over-current
    sdk.status_fields = {"TorqueSensorsStatus": 0}
    sdk.torque_mode = 0                                         # firmware drops out
    calls_before = len(sdk.calls)
    for _ in range(10):
        ctrl.set_torque_command([0.0] * 7)
        ctrl.step()
    assert ctrl._mode is Mode.IDLE
    err = log.text("error")
    assert "Firmware state when it left torque mode" in err
    assert "supply 24.0 V" in err and "1 new" in err
    calls = sdk.calls[calls_before:]
    # snapshot taken before switching back to position mode
    assert calls.index("get_sensors_info") < calls.index("switch_trajectory_torque(False)")


def test_monitor_survives_sdk_failures():
    sdk = FakeSdk()
    sdk.fail = {"get_system_error_count", "get_quick_status", "get_sensors_info"}
    mon = FirmwareMonitor()
    assert any("unreadable" in line for line in mon.baseline(sdk))
    errors, changes = mon.poll(sdk)
    assert "unreadable" in errors[0] and "unreadable" in changes[0]
    assert all("unreadable" in line for line in mon.snapshot(sdk))


def test_connect_summarizes_whole_log_by_type():
    ctrl, sdk, log = make(firmware_full_log=True)
    sdk.error_log = [(17, [1])] * 4 + [(9, [7])]                # mostly END markers
    assert ctrl._connect()
    info = log.text("info")
    assert "by type: errorLogger_END 4, voltage 1" in info
    assert "#4 voltage" in info and "#0 errorLogger_END" not in info


def test_drop_followup_finds_overwritten_entry_in_full_log(monkeypatch):
    import time
    import gen2_torque_control.controller as c
    monkeypatch.setattr(c, "DROP_FOLLOWUP_SEC", 0.05)
    ctrl, sdk, log = make(firmware_check_every=0, mode_check_every=1, auto_reenable_per_min=0,
                          firmware_full_log=True)
    sdk.error_log = [(17, [1]), (17, [2]), (17, [3])]           # full: count stays 3
    assert ctrl._connect()
    ctrl.set_torque_command([0.0] * 7)
    ctrl.step()
    assert ctrl.enable()[0]
    sdk.error_log[1] = (14, [2, 5])                             # overwritten in place
    sdk.torque_mode = 0
    ctrl.set_torque_command([0.0] * 7)
    ctrl.step()
    time.sleep(0.3)
    warn = log.text("warn")
    assert "Firmware error log after the drop-out" in warn
    assert "1 entry changed of 3" in warn and "#1 current_Actuators" in warn


def test_no_firmware_poll_while_in_torque_mode():
    ctrl, sdk, log = make(firmware_check_every=10)
    assert ctrl._connect()
    ctrl.set_torque_command([0.0] * 7)
    ctrl.step()
    assert ctrl.enable()[0]
    before = len(sdk.calls)
    for _ in range(30):
        ctrl.set_torque_command([0.0] * 7)
        ctrl.step()
    polled = [c for c in sdk.calls[before:]
              if c in ("get_system_error_count", "get_quick_status")]
    assert polled == []
    ctrl.disable()
    before = len(sdk.calls)
    for _ in range(30):
        ctrl.step()
    assert "get_system_error_count" in sdk.calls[before:]      # polls again when off


def test_full_log_off_by_default(monkeypatch):
    import time
    import gen2_torque_control.controller as c
    monkeypatch.setattr(c, "DROP_FOLLOWUP_SEC", 0.05)
    ctrl, sdk, log = make(firmware_check_every=0, mode_check_every=1, auto_reenable_per_min=0)
    sdk.error_log = [(17, [1])] * 3
    assert ctrl._connect()
    assert not any(c.startswith("get_system_error(") for c in sdk.calls)
    assert "by type" not in log.text("info")
    ctrl.set_torque_command([0.0] * 7)
    ctrl.step()
    assert ctrl.enable()[0]
    sdk.torque_mode = 0
    ctrl.set_torque_command([0.0] * 7)
    ctrl.step()
    time.sleep(0.2)
    assert "Firmware error log after the drop-out" not in log.text("warn")
    assert not any(c.startswith("get_system_error(") for c in sdk.calls)
