"""Gen2Controller state machine / safety tests against a fake SDK (no ROS, no arm)."""

import inspect
import time

import pytest

from fake_sdk import FakeSdk
from gen2_torque_control.controller import (
    ControllerConfig, Gen2Controller, Mode, kinova_velocity_to_deg_s,
    nearest_equivalent_deg, wrap_deg,
)


class ListLog:
    """Records log lines. Like rclpy's logger, raises if one call site logs at
    different severities (rclpy: 'Logger severity cannot be changed between
    calls.' -- it crashed the node on 2026-11-24)."""

    def __init__(self):
        self.lines = []
        self._site_level = {}

    def _log(self, level, m):
        caller = inspect.stack()[2]
        site = (caller.filename, caller.lineno)
        if self._site_level.setdefault(site, level) != level:
            raise ValueError("Logger severity cannot be changed between calls.")
        self.lines.append((level, m))

    def info(self, m): self._log("info", m)
    def warn(self, m): self._log("warn", m)
    def error(self, m): self._log("error", m)


def make(**cfg):
    sdk = FakeSdk()
    status, moves, feedback = [], [], []
    ctrl = Gen2Controller(
        sdk_factory=lambda: sdk,
        config=ControllerConfig(**cfg),
        log=ListLog(),
        on_status=status.append,
        on_move_status=moves.append,
        on_feedback=feedback.append,
    )
    assert ctrl._connect()
    ctrl.set_torque_command([0.0] * 7)   # a live command stream, as enable() requires
    return ctrl, sdk, status, moves, feedback


def test_enable_refused_without_command_stream():
    sdk = FakeSdk()
    ctrl = Gen2Controller(lambda: sdk, ControllerConfig(cmd_timeout_sec=0.05), ListLog(),
                          lambda e: None, lambda s: None, lambda f: None)
    assert ctrl._connect()
    ok, msg = ctrl.enable()
    assert not ok and "No torque commands arriving" in msg and "yet" in msg
    assert "switch_trajectory_torque(True)" not in sdk.calls
    ctrl.set_torque_command([0.0] * 7)
    time.sleep(0.08)                      # stream went stale
    ok, msg = ctrl.enable()
    assert not ok and "for 0." in msg
    ctrl.set_torque_command([0.0] * 7)
    assert ctrl.enable()[0]


def test_enable_sequence_order():
    ctrl, sdk, status, _, _ = make()
    ok, msg = ctrl.enable()
    assert ok, msg
    assert ctrl.enabled and status[-1] is True
    seq = sdk.calls
    # configuration before the switch, zero frames before the switch,
    # firmware-side inactivity fallback to position mode
    switch = seq.index("switch_trajectory_torque(True)")
    for name in ("set_torque_safety_factor", "set_gravity_payload"):
        assert seq.index(name) < switch
    assert "send_angular_torque_command" in seq[:switch]
    assert "get_trajectory_torque_mode" in seq[switch:]
    # Defaults match kinova-ros: neither of these is ever called...
    assert "set_torque_control_type" not in seq
    assert not any(c.startswith("set_torque_inactivity_type") for c in seq)
    # ...and gravity_type="unchanged" never overwrites the robot's stored model
    assert "set_gravity_type" not in seq
    assert "set_gravity_optimal_z_param" not in seq


def test_enable_calls_optional_setup_when_configured():
    ctrl, sdk, _, _, _ = make(torque_control_type="direct", torque_inactivity_type=0)
    assert ctrl.enable()[0]
    switch = sdk.calls.index("switch_trajectory_torque(True)")
    assert sdk.calls.index("set_torque_control_type") < switch
    assert sdk.calls.index("set_torque_inactivity_type(0)") < switch


def test_robot_protection_only_set_when_configured():
    ctrl, sdk, _, _, _ = make()
    assert ctrl.enable()[0]
    assert not any(c.startswith("set_torque_robot_protection") for c in sdk.calls)
    ctrl, sdk, _, _, _ = make(torque_robot_protection=1)
    assert ctrl.enable()[0]
    assert "set_torque_robot_protection(1)" in sdk.calls


def test_enable_waits_for_slow_torque_mode_report():
    ctrl, sdk, _, _, _ = make(torque_mode_confirm_sec=1.0)
    original = sdk.get_trajectory_torque_mode
    polls = {"n": 0}

    def slow_mode():
        polls["n"] += 1
        mode = original()
        return mode if polls["n"] > 5 else 0  # reports torque mode on the 6th poll
    sdk.get_trajectory_torque_mode = slow_mode
    ok, msg = ctrl.enable()
    assert ok and ctrl.enabled, msg


def test_enable_fails_if_arm_never_reports_torque_mode():
    ctrl, sdk, status, _, _ = make(torque_mode_confirm_sec=0.05)
    sdk.refuse_torque_mode = True
    ok, msg = ctrl.enable()
    assert not ok and not ctrl.enabled
    assert sdk.calls[-1] == "switch_trajectory_torque(False)"
    assert status[-1] is False
    assert "values seen: 0 @" in msg


def test_rejects_bad_inactivity_type():
    with pytest.raises(ValueError):
        ControllerConfig(torque_inactivity_type=2).validate()


def test_torques_clamped_per_joint():
    ctrl, sdk, _, _, _ = make()
    ctrl.enable()
    ctrl.set_torque_command([100, -100, 1, 2, 30, -30, 5])
    ctrl.step()
    assert sdk.last_torque_cmd == [40, -80, 1, 2, 20, -20, 5]


def test_no_torque_sent_while_disabled():
    ctrl, sdk, _, _, feedback = make()
    ctrl.set_torque_command([1.0] * 7)
    ctrl.step()
    assert "send_angular_torque_command" not in sdk.calls
    assert feedback and feedback[-1].enabled is False


def test_watchdog_disables_on_stale_commands():
    ctrl, sdk, status, _, _ = make(cmd_timeout_sec=0.05)
    ctrl.enable()
    ctrl.set_torque_command([0.0] * 7)
    ctrl.step()
    assert ctrl.enabled
    time.sleep(0.08)
    ctrl.step()
    assert not ctrl.enabled
    assert status[-1] is False
    assert sdk.torque_mode == 0


def test_drop_out_message_reports_mode_value_and_timing():
    ctrl, sdk, _, _, _ = make(mode_check_every=1)
    assert ctrl.enable()[0]
    ctrl.set_torque_command([0.0] * 7)
    sdk.torque_mode = 0
    ctrl.step()
    errors = [m for lvl, m in ctrl._log.lines if lvl == "error"]
    assert any("GetTrajectoryTorqueMode = 0" in m and "after enable" in m for m in errors)


def test_firmware_leaving_torque_mode_is_reported():
    ctrl, sdk, status, _, _ = make(mode_check_every=1)
    ctrl.enable()
    ctrl.set_torque_command([0.0] * 7)
    sdk.torque_mode = 0  # e.g. the safety-factor velocity threshold tripped
    ctrl.step()
    assert not ctrl.enabled
    assert status[-1] is False


def test_sdk_errors_debounced_then_disconnect():
    ctrl, sdk, status, _, _ = make(sdk_error_disconnect_count=3)
    ctrl.enable()
    ctrl.set_torque_command([0.0] * 7)
    sdk.fail.add("get_angular_position")
    ctrl.step()
    ctrl.step()
    assert ctrl.connected and ctrl.enabled
    ctrl.set_torque_command([0.0] * 7)
    ctrl.step()
    assert not ctrl.connected and not ctrl.enabled
    assert status[-1] is False


def test_single_sdk_error_recovers():
    ctrl, sdk, _, _, _ = make(sdk_error_disconnect_count=3)
    sdk.fail.add("get_angular_force")
    ctrl.step()
    sdk.fail.clear()
    ctrl.step()
    assert ctrl._consecutive_sdk_errors == 0 and ctrl.connected


def test_disable_during_enable_wins():
    ctrl, sdk, _, _, _ = make()
    original = ctrl._enter_torque_mode

    def enter_then_disable():
        result = original()
        ctrl.disable()  # lands while the mode is still ENABLING
        return result
    ctrl._enter_torque_mode = enter_then_disable
    ok, _ = ctrl.enable()
    assert not ok and not ctrl.enabled
    assert sdk.torque_mode == 0


def test_move_rejected_while_enabled():
    ctrl, _, _, _, _ = make()
    ctrl.step()
    ctrl.enable()
    ok, _ = ctrl.request_move([3.14] * 7)
    assert not ok


def test_enable_rejected_while_moving():
    ctrl, _, _, _, _ = make()
    ctrl.step()
    ctrl._mode = Mode.MOVING
    ok, _ = ctrl.enable()
    assert not ok


def test_move_unwraps_continuous_joints_and_succeeds():
    ctrl, sdk, _, moves, _ = make()
    sdk.position = [370.0, 180, 180, 180, 180, 180, 180]  # joint_1 one turn up
    ctrl.step()
    import math
    ok, _ = ctrl.request_move([math.radians(15.0)] + [math.pi] * 6)
    assert ok
    for _ in range(50):
        if hasattr(sdk, "move_target"):
            break
        time.sleep(0.01)
    # 15 deg target lands on the 375 deg equivalent, not a full unwind to 15
    assert sdk.move_target[0] == pytest.approx(375.0)
    sdk.position = list(sdk.move_target)
    ctrl.step()
    for _ in range(50):
        if moves and moves[-1] != "MOVING":
            break
        time.sleep(0.02)
    assert moves[-1] == "SUCCEEDED"
    assert ctrl._mode is Mode.IDLE


def settled_history(ctrl, pos, effort=None, vel=None, seconds=1.2):
    """Backfill the settle window as if the arm had sat at `pos` for `seconds`."""
    now = time.perf_counter()
    ctrl._recent.clear()
    rate = ctrl._cfg.control_rate_hz       # one sample per control tick
    for k in range(int(seconds * rate)):
        ctrl._recent.append((now - seconds + k / rate, list(pos),
                             list(vel or [0.0] * 7), list(effort or [0.0] * 7)))


def test_zero_torque_requires_candle_pose():
    ctrl, sdk, _, _, _ = make()
    sdk.position = [180.0] * 5 + [100.0, 180.0]
    ctrl.step()
    settled_history(ctrl, sdk.position)
    ok, msg = ctrl.zero_torque_sensors()
    assert not ok and "[6]" in msg
    # joint 7 (vertical axis at candle) may be anywhere
    sdk.position = [180.0, 182.0, 179.0, -180.0, 540.0, 180.0, 37.0]
    ctrl.step()
    settled_history(ctrl, sdk.position)
    ok, _ = ctrl.zero_torque_sensors()
    assert ok
    assert [c for c in sdk.calls if c.startswith("set_torque_zero")] == [
        f"set_torque_zero({a})" for a in (16, 17, 18, 19, 20, 21, 25)]


def test_zero_torque_refused_until_settled():
    ctrl, sdk, _, _, _ = make()
    candle = [180.0] * 7
    sdk.position = candle
    ctrl.step()
    ok, msg = ctrl.zero_torque_sensors()           # only one tick of history
    assert not ok and "hasn't settled" in msg
    # still ringing: joint 2 torque swings 0.6 N*m within the last second
    settled_history(ctrl, candle)
    ctrl._recent[-10] = (ctrl._recent[-10][0], candle, [0.0] * 7, [0, 0.6, 0, 0, 0, 0, 0])
    ok, msg = ctrl.zero_torque_sensors()
    assert not ok and "torque still varying" in msg and "[2]" in msg
    # still moving
    settled_history(ctrl, candle, vel=[0, 0, 0, 0.5, 0, 0, 0])
    ok, msg = ctrl.zero_torque_sensors()
    assert not ok and "still moving" in msg and "[4]" in msg
    # quiet for > 1 s -> zeroes
    settled_history(ctrl, candle, effort=[0.02] * 7, vel=[0.02] * 7)
    assert ctrl.zero_torque_sensors()[0]


def test_gravity_optimal_requires_params():
    with pytest.raises(ValueError):
        ControllerConfig(gravity_type="optimal").validate()


def test_helpers():
    assert wrap_deg(190.0) == pytest.approx(-170.0)
    assert wrap_deg(-180.0) == pytest.approx(180.0)
    assert nearest_equivalent_deg(10.0, 355.0) == pytest.approx(370.0)
    assert kinova_velocity_to_deg_s(350.0) == pytest.approx(-10.0)
    assert kinova_velocity_to_deg_s(10.0) == pytest.approx(10.0)
    # opt-in kinova-ros-style doubling still unwraps first
    assert kinova_velocity_to_deg_s(350.0, scale=2.0) == pytest.approx(-20.0)


def test_connect_queries_arm_like_kinova_ros():
    ctrl, sdk, _, _, _ = make()
    seq = sdk.calls
    order = ["get_api_version", "init_api", "get_devices", "set_active_device",
             "get_general_informations", "get_client_model", "get_quick_status",
             "start_control_api"]
    assert [c for c in seq if c in order][:len(order)] == order


def test_wrong_robot_type_is_reported():
    sdk = FakeSdk()
    sdk.robot_type = 7  # SPHERICAL_6DOF_SERVICE
    log = ListLog()
    ctrl = Gen2Controller(lambda: sdk, ControllerConfig(), log,
                          lambda e: None, lambda s: None, lambda f: None)
    assert ctrl._connect()
    assert any("SPHERICAL_6DOF_SERVICE" in m for lvl, m in log.lines if lvl == "error")


def test_silent_joint_blocks_enable_and_recovers():
    ctrl, sdk, _, _, _ = make()
    sdk.position = [180.0] * 6 + [0.0]  # joint 7: exactly 0 pos/vel/effort
    for _ in range(20):
        ctrl.step()
    ok, msg = ctrl.enable()
    assert not ok and "[7]" in msg
    sdk.position = [180.0] * 6 + [0.5]
    ctrl.step()
    assert ctrl.enable()[0]


def test_joint_going_silent_while_enabled_disables():
    ctrl, sdk, status, _, _ = make()
    assert ctrl.enable()[0]
    sdk.position = [180.0] * 6 + [0.0]
    for _ in range(20):
        ctrl.set_torque_command([0.0] * 7)
        ctrl.step()
    assert not ctrl.enabled and status[-1] is False


def test_enable_refused_on_sensor_vs_gravity_mismatch():
    ctrl, sdk, status, _, _ = make()
    sdk.gravity = [0.0, 5.0, 1.0, -3.0, 0.0, 0.0, 0.0]
    sdk.force = [0.1, 5.3, 1.2, -0.8, 0.0, 0.0, 0.0]     # joint 4 off by +2.2 N*m
    ok, msg = ctrl.enable()
    assert not ok and not ctrl.enabled
    assert "joint 4 +2.20 N*m" in msg and "joint 2" not in msg
    assert "330 deg" in msg                                 # joint 4 ripple hint
    assert "switch_trajectory_torque(True)" not in sdk.calls
    assert "set_gravity_payload" in sdk.calls               # read after the payload is set
    sdk.force[3] = -1.5                                     # 1.5 N*m: under the limit
    ok, msg = ctrl.enable()
    assert ok, msg
    assert "largest 1.50 N*m on joint 4" in msg


def test_enable_mismatch_check_off_and_ignored_joints():
    ctrl, sdk, _, _, _ = make(enable_mismatch_limit_nm=0.0)
    sdk.force = [0.0, 0.0, 0.0, 9.0, 0.0, 0.0, 0.0]
    assert ctrl.enable()[0]
    ctrl, sdk, _, _, _ = make(ignore_silent_joints=[6])
    sdk.force = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 9.0]
    assert ctrl.enable()[0]
    sdk.force = [0.0, 0.0, -2.5, 0.0, 0.0, 0.0, 0.0]
    ctrl.disable()
    ok, msg = ctrl.enable()
    assert not ok and "joint 3 -2.50" in msg and "330 deg" not in msg
    with pytest.raises(ValueError):
        ControllerConfig(enable_mismatch_limit_nm=-1.0).validate()


def _firmware_drop(ctrl, sdk, held_sec=5.0):
    """Torque on for held_sec, then the firmware leaves torque mode by itself."""
    ctrl._enabled_at = time.perf_counter() - held_sec
    sdk.torque_mode = 0
    ctrl.set_torque_command([0.0] * 7)
    ctrl.step()
    settled_history(ctrl, sdk.position)          # the arm comes to rest where it dropped


def _wait(pred, timeout=1.0):
    end = time.time() + timeout
    while time.time() < end and not pred():
        time.sleep(0.01)
    return pred()


def test_auto_reenable_after_firmware_drop_rate_limited():
    ctrl, sdk, status, _, _ = make(mode_check_every=1, auto_reenable_delay_sec=0.0)
    assert ctrl.enable()[0]
    for k in (1, 2):
        _firmware_drop(ctrl, sdk)
        assert _wait(lambda: ctrl.enabled), f"drop {k} not re-enabled"
        assert any(f"({k} of 2 allowed per minute)" in m for _, m in ctrl._log.lines)
    _firmware_drop(ctrl, sdk)                     # third within the minute
    time.sleep(0.1)
    assert not ctrl.enabled and status[-1] is False
    assert any("already re-enabled 2 time(s)" in m for _, m in ctrl._log.lines)
    ctrl._auto_reenables[0] -= 61.0               # oldest one ages out of the window
    assert ctrl.enable()[0]
    _firmware_drop(ctrl, sdk)
    assert _wait(lambda: ctrl.enabled)


def test_auto_reenable_skips_immediate_rejection_and_watchdog():
    ctrl, sdk, _, _, _ = make(mode_check_every=1, auto_reenable_delay_sec=0.0)
    assert ctrl.enable()[0]
    _firmware_drop(ctrl, sdk, held_sec=0.1)       # firmware rejecting the pose
    time.sleep(0.1)
    assert not ctrl.enabled
    assert any("rejecting this pose" in m for _, m in ctrl._log.lines)
    ctrl2, sdk2, _, _, _ = make(cmd_timeout_sec=0.05, auto_reenable_delay_sec=0.0)
    assert ctrl2.enable()[0]
    ctrl2._last_cmd_time = time.perf_counter() - 1.0   # command stream died
    ctrl2.step()
    time.sleep(0.1)
    assert not ctrl2.enabled
    assert not any("automatically" in m for _, m in ctrl2._log.lines)


def test_auto_reenable_cancelled_by_disable_or_off():
    ctrl, sdk, _, _, _ = make(mode_check_every=1, auto_reenable_delay_sec=0.2)
    assert ctrl.enable()[0]
    _firmware_drop(ctrl, sdk)
    ctrl.disable()                                # user disables during the delay
    time.sleep(0.35)
    assert not ctrl.enabled
    ctrl, sdk, _, _, _ = make(mode_check_every=1, auto_reenable_per_min=0)
    assert ctrl.enable()[0]
    _firmware_drop(ctrl, sdk)
    time.sleep(0.1)
    assert not ctrl.enabled
    with pytest.raises(ValueError):
        ControllerConfig(auto_reenable_per_min=-1).validate()


def test_auto_reenable_refused_after_large_move(monkeypatch):
    ctrl, sdk, _, _, _ = make(mode_check_every=1, auto_reenable_delay_sec=0.0)
    assert ctrl.enable()[0]
    ctrl._enabled_at = time.perf_counter() - 5.0
    sdk.torque_mode = 0
    ctrl.step()                                   # drop at the current pose
    sagged = list(sdk.position)
    sagged[1] -= 6.0                              # joint 2 fell 6 deg
    settled_history(ctrl, sagged)
    time.sleep(0.2)
    assert not ctrl.enabled
    assert any("joint 2 moved 6.0 deg" in m for _, m in ctrl._log.lines)


def test_auto_reenable_waits_for_rest_then_gives_up(monkeypatch):
    import gen2_torque_control.controller as c
    monkeypatch.setattr(c, "AUTO_REENABLE_SETTLE_TIMEOUT_SEC", 0.3)
    ctrl, sdk, _, _, _ = make(mode_check_every=1, auto_reenable_delay_sec=0.0)
    assert ctrl.enable()[0]
    ctrl._enabled_at = time.perf_counter() - 5.0
    sdk.torque_mode = 0
    ctrl.step()
    settled_history(ctrl, sdk.position, vel=[0, 2.0, 0, 0, 0, 0, 0])   # still swinging
    time.sleep(0.5)
    assert not ctrl.enabled
    assert any("didn't come to rest" in m for _, m in ctrl._log.lines)
