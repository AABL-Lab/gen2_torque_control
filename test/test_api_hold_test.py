"""api_hold_test.py: decision logic and the hold loop on the fake SDK (no ROS, no arm)."""

import importlib.util
import os
import sys

import pytest

from fake_sdk import FakeSdk

spec = importlib.util.spec_from_file_location(
    "api_hold_test", os.path.join(os.path.dirname(__file__), "..", "tools", "api_hold_test.py"))
aht = importlib.util.module_from_spec(spec)
sys.modules["api_hold_test"] = aht          # dataclasses look their module up here
spec.loader.exec_module(aht)

POSE = [156.0, 152.7, 259.7, 228.7, 337.0, 163.7, 298.5]
STILL = [0.0] * 7


def _enabled(mon, t=0.0):
    mon.on_joints(POSE, STILL, t)
    assert mon.tick(t) == "enable"
    assert mon.on_enable_result(True, t) is None
    assert mon.state == "enabled"


# ── HoldMonitor ───────────────────────────────────────────────────────────────

def test_waits_for_still_arm_before_first_enable():
    mon = aht.HoldMonitor(60)
    assert mon.tick(0.0) is None                     # no joints yet
    mon.on_joints(POSE, [0, 3.0, 0, 0, 0, 0, 0], 0.0)
    assert mon.tick(0.0) is None                     # moving
    mon.on_joints(POSE, STILL, 0.1)
    assert mon.tick(0.1) == "enable"


def test_running_drop_counted_and_reenabled_after_settle():
    mon = aht.HoldMonitor(600, settle_sec=2.0)
    _enabled(mon)
    assert mon.on_mode(1, 10.0) is None
    ev = mon.on_mode(0, 42.0)
    assert ev.kind == aht.DROP and ev.t_enabled_sec == 42.0
    assert mon.torque_on_sec == 42.0
    mon.on_joints(POSE, STILL, 42.1)
    assert mon.tick(43.0) is None                    # still settling
    assert mon.tick(44.2) == "enable"
    mon.on_enable_result(True, 44.3)
    s = mon.summary()
    assert s["drops"] == 1 and s["drops_per_min"] == pytest.approx(60 / 42, abs=0.01)


def test_drop_right_after_enable_is_a_rejection_not_a_drop():
    mon = aht.HoldMonitor(600)
    _enabled(mon)
    ev = mon.on_mode(0, 0.3)
    assert ev.kind == aht.REJECT
    assert mon.summary()["drops"] == 0 and mon.summary()["rejected"] == 1


def test_stops_after_rejections_in_a_row():
    mon = aht.HoldMonitor(600, max_rejects=3, settle_sec=0.0)
    t = 0.0
    mon.on_joints(POSE, STILL, t)
    for i in range(3):
        assert mon.tick(t) == "enable"
        mon.on_enable_result(True, t)
        mon.on_mode(0, t + 0.2)
        t += 1.0
    assert mon.tick(t) == "stop"
    assert "rejecting" in mon.stop_reason and mon.state == "done"


def test_a_running_drop_resets_the_rejection_count():
    mon = aht.HoldMonitor(600, max_rejects=2, settle_sec=0.0)
    mon.on_joints(POSE, STILL, 0.0)
    mon.tick(0.0)
    mon.on_enable_result(False, 0.0)                 # never switched
    assert mon.rejects_in_a_row == 1
    assert mon.tick(1.0) == "enable"
    mon.on_enable_result(True, 1.0)
    mon.on_mode(0, 30.0)                             # a real drop
    assert mon.rejects_in_a_row == 0
    assert mon.tick(31.0) == "enable"


def test_fast_joint_disables_and_counts_the_stretch():
    mon = aht.HoldMonitor(600, max_vel_deg_s=20.0)
    _enabled(mon)
    mon.on_joints(POSE, [0, 25.0, 0, 0, 0, 0, 0], 5.0)
    assert mon.tick(5.0) == "disable"
    assert mon.torque_on_sec == 5.0 and mon.summary()["drops"] == 0
    mon.on_disabled()
    assert mon.state == "done"


def test_stray_while_enabled_disables():
    mon = aht.HoldMonitor(600, stray_deg=15.0)
    _enabled(mon)
    moved = list(POSE)
    moved[1] += 16.0
    mon.on_joints(moved, STILL, 3.0)
    assert mon.tick(3.0) == "disable"
    assert "strayed" in mon.stop_reason


def test_no_reenable_if_arm_sagged_past_tolerance():
    mon = aht.HoldMonitor(600, pose_tol_deg=2.0)
    _enabled(mon)
    mon.on_mode(0, 20.0)
    sagged = list(POSE)
    sagged[1] -= 3.0
    mon.on_joints(sagged, STILL, 20.5)
    assert mon.tick(25.0) == "stop"
    assert "not re-enabling" in mon.stop_reason


def test_duration_reached_disables():
    mon = aht.HoldMonitor(60)
    _enabled(mon)
    mon.on_mode(0, 40.0)
    mon.on_joints(POSE, STILL, 40.0)
    assert mon.tick(43.0) == "enable"
    mon.on_enable_result(True, 43.0)
    assert mon.tick(62.0) is None                    # 40 + 19 s
    assert mon.tick(63.5) == "disable"
    assert mon.torque_on_sec == pytest.approx(60.5)


def test_max_reenables():
    mon = aht.HoldMonitor(600, max_reenables=1, settle_sec=0.0)
    _enabled(mon)
    mon.on_mode(0, 10.0)
    assert mon.tick(10.0) == "enable"                # re-enable 1
    mon.on_enable_result(True, 10.0)
    mon.on_mode(0, 20.0)
    assert mon.tick(20.0) == "stop"
    assert "re-enables" in mon.stop_reason


# ── run_hold on the fake SDK ──────────────────────────────────────────────────

class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.t += s


class DroppingSdk(FakeSdk):
    """Leaves torque mode on its own at the given clock times."""

    def __init__(self, clock, drop_at):
        super().__init__()
        self.position = list(POSE)
        self.clock = clock
        self.drop_at = sorted(drop_at)
        self.torque_cmds_while_enabled = 0
        self.torque_cmds_while_disabled = 0

    def get_trajectory_torque_mode(self):
        if self.torque_mode == 1 and self.drop_at and self.clock() >= self.drop_at[0]:
            self.drop_at.pop(0)
            self.torque_mode = 0
        return super().get_trajectory_torque_mode()

    def send_angular_torque_command(self, t):
        super().send_angular_torque_command(t)
        if self.torque_mode == 1:
            self.torque_cmds_while_enabled += 1
        else:
            self.torque_cmds_while_disabled += 1


def _run(stream, drop_at, duration=60.0, extras=frozenset()):
    clock = Clock()
    sdk = DroppingSdk(clock, drop_at)
    mon = aht.HoldMonitor(duration, settle_sec=2.0)
    out = []
    aht.run_hold(sdk, mon, stream, sleep=clock.sleep, clock=clock, say=out.append,
                 extras=extras)
    return sdk, mon, out


@pytest.mark.parametrize("stream", aht.STREAMS)
def test_hold_counts_drops_and_ends_in_position_mode(stream):
    sdk, mon, out = _run(stream, drop_at=[10.0, 30.0])
    s = mon.summary()
    assert s["drops"] == 2
    assert s["torque_on_sec"] == pytest.approx(60.0, abs=0.2)
    assert "60 s of torque-on time reached" in s["stop_reason"]
    assert sdk.torque_mode == 0
    assert sdk.calls[-1] == "switch_trajectory_torque(False)"
    # Each drop gets the firmware's view, taken before the switch to position mode.
    assert all(e.firmware and e.firmware[0].startswith("status") for e in mon.events)
    assert any("FIRMWARE after" in line for line in out)


def test_none_stream_sends_no_torque_commands():
    sdk, mon, _ = _run("none", drop_at=[10.0])
    assert "send_angular_torque_command" not in sdk.calls
    assert mon.summary()["drops"] == 1


def test_zero_stream_sends_at_100hz_only_around_torque_mode():
    sdk, mon, _ = _run("zero", drop_at=[])
    # About 100 per second of torque-on time, plus the switch's 10 priming frames.
    assert sdk.torque_cmds_while_enabled == pytest.approx(6000, rel=0.02)
    assert sdk.torque_cmds_while_disabled <= 20
    assert set(sdk.last_torque_cmd) == {0.0}


def test_hold_stops_when_firmware_refuses_the_switch():
    clock = Clock()
    sdk = DroppingSdk(clock, [])
    sdk.refuse_torque_mode = True
    mon = aht.HoldMonitor(60, max_rejects=2, settle_sec=0.5)
    aht.run_hold(sdk, mon, "none", sleep=clock.sleep, clock=clock, say=lambda s: None)
    assert mon.summary()["no_switch"] == 2
    assert "rejecting" in mon.stop_reason
    assert sdk.torque_mode == 0


def test_persistent_sdk_errors_stop_cleanly_in_position_mode():
    clock = Clock()
    sdk = DroppingSdk(clock, [])
    sdk.fail.add("get_angular_position")      # every pass
    mon = aht.HoldMonitor(60)
    out = []
    aht.run_hold(sdk, mon, "zero", sleep=clock.sleep, clock=clock, say=out.append)
    assert "5 SDK errors in a row" in mon.stop_reason
    assert len(mon.sdk_errors) == 5
    assert sdk.calls[-1] == "switch_trajectory_torque(False)"


def test_errors_with_good_passes_between_never_stop_the_hold():
    clock = Clock()
    sdk = DroppingSdk(clock, [])
    sdk.fail.add("get_sensors_info")          # once a second only
    mon = aht.HoldMonitor(20)
    aht.run_hold(sdk, mon, "zero", sleep=clock.sleep, clock=clock, say=lambda s: None)
    assert "20 s of torque-on time reached" in mon.stop_reason
    assert len(mon.sdk_errors) >= 20


class GlitchySdk(DroppingSdk):
    """GetAngularForce fails once, at the given time (error 1015, as on 2026-12-09)."""

    def __init__(self, clock, glitch_at):
        super().__init__(clock, [])
        self.glitch_at = glitch_at

    def get_angular_force(self):
        if self.glitch_at is not None and self.clock() >= self.glitch_at:
            self.glitch_at = None
            from gen2_torque_control.kinova_sdk import KinovaSdkError
            raise KinovaSdkError("GetAngularForce", 1015)
        return super().get_angular_force()


def test_single_sdk_error_is_logged_and_the_hold_continues(tmp_path):
    clock = Clock()
    sdk = GlitchySdk(clock, 5.0)
    mon = aht.HoldMonitor(30.0)
    out = []
    aht.run_hold(sdk, mon, "zero", sleep=clock.sleep, clock=clock, say=out.append)
    s = mon.summary()
    assert s["sdk_errors"] == 1 and s["drops"] == 0
    assert s["torque_on_sec"] == pytest.approx(30.0, abs=0.1)
    assert "1015" in mon.sdk_errors[0]["error"]
    assert mon.sdk_errors[0]["state"] == "enabled"
    assert any(line.startswith("  SDK ERROR (1 in a row, 1 total)") for line in out)
    path = tmp_path / "d.csv"
    aht.write_log(str(path), "x", mon, {})
    assert ",x,sdk_error," in path.read_text()


def test_log_rows(tmp_path):
    _, mon, _ = _run("none", drop_at=[10.0])
    path = tmp_path / "dropouts.csv"
    aht.write_log(str(path), "api_none", mon, {"stream": "none"})
    rows = path.read_text().splitlines()
    assert rows[0] == "time,label,event,t_enabled_sec,reason,detail"
    assert ",api_none,drop,10.0" in rows[1] and ",firmware," in rows[1]
    assert ",api_none,summary," in rows[2] and "'stream': 'none'" in rows[2]
    assert "'start_pose_deg': [156.0, 152.7" in rows[2]


def test_no_extra_reads_by_default():
    sdk, _, _ = _run("zero", drop_at=[])
    assert "get_angular_torque_gravity_estimation" not in sdk.calls
    assert "get_angular_current" not in sdk.calls


def test_extra_reads_match_the_bridge_rates():
    sdk, _, _ = _run("zero", drop_at=[20.0], extras=frozenset(aht.EXTRAS))
    grav = sdk.calls.count("get_angular_torque_gravity_estimation")
    # 10 Hz over ~62 s of loop time, plus 5 before each of the 2 enables.
    assert grav == pytest.approx(620 + 10, rel=0.03)
    assert sdk.calls.count("get_angular_current") == pytest.approx(62, abs=3)
    # The enable-check burst comes right before each switch.
    i = sdk.calls.index("switch_trajectory_torque(True)")
    burst = [c for c in sdk.calls[:i][-40:] if c.startswith("get_angular_torque_gravity")]
    assert len(burst) >= 5


def test_unknown_extra_rejected():
    with pytest.raises(ValueError):
        _run("zero", drop_at=[], extras=frozenset({"bogus"}))


class SlowSdk(DroppingSdk):
    """Every SDK call takes call_sec of (fake) time, as USB round trips do."""

    def __init__(self, clock, call_sec):
        super().__init__(clock, [])
        self.call_sec = call_sec

    def _rec(self, name):
        self.clock.t += self.call_sec
        super()._rec(name)


def _timed(timing, call_sec=0.0015):
    clock = Clock()
    sdk = SlowSdk(clock, call_sec)
    mon = aht.HoldMonitor(30.0)
    stats = aht.run_hold(sdk, mon, "zero", sleep=clock.sleep, clock=clock,
                         say=lambda s: None, timing=timing)
    sends = sdk.calls.count("send_angular_torque_command")
    return stats, sends


def test_fixed_timing_keeps_100hz_with_slow_calls():
    stats, sends = _timed("fixed")
    assert stats.hz() == pytest.approx(100.0, abs=1.0)
    assert sends == pytest.approx(3000, rel=0.02)


def test_after_work_timing_runs_slower():
    stats, _ = _timed("after-work")
    # 4 calls x 1.5 ms per pass on top of the 10 ms sleep: about 62 Hz.
    assert stats.hz() == pytest.approx(62.5, abs=2.0)


def test_fixed_timing_reports_when_it_cannot_keep_up():
    stats, sends = _timed("fixed", call_sec=0.004)  # >= 16 ms of calls per pass
    # Runs as fast as the calls allow (no catch-up burst above that), and
    # says every pass was late.
    assert 55.0 < stats.hz() < 63.0
    assert stats.late == stats.ticks


def test_unknown_timing_rejected():
    with pytest.raises(ValueError):
        aht.run_hold(FakeSdk(), aht.HoldMonitor(1), "zero", timing="bogus")


def test_lead_up_summary_shows_slow_drift_before_a_drop():
    # Joint 7 creeps 13 deg over 3 s at about 4.3 deg/s, then the drop.
    samples = []
    for i in range(301):
        t = 10.0 + i * 0.01
        pos = list(POSE)
        pos[6] = (POSE[6] + 13.0 * i / 300) % 360.0
        vel = [0.0] * 6 + [4.33]
        samples.append((t, pos, vel, [0.1] * 7))
    out = aht.lead_up_summary(samples, 13.0)
    assert out["window_sec"] == 3.0
    assert out["drift_deg"][6] == pytest.approx(13.0, abs=0.1)
    assert out["drift_deg"][:6] == [0.0] * 6
    assert out["max_speed_deg_s"][6] == 4.3
    assert out["pose_2s_before"][6] == pytest.approx(POSE[6] + 13.0 / 3, abs=0.1)
    assert out["torque_at_drop_nm"] == [0.1] * 7


def test_lead_up_drift_across_the_360_wrap():
    samples = [(0.0, [359.0] * 7, [0.0] * 7, None), (1.0, [1.0] * 7, [0.0] * 7, None)]
    out = aht.lead_up_summary(samples, 1.0)
    assert out["drift_deg"] == [2.0] * 7
    assert "torque_at_drop_nm" not in out


def test_drop_event_carries_lead_up_and_start_status():
    sdk, mon, out = _run("zero", drop_at=[10.0])
    ev = mon.events[0]
    assert ev.lead_up["window_sec"] == pytest.approx(3.0, abs=0.05)
    assert ev.lead_up["drift_deg"] == [0.0] * 7
    assert any(line.startswith("  status at start") for line in out)
    assert any("drift_deg" in line for line in out)


def _counted(read_every=1, rate_hz=None, call_sec=0.0015):
    clock = Clock()
    sdk = SlowSdk(clock, call_sec)
    mon = aht.HoldMonitor(30.0)
    stats = aht.run_hold(sdk, mon, "zero", sleep=clock.sleep, clock=clock,
                         say=lambda s: None, rate_hz=rate_hz, read_every=read_every)
    return sdk, mon, stats


def test_read_every_keeps_commands_at_100hz_and_cuts_reads():
    sdk, mon, stats = _counted(read_every=5)
    sends = sdk.calls.count("send_angular_torque_command")
    assert stats.hz() == pytest.approx(100.0, abs=1.0)
    assert sends == pytest.approx(3000, rel=0.02)
    assert sdk.calls.count("get_angular_force") == pytest.approx(sends / 5, rel=0.05)
    # Position reads: 1 in 5 while in torque mode, plus every pass outside it.
    assert sdk.calls.count("get_angular_position") < sends / 4
    assert mon.summary()["torque_on_sec"] == pytest.approx(30.0, abs=0.1)


def test_rate_hz_sets_the_loop_rate():
    sdk, _, stats = _counted(rate_hz=50.0)
    assert stats.hz() == pytest.approx(50.0, abs=0.5)
    assert sdk.calls.count("send_angular_torque_command") == pytest.approx(1500, rel=0.02)


def test_safety_checks_still_run_with_sparse_reads():
    clock = Clock()
    sdk = SlowSdk(clock, 0.0)
    mon = aht.HoldMonitor(30.0, max_vel_deg_s=20.0)
    orig = sdk.get_angular_velocity

    def fast_after_5s():
        v = orig()
        if clock() > 5.0:
            v[1] = 30.0
        return v
    sdk.get_angular_velocity = fast_after_5s
    aht.run_hold(sdk, mon, "zero", sleep=clock.sleep, clock=clock, say=lambda s: None,
                 read_every=10)
    assert "faster than" in mon.stop_reason
    assert 4.8 < mon.torque_on_sec < 5.2              # caught within one read period


def test_read_every_out_of_range_rejected():
    with pytest.raises(ValueError):
        aht.run_hold(FakeSdk(), aht.HoldMonitor(1), "zero", read_every=11)


def test_stray_stop_names_the_joint_and_direction():
    mon = aht.HoldMonitor(600, stray_deg=5.0)
    _enabled(mon)
    moved = list(POSE)
    moved[1] -= 5.2
    moved[6] += 0.7
    mon.on_joints(moved, STILL, 1.4)
    assert mon.tick(1.4) == "disable"
    assert "(joint 2 -5.2; joint 7 +0.7)" in mon.stop_reason


def test_speed_stop_names_the_joint():
    mon = aht.HoldMonitor(600)
    _enabled(mon)
    mon.on_joints(POSE, [0, 0, 0, -25.0, 0, 0, 0], 2.0)
    mon.tick(2.0)
    assert "joint 4 at -25.0 deg/s" in mon.stop_reason


def test_safety_stop_prints_the_lead_up():
    clock = Clock()
    sdk = SlowSdk(clock, 0.0)
    mon = aht.HoldMonitor(30.0, stray_deg=5.0)
    orig = sdk.get_angular_position

    def sagging():
        p = orig()
        p[1] -= 4.0 * clock()        # joint 2 sags at 4 deg/s
        return p
    sdk.get_angular_position = sagging
    out = []
    aht.run_hold(sdk, mon, "zero", sleep=clock.sleep, clock=clock, say=out.append)
    assert any(line.startswith("  STOPPED: the arm strayed") and "joint 2 -" in line
               for line in out)
    assert any("drift_deg" in line for line in out)


def test_other_arm_users_finds_the_bridge(tmp_path):
    for pid, cmd in [("100", b"/usr/bin/python3\0/opt/.../gen2_torque_node\0--ros-args"),
                     ("200", b"bash\0"),
                     ("300", b"python3\0tools/api_hold_test.py\0--stream\0zero"),
                     ("400", b"python3\0tools/dropout_test.py")]:
        (tmp_path / pid).mkdir()
        (tmp_path / pid / "cmdline").write_bytes(cmd)
    (tmp_path / "self").mkdir()
    found = aht.other_arm_users(str(tmp_path), me=300)
    assert found == [(100, "gen2_torque_node")]
