"""dropout_test.py's decision logic (no ROS, no arm)."""

import importlib.util
import os
import sys

spec = importlib.util.spec_from_file_location(
    "dropout_test", os.path.join(os.path.dirname(__file__), "..", "tools", "dropout_test.py"))
dt = importlib.util.module_from_spec(spec)
sys.modules["dropout_test"] = dt          # dataclasses look their module up here
spec.loader.exec_module(dt)

POSE = [156.0, 152.7, 259.7, 228.7, 337.0, 163.7, 298.5]
STILL = [0.0] * 7
FW = "The arm left torque mode on its own 5.23s after enable (GetTrajectoryTorqueMode = 0)."


def _start(mon, t=0.0):
    mon.on_joints(POSE, STILL, t)
    assert mon.tick(t) is None                       # still priming
    assert mon.tick(t + 0.6) == "enable"
    mon.on_status(True, t + 0.7)
    assert mon.state == "enabled"


def test_firmware_drop_then_reenable_after_settling():
    mon = dt.Monitor(duration_sec=60, settle_sec=2.0)
    _start(mon)
    mon.on_log(FW)                                   # reason before status ...
    mon.on_status(False, 5.9)
    assert mon.drops[-1].reason == dt.FIRMWARE and mon.drops[-1].t_enabled_sec == 5.2
    mon.on_joints(POSE, STILL, 6.0)
    assert mon.tick(7.0) is None                     # not settled for 2 s yet
    assert mon.tick(8.1) == "enable"
    assert mon.reenables == 1


def test_reason_arriving_after_status_still_counts():
    mon = dt.Monitor(duration_sec=60, settle_sec=0.5)
    _start(mon)
    mon.on_status(False, 5.9)                        # ... or after it
    mon.on_joints(POSE, STILL, 5.9)
    assert mon.tick(6.2) is None                     # waiting for the reason
    mon.on_log(FW)
    assert mon.drops[-1].reason == dt.FIRMWARE
    assert mon.tick(6.5) == "enable"


def test_unexplained_disable_stops():
    mon = dt.Monitor(duration_sec=60)
    _start(mon)
    mon.on_status(False, 3.0)
    mon.on_joints(POSE, STILL, 3.0)
    assert mon.tick(3.5) is None
    assert mon.tick(4.1) == "stop" and "something else" in mon.stop_reason


def test_no_reenable_away_from_start_pose():
    mon = dt.Monitor(duration_sec=60, settle_sec=0.1)
    _start(mon)
    mon.on_log(FW)
    mon.on_status(False, 4.0)
    moved = list(POSE)
    moved[3] += 10.0
    mon.on_joints(moved, STILL, 4.0)
    assert mon.tick(5.0) == "stop" and "not re-enabling" in mon.stop_reason


def test_fast_motion_disables_and_stops():
    mon = dt.Monitor(duration_sec=60, max_vel_deg_s=20)
    _start(mon)
    mon.on_joints(POSE, [0, 0, 0, 25.0, 0, 0, 0], 2.0)
    assert mon.tick(2.0) == "disable" and mon.state == "stopping"
    mon.on_status(False, 2.1)
    assert mon.state == "done" and not mon.drops   # our own disable isn't a drop


def test_window_and_summary():
    mon = dt.Monitor(duration_sec=10, settle_sec=0.1)
    _start(mon, 0.0)                                 # enabled at 0.7
    mon.on_log(FW)
    mon.on_status(False, 4.7)                        # 4 s on
    mon.on_joints(POSE, STILL, 4.7)
    assert mon.tick(4.9) == "enable"
    mon.on_status(True, 5.0)
    assert mon.tick(10.0) is None                    # 4 + 5 = 9 s on
    assert mon.tick(11.1) == "disable"               # 10 s reached
    mon.on_status(False, 11.2)
    s = mon.summary()
    assert s["firmware_drops"] == 1 and s["drops"] == 1
    assert s["torque_on_sec"] == 10.1                # 4.0 before the drop + 6.1 after
    assert "reached" in s["stop_reason"]


def test_max_reenables():
    mon = dt.Monitor(duration_sec=600, settle_sec=0.0, max_reenables=1)
    _start(mon)
    for k in range(2):
        mon.on_log(FW)
        mon.on_status(False, 10.0 + k * 10)
        mon.on_joints(POSE, STILL, 10.0 + k * 10)
        act = mon.tick(10.5 + k * 10)
        if k == 0:
            assert act == "enable"
            mon.on_status(True, 11.0)
        else:
            assert act == "stop" and "re-enables reached" in mon.stop_reason


def test_clean_window_counts_all_torque_on_time():
    """No drops at all: the whole window still counts (it read 0.0 s once)."""
    mon = dt.Monitor(duration_sec=120)
    _start(mon, 0.0)                                 # enabled at 0.7
    assert mon.tick(100.0) is None
    assert mon.tick(120.8) == "disable"
    mon.on_status(False, 120.9)
    s = mon.summary()
    assert s["torque_on_sec"] == 120.1 and s["drops"] == 0
    assert s["firmware_drops_per_min"] == 0.0


def test_drops_and_summary_carry_temperatures():
    mon = dt.Monitor(duration_sec=60, settle_sec=0.1)
    mon.on_diag([30.04, 31, 32, 33, 34, 35, 36])
    _start(mon)
    mon.on_diag([41, 42, 43, 44, 45, 46, 47])
    mon.on_log(FW)
    mon.on_status(False, 5.0)
    assert mon.drops[-1].temps_c == [41, 42, 43, 44, 45, 46, 47]
    s = mon.summary()
    assert s["temps_start_c"][0] == 30.0 and s["temps_end_c"][0] == 41
