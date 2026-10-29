"""torque_switch: the probe's variants and its always-restore-position guarantee."""

import pytest

from fake_sdk import FakeSdk
from gen2_torque_control.kinova_sdk import KinovaSdkError
from gen2_torque_control.torque_switch import (
    probe_variants, protection_runs, run_probe_variant, switch_and_confirm,
)

NO_SLEEP = {"sleep": lambda s: None}


def setup_calls(sdk):
    return [c for c in sdk.calls if c.startswith("set_")]


@pytest.mark.parametrize("name,expected", [
    ("A", ["set_torque_safety_factor", "set_gravity_payload"]),
    ("B", ["set_torque_control_type", "set_torque_safety_factor", "set_gravity_payload"]),
    ("C", ["set_torque_safety_factor", "set_torque_inactivity_type(0)",
           "set_gravity_payload"]),
    ("D", ["set_torque_control_type", "set_torque_safety_factor",
           "set_torque_inactivity_type(0)", "set_gravity_payload"]),
])
def test_variant_setup_calls(name, expected):
    sdk = FakeSdk()
    result = run_probe_variant(sdk, probe_variants(1.0, [0.93, 0, 0, 0])[name], 7, 0.1,
                               **NO_SLEEP)
    assert result.ok
    assert setup_calls(sdk) == expected
    assert sdk.calls[-1] == "switch_trajectory_torque(False)"
    assert sdk.torque_mode == 0


def test_variant_restores_position_mode_on_exception():
    sdk = FakeSdk()
    sdk.fail.add("get_trajectory_torque_mode")
    with pytest.raises(KinovaSdkError):
        run_probe_variant(sdk, probe_variants(1.0, [0.93, 0, 0, 0])["A"], 7, 0.1,
                          **NO_SLEEP)
    assert sdk.calls[-1] == "switch_trajectory_torque(False)"
    assert sdk.torque_mode == 0


def test_switch_records_mode_changes_and_times_out():
    sdk = FakeSdk()
    sdk.refuse_torque_mode = True
    t = {"now": 0.0}

    def clock():
        t["now"] += 0.1
        return t["now"]
    result = switch_and_confirm(sdk, 7, confirm_sec=0.5, clock=clock, **NO_SLEEP)
    assert not result.ok
    assert [m for _, m in result.modes_seen] == [0]  # one entry: the value never changed
    assert result.waited_sec > 0.5


def test_protection_runs_set_level_before_switch():
    runs = protection_runs([0, 2], 1.0, [0.55, 0, 0, 0])
    assert [n for n, _ in runs] == ["prot0", "prot2"]
    sdk = FakeSdk()
    run_probe_variant(sdk, runs[1][1], 7, 0.1, sleep=lambda s: None)
    switch = sdk.calls.index("switch_trajectory_torque(True)")
    assert sdk.calls.index("set_torque_robot_protection(2)") < switch
    assert sdk.calls[-1] == "switch_trajectory_torque(False)"


class FakeClock:
    def __init__(self, step=0.01):
        self.t, self.step = 0.0, step

    def __call__(self):
        self.t += self.step
        return self.t


def test_hold_records_drop_out():
    sdk = FakeSdk()
    polls = {"n": 0}
    original = sdk.get_trajectory_torque_mode

    def mode_then_drop():
        polls["n"] += 1
        return 0 if polls["n"] > 5 else original()   # in torque mode, then drops
    sdk.get_trajectory_torque_mode = mode_then_drop
    result = run_probe_variant(sdk, probe_variants(1.0, [0.93, 0, 0, 0])["A"], 7, 0.5,
                               hold_sec=2.0, sleep=lambda s: None, clock=FakeClock())
    assert result.ok and result.dropped
    assert [m for _, m in result.modes_seen] == [1, 0]
    assert result.stayed_until_sec is not None and result.stayed_until_sec < 1.0
    assert sdk.calls[-1] == "switch_trajectory_torque(False)"


def test_hold_without_drop_runs_full_hold():
    sdk = FakeSdk()
    result = run_probe_variant(sdk, probe_variants(1.0, [0.93, 0, 0, 0])["A"], 7, 0.5,
                               hold_sec=0.5, sleep=lambda s: None, clock=FakeClock())
    assert result.ok and not result.dropped
    assert result.stayed_until_sec >= 0.4
    assert sdk.torque_mode == 0
