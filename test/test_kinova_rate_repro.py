"""kinova_rate_repro.py (the standalone script for Kinova) on a fake API library."""

import ctypes
import importlib.util
import os
import sys

import pytest

from gen2_torque_control import kinova_sdk

spec = importlib.util.spec_from_file_location(
    "kinova_rate_repro",
    os.path.join(os.path.dirname(__file__), "..", "tools", "kinova_rate_repro.py"))
krr = importlib.util.module_from_spec(spec)
sys.modules["kinova_rate_repro"] = krr
spec.loader.exec_module(krr)

POSE = [164.1, 101.9, 200.3, 201.6, 123.6, 174.8, 344.0]


def test_struct_layouts_match_kinova_sdk():
    # kinova_sdk's layouts are checked against Kinova's headers by
    # test_kinova_sdk_layout.py; the standalone copies must match them.
    for name in ("AngularInfo", "FingersPosition", "AngularPosition", "KinovaDevice"):
        assert ctypes.sizeof(getattr(krr, name)) == ctypes.sizeof(getattr(kinova_sdk, name))
    assert ctypes.sizeof(krr.CommandArray) == ctypes.sizeof(kinova_sdk.CommandArray)
    assert ctypes.sizeof(krr.PayloadArray) == ctypes.sizeof(kinova_sdk.PayloadArray)
    assert krr.SIGNATURES.keys() <= kinova_sdk._SIGNATURES.keys()


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.t += s


class FakeLib:
    """Each call takes call_sec; leaves torque mode at drop_at (clock time)."""

    def __init__(self, clock, drop_at=None, call_sec=0.001, fail=()):
        self.clock, self.drop_at, self.call_sec = clock, drop_at, call_sec
        self.mode = 0
        self.calls = []
        self.fail = set(fail)
        self.vel = [0.0] * 7

    def _rec(self, name):
        self.clock.t += self.call_sec
        self.calls.append(name)
        return 99 if name in self.fail else 1

    def SwitchTrajectoryTorque(self, m):
        self.mode = m
        return self._rec(f"Switch({m})")

    def GetTrajectoryTorqueMode(self, ref):
        if self.mode == 1 and self.drop_at is not None and self.clock() >= self.drop_at:
            self.mode = 0
        ref._obj.value = self.mode
        return self._rec("GetTrajectoryTorqueMode")

    def SendAngularTorqueCommand(self, arr):
        assert list(arr) == [0.0] * 70
        return self._rec("SendAngularTorqueCommand")

    def _angular(self, name, ref, values):
        for i, v in enumerate(values, 1):
            setattr(ref._obj.Actuators, f"Actuator{i}", v)
        return self._rec(name)

    def GetAngularPosition(self, ref):
        return self._angular("GetAngularPosition", ref, POSE)

    def GetAngularVelocity(self, ref):
        return self._angular("GetAngularVelocity", ref, self.vel)

    def GetAngularForce(self, ref):
        return self._angular("GetAngularForce", ref, [0.5] * 7)


def _hold(rate, seconds=60.0, **kw):
    clock = Clock()
    lib = FakeLib(clock, **kw)
    api = krr.Api(lib)
    r = krr.hold(api, rate, seconds, 20.0, 10.0, clock=clock, sleep=clock.sleep,
                 say=lambda s: None)
    return r, lib


def test_runs_the_full_window_at_the_requested_rate():
    r, lib = _hold(50.0)
    assert r["torque_mode_reached"] and r["left_torque_mode_after_s"] is None
    assert r["stopped"] == "60 s reached"
    assert r["loop_hz_achieved"] == pytest.approx(50.0, abs=0.5)
    assert lib.calls[-1] == "Switch(0)" and lib.mode == 0
    assert r["api_errors"] == {}


def test_reports_leaving_torque_mode():
    r, lib = _hold(100.0, drop_at=47.4)
    assert r["left_torque_mode_after_s"] == pytest.approx(47.4 - 0.12, abs=0.2)
    assert "LEFT TORQUE MODE" in r["stopped"]
    assert lib.calls[-1] == "Switch(0)"
    # Every tick: send, then force, position, velocity reads.
    i = lib.calls.index("SendAngularTorqueCommand", 20)
    assert lib.calls[i + 1:i + 4] == ["GetAngularForce", "GetAngularPosition",
                                      "GetAngularVelocity"]


def test_fast_joint_stops_in_position_mode():
    clock = Clock()
    lib = FakeLib(clock)
    lib.vel = [0, 0, 0, 335.0, 0, 0, 0]          # raw 335 = -25 deg/s
    r = krr.hold(krr.Api(lib), 100.0, 60.0, 20.0, 10.0, clock=clock, sleep=clock.sleep,
                 say=lambda s: None)
    assert "faster than" in r["stopped"]
    assert lib.mode == 0


def test_isolated_errors_counted_and_hold_continues():
    clock = Clock()
    lib = FakeLib(clock)
    api = krr.Api(lib)
    orig = lib.GetAngularForce
    state = {"n": 0}

    def flaky(ref):
        state["n"] += 1
        return 1015 if state["n"] == 100 else orig(ref)
    lib.GetAngularForce = flaky
    r = krr.hold(api, 100.0, 10.0, 20.0, 10.0, clock=clock, sleep=clock.sleep,
                 say=lambda s: None)
    assert r["stopped"] == "10 s reached"
    assert r["api_errors"] == {"GetAngularForce": {1015: 1}}


def test_five_errors_in_a_row_raise_but_still_switch_to_position():
    clock = Clock()
    lib = FakeLib(clock, fail={"GetAngularForce", "GetAngularPosition",
                               "GetAngularVelocity", "SendAngularTorqueCommand"})
    with pytest.raises(RuntimeError):
        krr.hold(krr.Api(lib), 100.0, 10.0, 20.0, 10.0, clock=clock, sleep=clock.sleep,
                 say=lambda s: None)
    assert "Switch(0)" in lib.calls


def test_velocity_unwrap():
    assert krr.velocity_deg_s(10.0) == 10.0
    assert krr.velocity_deg_s(350.0) == -10.0
