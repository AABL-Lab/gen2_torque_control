"""request_stop / safe_publish (Ctrl-C path) and ignore_silent_joints."""

import pytest

from fake_sdk import FakeSdk
from gen2_torque_control.controller import ControllerConfig, Gen2Controller
from gen2_torque_control.ros_util import safe_publish


class ListLog:
    def __init__(self):
        self.lines = []

    def info(self, m): self.lines.append(("info", m))
    def warn(self, m): self.lines.append(("warn", m))
    def error(self, m): self.lines.append(("error", m))


def make(**cfg):
    sdk = FakeSdk()
    status = []
    ctrl = Gen2Controller(lambda: sdk, ControllerConfig(**cfg), ListLog(),
                          status.append, lambda s: None, lambda f: None)
    ctrl.set_torque_command([0.0] * 7)   # a live command stream, as enable() requires
    return ctrl, sdk, status


def test_request_stop_ends_loop_and_shutdown_still_restores():
    ctrl, sdk, _ = make()
    assert ctrl.start()
    assert ctrl.enable()[0]
    ctrl.request_stop()
    ctrl._thread.join(timeout=1.0)
    assert not ctrl._thread.is_alive()
    ctrl.shutdown()
    assert sdk.torque_mode == 0
    assert sdk.calls[-1] == "close_api"


class FakePub:
    def __init__(self, fail=False):
        self.sent, self.fail = [], fail

    def publish(self, msg):
        if self.fail:
            raise RuntimeError("publisher's context is invalid")
        self.sent.append(msg)


def test_safe_publish_skips_after_shutdown():
    pub = FakePub()
    assert not safe_publish(pub, "x", lambda: False)
    assert pub.sent == []


def test_safe_publish_swallows_error_only_once_context_is_gone():
    state = {"ok": True}

    class DiesMidPublish(FakePub):
        def publish(self, msg):
            state["ok"] = False   # context invalidated while publishing
            raise RuntimeError("publisher's context is invalid")
    assert not safe_publish(DiesMidPublish(), "x", lambda: state["ok"])
    with pytest.raises(RuntimeError):
        safe_publish(FakePub(fail=True), "x", lambda: True)


def silence_joint_7(ctrl, sdk):
    sdk.position = [180.0] * 6 + [0.0]
    for _ in range(20):
        ctrl.step()


def test_ignored_silent_joint_does_not_block_enable():
    ctrl, sdk, _ = make(ignore_silent_joints=[6])
    assert ctrl._connect()
    silence_joint_7(ctrl, sdk)
    assert ctrl.enable()[0]
    # ...nor force a disable while enabled
    for _ in range(25):
        ctrl.set_torque_command([0.0] * 7)
        ctrl.step()
    assert ctrl.enabled


def test_other_silent_joint_still_blocks():
    ctrl, sdk, _ = make(ignore_silent_joints=[6])
    assert ctrl._connect()
    sdk.position = [180.0] * 5 + [0.0, 180.0]
    for _ in range(20):
        ctrl.step()
    ok, msg = ctrl.enable()
    assert not ok and "[6]" in msg


def test_default_still_blocks_on_joint_7():
    ctrl, sdk, _ = make()
    assert ctrl._connect()
    silence_joint_7(ctrl, sdk)
    assert not ctrl.enable()[0]
