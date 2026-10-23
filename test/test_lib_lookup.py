"""SDK library lookup and the 'SDK missing' vs 'arm unreachable' messages."""

import os

import pytest

from fake_sdk import FakeSdk
from gen2_torque_control import kinova_sdk as k
from gen2_torque_control.controller import ControllerConfig, Gen2Controller

LIBS = (k.USB_COMM_LIBRARY, k.USB_COMMAND_LIBRARY)


def _fake_lib_dir(tmp_path, name):
    d = tmp_path / name
    d.mkdir()
    for n in LIBS:
        (d / n).write_bytes(b"")
    return str(d)


@pytest.fixture
def no_real_dirs(monkeypatch):
    monkeypatch.setattr(k, "_FALLBACK_LIB_DIRS", ())
    monkeypatch.setattr(k, "_installed_lib_dir", lambda: None)
    monkeypatch.delenv(k.LIB_DIR_ENV, raising=False)


def test_explicit_beats_env(tmp_path, monkeypatch, no_real_dirs):
    explicit = _fake_lib_dir(tmp_path, "explicit")
    monkeypatch.setenv(k.LIB_DIR_ENV, _fake_lib_dir(tmp_path, "env"))
    assert k.resolve_lib_dir(explicit) == explicit


def test_env_beats_installed(tmp_path, monkeypatch, no_real_dirs):
    env = _fake_lib_dir(tmp_path, "env")
    monkeypatch.setenv(k.LIB_DIR_ENV, env)
    monkeypatch.setattr(k, "_installed_lib_dir", lambda: _fake_lib_dir(tmp_path, "installed"))
    assert k.resolve_lib_dir() == env


def test_skips_dirs_missing_a_library(tmp_path, monkeypatch, no_real_dirs):
    partial = tmp_path / "partial"
    partial.mkdir()
    (partial / k.USB_COMMAND_LIBRARY).write_bytes(b"")
    full = _fake_lib_dir(tmp_path, "full")
    monkeypatch.setattr(k, "_FALLBACK_LIB_DIRS", (str(partial), full))
    assert k.resolve_lib_dir() == full


def test_accepts_kinova_sdk_deb_names(tmp_path, monkeypatch, no_real_dirs):
    d = tmp_path / "api610"
    d.mkdir()
    for n in k.LIBRARY_NAME_PAIRS[1]:
        (d / n).write_bytes(b"")
    assert k.resolve_lib_dir(str(d)) == str(d)
    assert k.library_names_in(str(d)) == k.LIBRARY_NAME_PAIRS[1]


def test_missing_everywhere_lists_paths(tmp_path, no_real_dirs):
    with pytest.raises(k.KinovaSdkLoadError) as exc:
        k.resolve_lib_dir(str(tmp_path / "nope"))
    assert str(tmp_path / "nope") in str(exc.value)


def test_source_tree_copy_has_the_libraries():
    here = os.path.join(os.path.dirname(__file__), "..", "lib", "x86_64-linux-gnu")
    assert all(os.path.isfile(os.path.join(here, n)) for n in LIBS)


class ListLog:
    def __init__(self):
        self.lines = []

    def info(self, m): self.lines.append(("info", m))
    def warn(self, m): self.lines.append(("warn", m))
    def error(self, m): self.lines.append(("error", m))


def test_no_arm_on_usb_is_explained_and_skips_position_restore():
    log = ListLog()
    sdk = FakeSdk()

    def init_api():
        sdk.calls.append("init_api")
        raise k.KinovaSdkError("InitAPI", k.ERROR_NO_DEVICE_FOUND)
    sdk.init_api = init_api

    ctrl = Gen2Controller(lambda: sdk, ControllerConfig(), log,
                          lambda e: None, lambda s: None, lambda f: None)
    assert not ctrl._connect()
    ctrl._mark_disconnected("initial connect failed")
    errors = [m for lvl, m in log.lines if lvl == "error"]
    assert any("No Kinova arm found on USB" in m for m in errors)
    # never connected -> no SwitchTrajectoryTorque on an uninitialised API
    assert not any(c.startswith("switch_trajectory_torque") for c in sdk.calls)


def test_sdk_load_error_logged_once_and_not_as_disconnect():
    log = ListLog()
    sdk = FakeSdk()
    available = {"ok": False}

    def factory():
        if not available["ok"]:
            raise k.KinovaSdkLoadError("not found in ['/x']")
        return sdk

    ctrl = Gen2Controller(factory, ControllerConfig(), log,
                          lambda e: None, lambda s: None, lambda f: None)
    for _ in range(5):
        assert not ctrl._connect()
    ctrl._disconnected_since = 0.0  # pretend we've been down a long time
    ctrl._attempt_reconnect()
    errors = [m for lvl, m in log.lines if lvl == "error"]
    assert len(errors) == 1 and "Kinova SDK not loaded" in errors[0]
    assert not any("power and USB" in m for _, m in log.lines)

    available["ok"] = True
    assert ctrl._connect() and ctrl.connected
    assert ("info", "Kinova SDK loaded.") in log.lines
