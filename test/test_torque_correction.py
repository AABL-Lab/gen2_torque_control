"""Angle-indexed torque correction: table maths, file loading, and the controller applying it."""

import csv
import importlib.util
import os

import pytest

from fake_sdk import FakeSdk
from gen2_torque_control.controller import ControllerConfig, Gen2Controller
from gen2_torque_control.torque_correction import (
    AngleTable, TorqueCorrection, load_table_file, resolve_table_path,
)

HERE = os.path.dirname(__file__)
ARM0_TABLE = os.path.join(HERE, "..", "config", "ripple_arm0.csv")


# ── AngleTable ────────────────────────────────────────────────────────────────

def test_interpolates_between_points():
    t = AngleTable((100.0, 110.0, 130.0), (1.0, -1.0, 3.0))
    assert t.offset(100.0) == 1.0
    assert t.offset(105.0) == pytest.approx(0.0)
    assert t.offset(120.0) == pytest.approx(1.0)
    assert t.offset(130.0) == 3.0


def test_fades_to_zero_outside_the_table():
    t = AngleTable((100.0, 200.0), (2.0, -4.0), fade_deg=10.0)
    assert t.offset(95.0) == pytest.approx(1.0)
    assert t.offset(90.0) == 0.0
    assert t.offset(40.0) == 0.0
    assert t.offset(205.0) == pytest.approx(-2.0)
    assert t.offset(300.0) == 0.0
    assert AngleTable((100.0, 200.0), (2.0, -4.0), fade_deg=0.0).offset(99.9) == 0.0


@pytest.mark.parametrize("angles,offsets", [
    ((1.0,), (0.0,)),                  # too few points
    ((1.0, 1.0), (0.0, 0.0)),          # not increasing
    ((1.0, 2.0), (0.0,)),              # length mismatch
    ((1.0, 2.0), (0.0, float("nan"))),
])
def test_rejects_bad_tables(angles, offsets):
    with pytest.raises(ValueError):
        AngleTable(angles, offsets)


def test_correction_scale_joint_and_wrap():
    t = AngleTable((100.0, 200.0), (1.0, 3.0))
    c = TorqueCorrection({3: t, 0: t}, scale=0.5, continuous_joints=[0])
    pos = [-210.0, 0, 0, 150.0, 0, 0, 0]          # joint 1 wraps to 150
    assert c.offsets(pos, 7) == pytest.approx([1.0, 0, 0, 1.0, 0, 0, 0])
    assert c.offsets(None, 7) == [0.0] * 7
    assert TorqueCorrection({3: t}, scale=0.0).offsets(pos, 7) == [0.0] * 7


# ── Files ─────────────────────────────────────────────────────────────────────

def _write(tmp_path, text):
    p = tmp_path / "t.csv"
    p.write_text(text)
    return str(p)


def test_loads_table_file(tmp_path):
    path = _write(tmp_path, "# comment\njoint,angle_deg,offset_nm\n4,120,1.0\n4,100,-1.0\n")
    tables = load_table_file(path, 7)
    assert list(tables) == [3]
    assert tables[3].angles_deg == (100.0, 120.0)      # sorted
    assert tables[3].offset(110.0) == pytest.approx(0.0)


@pytest.mark.parametrize("text,match", [
    ("4,100,1\n", "first non-comment line"),
    ("joint,angle_deg,offset_nm\n", "no table rows"),
    ("joint,angle_deg,offset_nm\n9,100,1\n9,110,1\n", "outside 1..7"),
    ("joint,angle_deg,offset_nm\n4,abc,1\n", ":2:"),
    ("joint,angle_deg,offset_nm\n4,100,1\n", "joint 4"),     # one point only
])
def test_rejects_bad_files(tmp_path, text, match):
    with pytest.raises(ValueError, match=match):
        load_table_file(_write(tmp_path, text), 7)


def test_resolves_bare_name_from_config_dir():
    # The installed share/ copy wins when the package is built; otherwise the source tree's.
    found = resolve_table_path("ripple_arm0.csv")
    assert os.path.basename(os.path.dirname(found)) == "config"
    assert open(found).read() == open(ARM0_TABLE).read() or "install" in found
    with pytest.raises(FileNotFoundError, match="tried"):
        resolve_table_path("no_such_table.csv")


def test_arm0_table_loads():
    tables = load_table_file(ARM0_TABLE, 7)
    assert sorted(tables) == [0, 2, 3]               # joints 1, 3 and 4
    assert tables[3].offset(150.0) == pytest.approx(-2.239, abs=0.01)
    c = TorqueCorrection(tables, continuous_joints=[0, 2, 4, 6])
    assert c.tables[0].periodic and c.tables[2].periodic and not c.tables[3].periodic


def test_periodic_table_wraps():
    t = AngleTable((0.0, 100.0, 350.0), (1.0, 5.0, 3.0), periodic=True)
    assert t.offset(355.0) == pytest.approx(2.0)        # halfway from 350 (3.0) to 360 (1.0)
    assert t.offset(-5.0) == pytest.approx(2.0)
    assert t.offset(720.0 + 50.0) == pytest.approx(3.0)
    with pytest.raises(ValueError):
        AngleTable((0.0, 360.0), (1.0, 1.0), periodic=True)


def test_continuous_full_turn_table_becomes_periodic():
    full = AngleTable((0.0, 340.0), (1.0, 3.0))
    part = AngleTable((60.0, 300.0), (1.0, 3.0))
    c = TorqueCorrection({2: full, 3: part, 4: full}, continuous_joints=[2])
    assert c.tables[2].periodic                         # continuous + full turn
    assert not c.tables[3].periodic                     # partial range
    assert not c.tables[4].periodic                     # not a continuous joint


# ── Controller ────────────────────────────────────────────────────────────────

class _Log:
    def __init__(self):
        self.lines = []

    def info(self, m): self.lines.append(m)
    def warn(self, m): self.lines.append(m)
    def error(self, m): self.lines.append(m)


def _make(tmp_path, scale=1.0, table="joint,angle_deg,offset_nm\n4,100,-2.0\n4,200,2.0\n"):
    sdk = FakeSdk()
    sdk.position[3] = 125.0          # table offset -1.0 here
    feedback = []
    log = _Log()
    ctrl = Gen2Controller(
        lambda: sdk,
        ControllerConfig(torque_correction_file=_write(tmp_path, table),
                         torque_correction_scale=scale),
        log, lambda e: None, lambda s: None, feedback.append)
    assert ctrl._connect()
    ctrl.set_torque_command([0.0] * 7)
    return ctrl, sdk, feedback, log


def test_correction_added_to_command_in_torque_mode(tmp_path):
    ctrl, sdk, feedback, log = _make(tmp_path)
    assert any("Torque correction from" in line for line in log.lines)
    ctrl.step()                       # a tick to learn the pose
    assert "send_angular_torque_command" not in sdk.calls      # position mode: nothing sent
    assert feedback[-1].correction_nm == pytest.approx([0, 0, 0, -1.0, 0, 0, 0])
    assert ctrl.enable()[0]
    ctrl.set_torque_command([0.5] * 7)
    ctrl.step()
    assert sdk.last_torque_cmd == pytest.approx([0.5, 0.5, 0.5, -0.5, 0.5, 0.5, 0.5])


def test_correction_scaled_and_still_clamped(tmp_path):
    ctrl, sdk, _, _ = _make(tmp_path, scale=0.5)
    ctrl.step()
    assert ctrl.enable()[0]
    ctrl.set_torque_command([0.0] * 7)
    ctrl.step()
    assert sdk.last_torque_cmd[3] == pytest.approx(-0.5)
    ctrl.set_torque_command([0, 0, 0, -39.8, 0, 0, 0])
    ctrl.step()
    assert sdk.last_torque_cmd[3] == -40.0       # joint 4's limit still applies


def test_no_correction_without_file():
    sdk = FakeSdk()
    sdk.position[3] = 125.0
    feedback = []
    ctrl = Gen2Controller(lambda: sdk, ControllerConfig(), _Log(),
                          lambda e: None, lambda s: None, feedback.append)
    assert ctrl._connect()
    ctrl.set_torque_command([0.0] * 7)
    ctrl.step()
    assert feedback[-1].correction_nm == [0.0] * 7
    assert ctrl.enable()[0]
    ctrl.step()
    assert sdk.last_torque_cmd == [0.0] * 7


def test_bad_scale_or_file_refused(tmp_path):
    with pytest.raises(ValueError, match="torque_correction_scale"):
        ControllerConfig(torque_correction_scale=2.0).validate()
    with pytest.raises(ValueError):
        _make(tmp_path, table="joint,angle_deg,offset_nm\n4,100,1\n")


# ── make_correction_table.py ──────────────────────────────────────────────────

def test_table_builder_averages_up_and_down(tmp_path):
    spec = importlib.util.spec_from_file_location(
        "make_correction_table", os.path.join(HERE, "..", "tools", "make_correction_table.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    hdr = (["target_deg", "direction", "move_status", "still"]
           + [f"q{i}_deg" for i in range(1, 8)] + [f"meas{i}" for i in range(1, 8)]
           + [f"est{i}" for i in range(1, 8)] + [f"meas_std{i}" for i in range(1, 8)])

    def row(t, d, q4, meas4, est4):
        q = [156, 86, 90, q4, 127, 97, 147]
        meas = [0, 0, 0, meas4, 0, 0, 0]
        est = [0, 0, 0, est4, 0, 0, 0]
        return [t, d, "SUCCEEDED", 1] + q + meas + est + [0.0] * 7

    path = tmp_path / "sweep.csv"
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["# payload_assumed", 0, 0, 0, 0])
        w.writerow(hdr)
        w.writerow(row(100, "up", 100.2, -1.0, 0.5))
        w.writerow(row(110, "up", 110.0, 1.0, 0.0))
        w.writerow(row(100, "down", 99.8, -1.2, 0.5))
    _, rows = mod.read_sweep(str(path))
    assert mod.swept_joint(rows) == 4
    table = mod.build(rows, 4)
    assert table[0][:3] == (pytest.approx(100.0), pytest.approx(-1.6), 2)
    assert table[0][3] == pytest.approx(0.2)
    assert table[1][:3] == (pytest.approx(110.0), pytest.approx(1.0), 1)
