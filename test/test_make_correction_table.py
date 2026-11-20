"""make_correction_table.py: building and merging sweeps (no ROS, no arm)."""

import csv
import importlib.util
import os

import pytest

HERE = os.path.dirname(__file__)
spec = importlib.util.spec_from_file_location(
    "make_correction_table", os.path.join(HERE, "..", "tools", "make_correction_table.py"))
mct = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mct)

HDR = (["target_deg", "direction", "move_status", "still"]
       + [f"q{j}_deg" for j in range(1, 8)] + [f"meas{j}" for j in range(1, 8)]
       + [f"est{j}" for j in range(1, 8)])


def _sweep(path, targets, offset, base=(156, 86, 90, 140, 127, 97, 147)):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["# payload_assumed", 0.56, 0, 0, -0.159, "base_deg", *base])
        w.writerow(HDR)
        for t in targets:
            for d in ("up", "down"):
                q = list(base)
                q[3] = t
                meas = [0.0] * 7
                meas[3] = offset(t)
                w.writerow([t, d, "SUCCEEDED", 1, *q, *meas, *([0.0] * 7)])
    return str(path)


def test_merges_two_sweeps_of_one_joint(tmp_path, monkeypatch, capsys):
    a = _sweep(tmp_path / "a.csv", [60, 70, 80, 290, 300], lambda t: -t / 1000)
    b = _sweep(tmp_path / "b.csv", [290, 300, 310, 320], lambda t: -t / 1000 - 0.02)
    out = tmp_path / "t.csv"
    monkeypatch.setattr("sys.argv", ["x", a, str(out), "--also", b])
    mct.main()
    rows = [r for r in csv.reader(open(out)) if r and not r[0].startswith("#")][1:]
    got = {round(float(r[1])): float(r[2]) for r in rows}
    assert sorted(got) == [60, 70, 80, 290, 300, 310, 320]
    assert got[290] == pytest.approx(-0.30)       # overlap: both sweeps averaged
    assert got[320] == pytest.approx(-0.34)
    assert "at 290 deg in every sweep" in capsys.readouterr().out


def test_refuses_same_joint_from_different_base_poses(tmp_path, monkeypatch):
    a = _sweep(tmp_path / "a.csv", [60, 70], lambda t: 0.0)
    b = _sweep(tmp_path / "b.csv", [80, 90], lambda t: 0.0, base=(156, 180, 180, 180, 180, 180, 180))
    monkeypatch.setattr("sys.argv", ["x", a, str(tmp_path / "t.csv"), "--also", b])
    with pytest.raises(SystemExit, match="different base poses"):
        mct.main()
