"""joint_sweep's plan and pre-flight checks (no ROS, no arm)."""

import importlib.util
import os

import pytest

pytest.importorskip("pinocchio")

TOOLS = os.path.join(os.path.dirname(__file__), "..", "tools")
spec = importlib.util.spec_from_file_location("joint_sweep", os.path.join(TOOLS, "joint_sweep.py"))
sweep = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sweep)

pytestmark = pytest.mark.skipif(not os.path.isfile(sweep.DEFAULT_URDF),
                                reason="springcontroller URDF not found")
# Where the arm was left after the 2026-11-11 drift test (deg).
CURRENT = [157, 86, 154, 268, -232, 96, 147]


def _poses(start, stop, base=sweep.DEFAULT_BASE_DEG, joint=3):
    out = []
    for a, _ in sweep.sweep_angles(start, stop, 10, True):
        p = list(base)
        p[joint] = a
        out.append(p)
    return out


@pytest.fixture(scope="module")
def model():
    return sweep.load_model(sweep.DEFAULT_URDF)


def test_sweep_angles_up_and_back():
    assert sweep.sweep_angles(60, 90, 10, True) == [
        (60, "up"), (70, "up"), (80, "up"), (90, "up"),
        (80, "down"), (70, "down"), (60, "down")]
    assert sweep.sweep_angles(90, 60, 15, False) == [(90, "up"), (75, "up"), (60, "up")]
    with pytest.raises(ValueError):
        sweep.sweep_angles(0, 10, 0, True)


def test_default_flat_sweep_is_clear(model):
    problems, low, _ = sweep.preflight(model, CURRENT, _poses(60, 300), 0.10)
    assert problems == []
    assert low > 0.10


def test_joint_limits_refused(model):
    problems, _, _ = sweep.preflight(model, CURRENT, _poses(20, 300), 0.10)
    assert any("joint 4 at 20 deg" in p for p in problems)


def test_low_path_refused(model):
    loaded = [156, 86, 121, 140, 127, 97, 147]
    problems, _, _ = sweep.preflight(model, CURRENT, _poses(60, 300, loaded), 0.10)
    assert any("goes down to" in p for p in problems)


def test_base_column_refused(model):
    problems, _, _ = sweep.preflight(model, CURRENT, _poses(60, 300), 0.10,
                                     min_base_radius=0.30)
    assert any("of the base's axis" in p for p in problems)


def test_executed_path_short_way_and_steps():
    path, reached = sweep.executed_path([0, 0, 350, 0, 0, 0, 0], [[0, 0, 10, 5, 0, 0, 0]])
    assert reached == [[0, 0, 370, 5, 0, 0, 0]]          # joint 3 goes +20, not -340
    assert max(abs(a - b) for p, q in zip(path, path[1:]) for a, b in zip(p, q)) <= 1.0


def test_self_clearance_refused(model):
    # Joint 4 folded back with joint 6 bent toward the arm: gripper on the upper arm.
    folded = [156, 230, 180, 40, 180, 90, 180]
    problems, _, _ = sweep.preflight(model, None, [folded], 0.0, min_base_radius=0.0)
    assert any("upper arm" in p for p in problems)


def test_pose_file_roundtrip_and_generator(model, tmp_path):
    import argparse
    spec2 = importlib.util.spec_from_file_location(
        "make_pose_list", os.path.join(TOOLS, "make_pose_list.py"))
    mp = importlib.util.module_from_spec(spec2)
    spec2.loader.exec_module(mp)
    a = argparse.Namespace(n=8, seed=3, j1=156.0, holdout_every=4, min_height=0.10,
                           min_base_radius=0.15, min_self_clearance=0.15)
    labeled = mp.generate(model, a)
    tags = [t for t, _ in labeled]
    assert tags[0] == "candle_start" and tags[-1] == "candle_end"
    assert tags.count("holdout") == 2 and sum(t.startswith("repeat_of_") for t in tags) == 2
    poses = [p for _, p in labeled]
    assert sweep.preflight(model, poses[0], poses, 0.10)[0] == []
    rank, cond = mp.excitation(model, labeled)
    assert rank == 12 and cond < 50
    f = tmp_path / "poses.csv"
    f.write_text("# c\nlabel," + ",".join(f"q{i}_deg" for i in range(1, 8)) + "\n"
                 + "".join(t + "," + ",".join(str(x) for x in p) + "\n" for t, p in labeled))
    assert sweep.read_pose_file(str(f)) == [(t, [float(x) for x in p]) for t, p in labeled]
