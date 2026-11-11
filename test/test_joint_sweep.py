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
    problems, low, _ = sweep.preflight(model, CURRENT, _poses(60, 300), 3, 0.10)
    assert problems == []
    assert low > 0.10


def test_joint_limits_refused(model):
    problems, _, _ = sweep.preflight(model, CURRENT, _poses(20, 300), 3, 0.10)
    assert any("joint 4 at 20 deg" in p for p in problems)


def test_low_path_refused(model):
    loaded = [156, 86, 121, 140, 127, 97, 147]
    problems, _, _ = sweep.preflight(model, CURRENT, _poses(60, 300, loaded), 3, 0.10)
    assert any("goes down to" in p for p in problems)


def test_base_column_refused(model):
    problems, _, _ = sweep.preflight(model, CURRENT, _poses(60, 300), 3, 0.10,
                                     min_base_radius=0.30)
    assert any("of the base's axis" in p for p in problems)
