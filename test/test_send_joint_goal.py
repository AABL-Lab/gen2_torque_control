"""gen2_send_joint_goal's target resolution and planning (no ROS)."""

import math

import pytest

from gen2_torque_control import trajectory as traj
from gen2_torque_control.controller import ControllerConfig
from gen2_torque_control.send_joint_goal import (
    MIN_DURATION_S, plan_min_jerk, resolve_target,
)
from gen2_torque_control.trajectory import TrajectorySpec

CURRENT = [3.0, 1.9, 3.1, 5.4, 3.1, 3.3, 3.0]
LIMITS = [math.radians(v) for v in ControllerConfig().traj_max_vel_deg_s]


def test_delta_in_degrees_keeps_other_joints():
    target = resolve_target(CURRENT, None, ["2=-10", "6=5"], degrees=True)
    assert target[1] == pytest.approx(1.9 - math.radians(10))
    assert target[5] == pytest.approx(3.3 + math.radians(5))
    assert [target[i] for i in (0, 2, 3, 4, 6)] == [CURRENT[i] for i in (0, 2, 3, 4, 6)]


def test_absolute_with_keep_and_short_way_round():
    joints = ["-", "2.0", "-", "-", "-", "-", str(3.0 - 2 * math.pi + 0.1)]
    target = resolve_target(CURRENT, joints, [], degrees=False)
    assert target[0] == CURRENT[0] and target[1] == 2.0
    assert target[6] == pytest.approx(3.1)          # continuous joint 7: not a full turn


@pytest.mark.parametrize("bad", [["8=1"], ["2"], ["x=1"]])
def test_bad_delta(bad):
    with pytest.raises(ValueError):
        resolve_target(CURRENT, None, bad, degrees=False)


def test_auto_duration_respects_speed_fraction():
    target = list(CURRENT)
    target[1] -= 0.8
    target[4] += 0.5
    times, pos, vel = plan_min_jerk(CURRENT, target, LIMITS, speed_fraction=0.5)
    assert pos[0] == CURRENT and pos[-1] == pytest.approx(target)
    for j in range(7):
        assert max(abs(v[j]) for v in vel) <= 0.5 * LIMITS[j] + 1e-9
    # and the server's own check agrees it isn't too fast
    spec = TrajectorySpec(times=times,
                          positions_deg=[[math.degrees(x) for x in p] for p in pos],
                          velocities_deg_s=[[math.degrees(x) for x in v] for v in vel])
    peaks = traj.peak_speeds(spec)
    assert all(p <= lim for p, lim in zip(peaks, ControllerConfig().traj_max_vel_deg_s))


def test_tiny_move_gets_minimum_duration():
    target = list(CURRENT)
    target[0] += 0.001
    times, _, _ = plan_min_jerk(CURRENT, target, LIMITS)
    assert times[-1] == pytest.approx(MIN_DURATION_S)


def test_explicit_duration():
    target = list(CURRENT)
    target[0] += 0.2
    times, _, _ = plan_min_jerk(CURRENT, target, LIMITS, duration=6.0)
    assert times[-1] == pytest.approx(6.0) and times[0] == 0.0
