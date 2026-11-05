"""FollowJointTrajectory execution: trajectory.py helpers and Gen2Controller's
TRAJECTORY mode, against the fake SDK (no ROS, no arm)."""

import pytest

from fake_sdk import FakeSdk
from gen2_torque_control import trajectory as traj
from gen2_torque_control.controller import ControllerConfig, Gen2Controller, Mode
from gen2_torque_control.trajectory import TrajectorySpec

DT = 0.01
HOME = [180.0] * 7


class ListLog:
    def __init__(self):
        self.lines = []

    def info(self, m): self.lines.append(("info", m))
    def warn(self, m): self.lines.append(("warn", m))
    def error(self, m): self.lines.append(("error", m))


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def make(integrate=True, **cfg):
    sdk = FakeSdk()
    sdk.integrate_dt = DT if integrate else 0.0
    moves, done, fb = [], [], []
    ctrl = Gen2Controller(
        sdk_factory=lambda: sdk, config=ControllerConfig(**cfg), log=ListLog(),
        on_status=lambda e: None, on_move_status=moves.append, on_feedback=lambda f: None,
        on_traj_done=done.append, on_traj_feedback=lambda d, a, e: fb.append((d, a, e)),
    )
    assert ctrl._connect()
    clock = Clock()
    ctrl._now = clock
    ctrl.step()          # first feedback
    return ctrl, sdk, clock, moves, done, fb


def run(ctrl, clock, seconds):
    for _ in range(int(round(seconds / DT))):
        clock.t += DT
        ctrl.step()


def ramp(joint=1, delta=20.0, duration=2.0, start=HOME, velocities=True, n=11):
    """Smooth (cosine-velocity) move of one joint by delta degrees."""
    import math
    times = [duration * k / (n - 1) for k in range(n)]
    pos, vel = [], []
    for t in times:
        s = t / duration
        p = list(start)
        p[joint] = start[joint] + delta * (s - math.sin(2 * math.pi * s) / (2 * math.pi))
        v = [0.0] * 7
        v[joint] = delta / duration * (1 - math.cos(2 * math.pi * s))
        pos.append(p)
        vel.append(v)
    return TrajectorySpec(times=times, positions_deg=pos,
                          velocities_deg_s=vel if velocities else None)


# ── trajectory.py ─────────────────────────────────────────────────────────────

def test_hermite_hits_points_and_velocities():
    spec = TrajectorySpec(times=[0.0, 1.0], positions_deg=[[0.0] * 7, [10.0] * 7],
                          velocities_deg_s=[[0.0] * 7, [5.0] * 7])
    p, v = traj.sample(spec, 0.0)
    assert p == [0.0] * 7 and v == [0.0] * 7
    p, v = traj.sample(spec, 1.0 - 1e-9)
    assert p[0] == pytest.approx(10.0) and v[0] == pytest.approx(5.0, abs=1e-6)
    p, v = traj.sample(spec, 5.0)                 # past the end: hold, zero velocity
    assert p == [10.0] * 7 and v == [0.0] * 7


def test_linear_without_velocities():
    spec = TrajectorySpec(times=[0.0, 2.0], positions_deg=[[0.0] * 7, [10.0] * 7])
    p, v = traj.sample(spec, 0.5)
    assert p[3] == pytest.approx(2.5) and v[3] == pytest.approx(5.0)


@pytest.mark.parametrize("spec,needle", [
    (TrajectorySpec(times=[], positions_deg=[]), "no points"),
    (TrajectorySpec(times=[0.0, 0.0], positions_deg=[HOME, HOME]), "strictly increasing"),
    (TrajectorySpec(times=[0.0], positions_deg=[[1.0] * 6]), "7 joint positions"),
    (TrajectorySpec(times=[0.0], positions_deg=[[float("nan")] * 7]), "NaN"),
    (TrajectorySpec(times=[0.0], positions_deg=[HOME], goal_tol_deg=[1.0]), "goal tolerance"),
])
def test_validate_rejects(spec, needle):
    assert needle in traj.validate(spec, 7)


def test_unwrap_keeps_continuous_joints_from_unwinding():
    # joint 1 currently one turn up (540 = 180 + 360); the plan crosses 0/360
    spec = TrajectorySpec(times=[0.0, 1.0, 2.0],
                          positions_deg=[[180.0] + HOME[1:], [350.0] + HOME[1:],
                                         [10.0] + HOME[1:]])
    out = traj.unwrap(spec, [540.0] + HOME[1:], continuous=[0, 2, 4, 6])
    assert [r[0] for r in out.positions_deg] == [540.0, 710.0, 730.0]


def test_prepend_start_when_first_point_is_late():
    spec = TrajectorySpec(times=[1.0], positions_deg=[[190.0] * 7])
    out = traj.prepend_start(spec, HOME)
    assert out.times == [0.0, 1.0] and out.positions_deg[0] == HOME


# ── controller ────────────────────────────────────────────────────────────────

def test_tracks_and_succeeds():
    ctrl, sdk, clock, moves, done, fb = make()
    ok, msg = ctrl.start_trajectory(ramp())
    assert ok, msg
    assert ctrl._mode is Mode.TRAJECTORY and moves[-1] == "MOVING"
    assert sdk.calls.index("erase_all_trajectories") < sdk.calls.index("set_angular_control")
    worst = 0.0
    for _ in range(300):
        clock.t += DT
        ctrl.step()
        if done:
            break
        if fb:
            worst = max(worst, max(abs(e) for e in fb[-1][2]))
    assert done and done[-1].error_code == traj.SUCCESSFUL
    assert done[-1].move_status == "SUCCEEDED" and moves[-1] == "SUCCEEDED"
    assert worst < 1.0
    assert sdk.position[1] == pytest.approx(200.0, abs=2.0)
    assert sdk.last_velocity_cmd == [0.0] * 7          # stopped on the way out
    assert sdk.calls[-1] != "send_angular_velocity" or sdk.last_velocity_cmd == [0.0] * 7
    assert ctrl._mode is Mode.IDLE


def test_velocity_clamped():
    # The plan itself is within the 5 deg/s limit (peak 3.75), but the arm
    # doesn't move, so the position-error term pushes the command past it.
    ctrl, sdk, clock, _, _, _ = make(integrate=False, traj_max_vel_deg_s=[5.0] * 7,
                                     traj_path_tol_deg=90.0)
    ok, msg = ctrl.start_trajectory(ramp(delta=2.0, duration=1.0))
    assert ok, msg
    peak = 0.0
    for _ in range(90):
        clock.t += DT
        ctrl.step()
        peak = max(peak, max(abs(v) for v in sdk.last_velocity_cmd))
    assert peak == pytest.approx(5.0)       # hit the limit, never above it


def test_too_fast_plan_rejected_with_needed_duration():
    ctrl, sdk, _, _, _, _ = make()
    # ramp()'s cosine-velocity profile peaks at 2 x 40/1 = 80 deg/s on joint 2;
    # limit 36, so it needs at least 80/36 x 1 s = 2.22 s
    ok, msg = ctrl.start_trajectory(ramp(delta=40.0, duration=1.0))
    assert not ok
    assert "joint 2" in msg and "80.0 deg/s" in msg and "36.0 deg/s" in msg
    assert "at least 2.22s" in msg
    assert ctrl._mode is Mode.IDLE and "send_angular_velocity" not in sdk.calls


def test_settles_short_of_target_inside_tolerance():
    """The arm stops ~0.6 deg short (gravity vs. a velocity deadband, like
    joint 2 on hardware): inside the 2 deg tolerance and not moving, so it
    succeeds -- it used to abort on the noisy velocity reading."""

    class DeadbandSdk(FakeSdk):
        def send_angular_velocity(self, v):
            super().send_angular_velocity([0.0 if abs(x) < 3.0 else x for x in v])

    sdk = DeadbandSdk()
    sdk.integrate_dt = DT
    done = []
    ctrl = Gen2Controller(lambda: sdk, ControllerConfig(), ListLog(), lambda e: None,
                          lambda s: None, lambda f: None, on_traj_done=done.append)
    assert ctrl._connect()
    clock = Clock()
    ctrl._now = clock
    ctrl.step()
    assert ctrl.start_trajectory(ramp())[0]
    run(ctrl, clock, 4.0)
    assert done and done[-1].move_status == "SUCCEEDED", done
    assert 0.1 < abs(sdk.position[1] - 200.0) < 2.0       # really did stop short


def test_timeout_message_names_moving_joint():
    class JitterSdk(FakeSdk):
        def get_angular_position(self):
            self._flip = not getattr(self, "_flip", False)
            pos = super().get_angular_position()
            pos[3] += 0.4 if self._flip else -0.4         # joint 4 rattles +/-0.4 deg
            return pos

    sdk = JitterSdk()
    sdk.integrate_dt = DT
    done = []
    ctrl = Gen2Controller(lambda: sdk, ControllerConfig(traj_goal_time_tol_s=0.5), ListLog(),
                          lambda e: None, lambda s: None, lambda f: None,
                          on_traj_done=done.append)
    assert ctrl._connect()
    clock = Clock()
    ctrl._now = clock
    ctrl.step()
    assert ctrl.start_trajectory(ramp())[0]
    run(ctrl, clock, 3.0)
    assert done and done[-1].error_code == traj.GOAL_TOLERANCE_VIOLATED
    assert "still moving" in done[-1].message and "[4]" in done[-1].message
    assert "outside the goal tolerance" not in done[-1].message


def test_rejects_far_start():
    ctrl, sdk, _, _, _, _ = make()
    ok, msg = ctrl.start_trajectory(ramp(start=[190.0] + HOME[1:]))
    assert not ok and "joint 1" in msg
    assert ctrl._mode is Mode.IDLE and "send_angular_velocity" not in sdk.calls


def test_rejects_when_not_idle():
    ctrl, _, _, _, _, _ = make()
    ctrl.set_torque_command([0.0] * 7)
    assert ctrl.enable()[0]
    ok, msg = ctrl.start_trajectory(ramp())
    assert not ok and "TORQUE" in msg


def test_enable_disable_and_move_refused_while_running():
    ctrl, _, _, _, _, _ = make()
    assert ctrl.start_trajectory(ramp())[0]
    ctrl.set_torque_command([0.0] * 7)
    assert not ctrl.enable()[0]
    assert not ctrl.disable()[0]
    assert not ctrl.request_move([3.14] * 7)[0]
    assert not ctrl.start_trajectory(ramp())[0]


def test_path_tolerance_abort_when_arm_does_not_move():
    ctrl, sdk, clock, moves, done, _ = make(integrate=False)
    assert ctrl.start_trajectory(ramp(delta=30.0, duration=2.0))[0]
    run(ctrl, clock, 2.0)
    assert done and done[-1].error_code == traj.PATH_TOLERANCE_VIOLATED
    assert "joint(s) [2]" in done[-1].message
    assert moves[-1] == "ABORTED" and ctrl._mode is Mode.IDLE
    assert sdk.last_velocity_cmd == [0.0] * 7


def test_goal_tolerance_timeout():
    # The arm lags behind but stays inside path tolerance; it never settles.
    ctrl, sdk, clock, _, done, _ = make(integrate=False, traj_path_tol_deg=50.0,
                                        traj_goal_time_tol_s=0.3)
    assert ctrl.start_trajectory(ramp(delta=20.0, duration=2.0))[0]
    run(ctrl, clock, 2.5)
    assert done and done[-1].error_code == traj.GOAL_TOLERANCE_VIOLATED
    assert "outside the goal tolerance" in done[-1].message and "[2]" in done[-1].message


def test_cancel_stops_and_reports_aborted():
    ctrl, sdk, clock, moves, done, _ = make()
    ctrl.start_trajectory(ramp())
    run(ctrl, clock, 0.5)
    assert ctrl.cancel_trajectory()
    ctrl.step()
    assert done and done[-1].move_status == "ABORTED" and "cancelled" in done[-1].message
    assert sdk.last_velocity_cmd == [0.0] * 7 and sdk.calls[-1] != "send_angular_velocity"
    assert ctrl._mode is Mode.IDLE and not ctrl.cancel_trajectory()


def test_abort_move_cancels_trajectory():
    ctrl, _, clock, _, done, _ = make()
    ctrl.start_trajectory(ramp())
    run(ctrl, clock, 0.2)
    ok, msg = ctrl.abort_move()
    assert ok and "cancelled" in msg
    ctrl.step()
    assert done and done[-1].move_status == "ABORTED"


def test_disconnect_aborts_without_sdk_calls():
    ctrl, sdk, clock, _, done, _ = make()
    ctrl.start_trajectory(ramp())
    run(ctrl, clock, 0.2)
    n_calls = len(sdk.calls)
    ctrl._ever_connected = False      # skip the position-mode restore call
    ctrl._mark_disconnected("test")
    assert done and done[-1].error_code == traj.PATH_TOLERANCE_VIOLATED
    assert "connection lost" in done[-1].message
    assert ctrl._mode is Mode.IDLE
    assert "send_angular_velocity" not in sdk.calls[n_calls:]


def test_late_first_point_starts_from_current_pose():
    ctrl, _, clock, _, done, _ = make()
    spec = TrajectorySpec(times=[1.0], positions_deg=[[180.0, 190.0] + HOME[2:]])
    ok, msg = ctrl.start_trajectory(spec)
    assert ok, msg
    run(ctrl, clock, 3.0)
    assert done and done[-1].move_status == "SUCCEEDED"
