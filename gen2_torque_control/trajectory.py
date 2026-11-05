"""
trajectory.py
─────────────
ROS-free pieces of FollowJointTrajectory execution: the goal as plain lists,
validation, continuous-joint unwrapping, and time sampling. controller.py
tracks a sampled trajectory with velocity commands; the node converts
control_msgs goals to and from these types.

Units are the SDK's own: degrees, degrees/s, seconds from trajectory start.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Optional, Sequence

# control_msgs/action/FollowJointTrajectory Result.error_code values, so the
# node can pass them straight through without importing control_msgs here.
SUCCESSFUL = 0
INVALID_GOAL = -1
INVALID_JOINTS = -2
PATH_TOLERANCE_VIOLATED = -4
GOAL_TOLERANCE_VIOLATED = -5


@dataclass
class TrajectorySpec:
    times: list[float]                    # s from start, strictly increasing
    positions_deg: list[list[float]]      # one row per point, n_joints each
    velocities_deg_s: Optional[list[list[float]]] = None  # None: linear interpolation
    path_tol_deg: list[float] = field(default_factory=list)   # per joint; empty: config default
    goal_tol_deg: list[float] = field(default_factory=list)   # per joint; empty: config default
    goal_time_tol_s: Optional[float] = None                   # None: config default

    @property
    def duration(self) -> float:
        return self.times[-1]


@dataclass
class TrajectoryOutcome:
    error_code: int
    move_status: str    # the existing move_status vocabulary: SUCCEEDED / ABORTED
    message: str


def validate(spec: TrajectorySpec, n_joints: int) -> Optional[str]:
    """Reason the spec can't be executed, or None if it's fine."""
    if not spec.times:
        return "Trajectory has no points."
    if len(spec.positions_deg) != len(spec.times):
        return "Every trajectory point needs positions."
    if any(len(p) != n_joints for p in spec.positions_deg):
        return f"Every point needs {n_joints} joint positions."
    if spec.velocities_deg_s is not None and (
            len(spec.velocities_deg_s) != len(spec.times)
            or any(len(v) != n_joints for v in spec.velocities_deg_s)):
        return "Velocities must be given for every point and joint, or for none."
    if spec.times[0] < 0.0:
        return "time_from_start must not be negative."
    if any(b <= a for a, b in zip(spec.times, spec.times[1:])):
        return "time_from_start must be strictly increasing."
    values = [x for row in spec.positions_deg for x in row]
    if spec.velocities_deg_s is not None:
        values += [x for row in spec.velocities_deg_s for x in row]
    if not all(math.isfinite(x) for x in values):
        return "Trajectory contains NaN or infinite values."
    for name, tol in (("path", spec.path_tol_deg), ("goal", spec.goal_tol_deg)):
        if tol and len(tol) != n_joints:
            return f"{name} tolerance needs {n_joints} entries."
    return None


def _nearest(target: float, current: float) -> float:
    return target + 360.0 * round((current - target) / 360.0)


def unwrap(spec: TrajectorySpec, current_deg: Sequence[float],
           continuous: Sequence[int]) -> TrajectorySpec:
    """Shift each continuous joint's column by whole turns so that point 0
    is the equivalent nearest the current angle and no step between points
    is more than half a turn -- a continuous joint never unwinds."""
    rows = [list(r) for r in spec.positions_deg]
    for j in continuous:
        prev = current_deg[j]
        for r in rows:
            r[j] = _nearest(r[j], prev)
            prev = r[j]
    return replace(spec, positions_deg=rows)


def prepend_start(spec: TrajectorySpec, current_deg: Sequence[float]) -> TrajectorySpec:
    """A goal whose first point is later than t=0 starts from wherever the
    arm is now (joint_trajectory_controller does the same)."""
    if spec.times[0] <= 0.0:
        return spec
    vel = None
    if spec.velocities_deg_s is not None:
        vel = [[0.0] * len(current_deg)] + [list(v) for v in spec.velocities_deg_s]
    return replace(
        spec,
        times=[0.0] + list(spec.times),
        positions_deg=[list(current_deg)] + [list(p) for p in spec.positions_deg],
        velocities_deg_s=vel,
    )


def peak_speeds(spec: TrajectorySpec, dt: float = 0.01) -> list[float]:
    """Each joint's largest |planned velocity| [deg/s], from the interpolated
    trajectory (so Hermite overshoot between points counts too)."""
    n = len(spec.positions_deg[0])
    peak = [0.0] * n
    steps = max(1, int(math.ceil(spec.duration / dt)))
    for k in range(steps + 1):
        _, vel = sample(spec, min(k * dt, spec.duration - 1e-9))
        peak = [max(p, abs(v)) for p, v in zip(peak, vel)]
    return peak


def sample(spec: TrajectorySpec, t: float) -> tuple[list[float], list[float]]:
    """Desired (position, velocity) at time t. Cubic Hermite between points
    when velocities are given, linear otherwise; holds the last point (zero
    velocity) after the end and the first point before the start."""
    times = spec.times
    n = len(spec.positions_deg[0])
    if t <= times[0]:
        return list(spec.positions_deg[0]), [0.0] * n
    if t >= times[-1]:
        return list(spec.positions_deg[-1]), [0.0] * n
    k = max(i for i in range(len(times) - 1) if times[i] <= t)
    t0, t1 = times[k], times[k + 1]
    h = t1 - t0
    s = (t - t0) / h
    p0, p1 = spec.positions_deg[k], spec.positions_deg[k + 1]
    if spec.velocities_deg_s is None:
        return ([a + (b - a) * s for a, b in zip(p0, p1)],
                [(b - a) / h for a, b in zip(p0, p1)])
    v0, v1 = spec.velocities_deg_s[k], spec.velocities_deg_s[k + 1]
    s2, s3 = s * s, s * s * s
    h00, h10, h01, h11 = 2 * s3 - 3 * s2 + 1, s3 - 2 * s2 + s, -2 * s3 + 3 * s2, s3 - s2
    d00, d10, d01, d11 = 6 * s2 - 6 * s, 3 * s2 - 4 * s + 1, -6 * s2 + 6 * s, 3 * s2 - 2 * s
    pos = [h00 * a + h10 * h * va + h01 * b + h11 * h * vb
           for a, b, va, vb in zip(p0, p1, v0, v1)]
    vel = [(d00 * a + d10 * h * va + d01 * b + d11 * h * vb) / h
           for a, b, va, vb in zip(p0, p1, v0, v1)]
    return pos, vel
