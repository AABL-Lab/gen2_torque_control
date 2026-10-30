"""
fjt_goal.py
───────────
control_msgs/FollowJointTrajectory goal → trajectory.TrajectorySpec. Reads
the message fields only (no ROS imports), so it's testable without a graph.

Tolerance conventions follow joint_trajectory_controller: a JointTolerance
position of 0 means "use the default", a negative one means "don't check";
a zero goal_time_tolerance means "use the default".
"""

from __future__ import annotations

import math
from typing import Optional, Sequence

from gen2_torque_control import trajectory as traj
from gen2_torque_control.trajectory import TrajectorySpec

NO_CHECK_DEG = float("inf")


def _seconds(duration) -> float:
    return duration.sec + duration.nanosec * 1e-9


def _tolerances(tols, joint_names: Sequence[str]) -> list[float]:
    """Per-joint tolerance [deg]; NaN where the goal leaves it to the default."""
    out = [math.nan] * len(joint_names)
    index = {n: i for i, n in enumerate(joint_names)}
    for tol in tols:
        if tol.name in index and tol.position != 0.0:
            out[index[tol.name]] = (NO_CHECK_DEG if tol.position < 0.0
                                    else math.degrees(tol.position))
    return out


def goal_to_spec(goal, joint_names: Sequence[str],
                 default_path_tol_deg: float, default_goal_tol_deg: float,
                 ) -> tuple[Optional[TrajectorySpec], int, str]:
    """(spec, error_code, message); spec is None when the goal is unusable."""
    jt = goal.trajectory
    names = list(jt.joint_names)
    if sorted(names) != sorted(joint_names) or len(set(names)) != len(names):
        return None, traj.INVALID_JOINTS, (
            f"Trajectory joints {names} must be exactly {list(joint_names)}.")
    order = [names.index(n) for n in joint_names]
    if not jt.points:
        return None, traj.INVALID_GOAL, "Trajectory has no points."

    has_vel = all(len(p.velocities) == len(names) for p in jt.points)
    if not has_vel and any(len(p.velocities) not in (0, len(names)) for p in jt.points):
        return None, traj.INVALID_GOAL, "Velocities must be given for every joint or none."
    if any(len(p.positions) != len(names) for p in jt.points):
        return None, traj.INVALID_GOAL, "Every point needs a position for every joint."

    def path(tol_list, default):
        tols = _tolerances(tol_list, joint_names)
        return [default if math.isnan(t) else t for t in tols]

    goal_time = _seconds(goal.goal_time_tolerance)
    spec = TrajectorySpec(
        times=[_seconds(p.time_from_start) for p in jt.points],
        positions_deg=[[math.degrees(p.positions[k]) for k in order] for p in jt.points],
        velocities_deg_s=([[math.degrees(p.velocities[k]) for k in order] for p in jt.points]
                          if has_vel else None),
        path_tol_deg=path(goal.path_tolerance, default_path_tol_deg),
        goal_tol_deg=path(goal.goal_tolerance, default_goal_tol_deg),
        goal_time_tol_s=goal_time if goal_time > 0.0 else None,
    )
    reason = traj.validate(spec, len(joint_names))
    if reason is not None:
        return None, traj.INVALID_GOAL, reason
    return spec, traj.SUCCESSFUL, ""
