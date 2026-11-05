#!/usr/bin/env python3
"""
send_joint_goal.py  (ros2 run gen2_torque_control gen2_send_joint_goal ...)
───────────────────────────────────────────────────────────────────────────
Move the Gen2 to a joint target through the FollowJointTrajectory server,
starting from wherever the arm is now: reads the current joint positions,
builds a smooth (minimum-jerk) trajectory to the target, and picks a duration
that keeps every joint at or under --speed-fraction of its speed limit.
Torque control must be disabled (the server runs in position mode).

  # joint 2 down 10 deg, joint 6 up 5 deg, everything else stays put
  ros2 run gen2_torque_control gen2_send_joint_goal --deg --delta 2=-10 6=5

  # absolute target in rad ('-' keeps a joint where it is), over 6 s
  ros2 run gen2_torque_control gen2_send_joint_goal \
      --joints 3.02 1.93 3.15 5.48 3.16 3.31 - --duration 6
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from typing import Optional, Sequence

N_JOINTS = 7
CONTINUOUS = (0, 2, 4, 6)          # j2s7s300 joints 1, 3, 5, 7
MIN_DURATION_S = 1.0
# Peak speed of a minimum-jerk move is 1.875 x (distance / duration).
MIN_JERK_PEAK = 1.875


def nearest_equivalent(target: float, current: float) -> float:
    """target + 2πk closest to current, so a continuous joint takes the short way."""
    return target + 2.0 * math.pi * round((current - target) / (2.0 * math.pi))


def resolve_target(current: Sequence[float], joints: Optional[Sequence[str]],
                   deltas: Sequence[str], degrees: bool) -> list[float]:
    """Absolute target [rad] from --joints values ('-' = keep) and/or 'J=value' deltas."""
    scale = math.radians(1.0) if degrees else 1.0
    target = list(current)
    if joints is not None:
        if len(joints) != N_JOINTS:
            raise ValueError(f"--joints needs {N_JOINTS} values ('-' keeps a joint).")
        for i, v in enumerate(joints):
            if v != "-":
                target[i] = float(v) * scale
    for d in deltas:
        j, _, v = d.partition("=")
        idx = int(j) - 1
        if not 0 <= idx < N_JOINTS or not v:
            raise ValueError(f"Bad --delta {d!r}: use J=value with J in 1..{N_JOINTS}.")
        target[idx] += float(v) * scale
    for i in CONTINUOUS:
        target[i] = nearest_equivalent(target[i], current[i])
    return target


def plan_min_jerk(current: Sequence[float], target: Sequence[float],
                  max_vel_rad_s: Sequence[float], speed_fraction: float = 0.5,
                  duration: Optional[float] = None, rate_hz: float = 10.0):
    """(times, positions, velocities) of a minimum-jerk move, rad and s. With no
    duration, the shortest one keeping every joint at or under speed_fraction
    of its limit (and at least MIN_DURATION_S)."""
    delta = [t - c for t, c in zip(target, current)]
    if duration is None:
        need = max(MIN_JERK_PEAK * abs(d) / (speed_fraction * v)
                   for d, v in zip(delta, max_vel_rad_s))
        duration = max(MIN_DURATION_S, need)
    n = max(2, int(math.ceil(duration * rate_hz)) + 1)
    times, pos, vel = [], [], []
    for k in range(n):
        t = duration * k / (n - 1)
        s = t / duration
        blend = 10 * s**3 - 15 * s**4 + 6 * s**5
        dblend = (30 * s**2 - 60 * s**3 + 30 * s**4) / duration
        times.append(t)
        pos.append([c + blend * d for c, d in zip(current, delta)])
        vel.append([dblend * d for d in delta])
    return times, pos, vel


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--joints", nargs=N_JOINTS, metavar="Q",
                    help="absolute target per joint ('-' keeps the current angle)")
    ap.add_argument("--delta", nargs="+", default=[], metavar="J=V",
                    help="relative moves, e.g. 2=-10 6=5")
    ap.add_argument("--deg", action="store_true", help="--joints/--delta are in degrees")
    ap.add_argument("--duration", type=float, help="seconds (default: from --speed-fraction)")
    ap.add_argument("--speed-fraction", type=float, default=0.5,
                    help="peak joint speed as a fraction of traj_max_vel_deg_s (default 0.5)")
    ap.add_argument("--joint-states", default="/gen2/joint_states_lowlevel")
    ap.add_argument("--action", default="/gen2_arm_controller/follow_joint_trajectory")
    ap.add_argument("--prefix", default="j2s7s300")
    args = ap.parse_args(argv)
    if args.joints is None and not args.delta:
        ap.error("give --joints and/or --delta")
    if not 0.0 < args.speed_fraction <= 1.0:
        ap.error("--speed-fraction must be in (0, 1]")

    import rclpy
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectoryPoint

    from gen2_torque_control.controller import ControllerConfig

    names = [f"{args.prefix}_joint_{i + 1}" for i in range(N_JOINTS)]
    max_vel = [math.radians(v) for v in ControllerConfig().traj_max_vel_deg_s]

    rclpy.init()
    node = rclpy.create_node("gen2_send_joint_goal")
    latest: dict = {}
    node.create_subscription(JointState, args.joint_states,
                             lambda m: latest.update(js=m), 10)
    deadline = time.monotonic() + 3.0
    while "js" not in latest and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    if "js" not in latest:
        print(f"No joint states on {args.joint_states} -- is gen2_torque_control running?",
              file=sys.stderr)
        return 1
    js = latest["js"]
    try:
        current = [js.position[list(js.name).index(n)] for n in names]
        target = resolve_target(current, args.joints, args.delta, args.deg)
    except ValueError as exc:
        print(exc, file=sys.stderr)
        return 1

    times, pos, vel = plan_min_jerk(current, target, max_vel, args.speed_fraction,
                                    args.duration)
    print("current (rad):", [round(q, 3) for q in current])
    print("target  (rad):", [round(q, 3) for q in target])
    print(f"duration {times[-1]:.2f}s, {len(times)} points")

    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = names
    for t, p, v in zip(times, pos, vel):
        goal.trajectory.points.append(JointTrajectoryPoint(
            positions=p, velocities=v,
            time_from_start=Duration(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)))))

    client = ActionClient(node, FollowJointTrajectory, args.action)
    if not client.wait_for_server(timeout_sec=5.0):
        print(f"No action server at {args.action}.", file=sys.stderr)
        return 1
    last_print = [0.0]

    def on_feedback(msg):
        now = time.monotonic()
        if now - last_print[0] >= 1.0:
            err = max(abs(e) for e in msg.feedback.error.positions)
            print(f"  max joint error {math.degrees(err):.2f} deg")
            last_print[0] = now

    gf = client.send_goal_async(goal, feedback_callback=on_feedback)
    rclpy.spin_until_future_complete(node, gf)
    handle = gf.result()
    if not handle.accepted:
        print("Goal rejected (another trajectory running?).", file=sys.stderr)
        return 1
    rf = handle.get_result_async()
    try:
        rclpy.spin_until_future_complete(node, rf)
    except KeyboardInterrupt:
        print("Cancelling...")
        cf = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, cf)
        rclpy.spin_until_future_complete(node, rf)
    res = rf.result()
    status = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}.get(res.status, str(res.status))
    print(f"{status}: error_code {res.result.error_code} {res.result.error_string}")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if res.status == 4 else 2


if __name__ == "__main__":
    sys.exit(main())
