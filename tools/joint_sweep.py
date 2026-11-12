#!/usr/bin/env python3
"""
Sweep one joint through a range of angles -- or visit a list of poses
(--poses) -- in POSITION mode, and log at each stop the measured joint
torques and the firmware's gravity estimate.

Runs alongside gen2_torque_node (unlike payload_frame_probe.py, the bridge
stays up): it moves the arm with gen2_torque_control/move_to_joint_angles,
waits for move_status, lets the arm settle, then averages
/gen2/joint_states_lowlevel effort (measured) and
/gen2_torque_control/firmware_gravity_torque (estimate). Measured minus
estimate is the torque the firmware's model gets wrong at that pose.

Safety:
* Refuses to start, and stops, if the bridge reports ENABLED -- torque mode
  is never used here.
* Before moving, checks every pose along the way -- straight joint-space
  lines in 1 deg steps from the current pose through each stop, continuous
  joints the short way -- keeps the wrist, end-effector and an estimated
  gripper tip above --min-height (metres above the base's mounting
  surface), clear of the base column (--min-base-radius) and of the upper
  arm (--min-self-clearance), and inside the URDF's joint limits. It
  doesn't check your surroundings beyond the table the base sits on. The
  firmware's own path between two poses isn't guaranteed to be that
  straight line, so watch the first moves.
* Ctrl-C aborts the current move (gen2_torque_control/abort_move).

The firmware estimate includes whichever gravity payload the arm was last
given (the last enable, or payload_frame_probe's restore). --payload is only
recorded in the CSV so the analysis knows; it doesn't set anything.

Usage:
    python3 joint_sweep.py OUT.csv --poses POSES.csv [--settle-sec 3] [--dry-run]
    python3 joint_sweep.py OUT.csv [--joint 4] [--start 60 --stop 300 --step 10]
        [--base 156 86 90 140 127 97 147] [--one-way] [--settle-sec 1.5]
        [--sample-sec 1.0] [--min-height 0.10] [--payload 0.56 0 0 -0.159]
        [--dry-run]
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from gen2_torque_control.controller import nearest_equivalent_deg  # noqa: E402

N_JOINTS = 7
CONTINUOUS = (0, 2, 4, 6)
DEFAULT_URDF = os.path.expanduser(
    "~/sandbox/src/springcontroller/springcontroller/flat_urdf_files/"
    "gen2_kinova_flat.urdf")
# The vertical-joint-4-axis pose from the 2026-11-11 tests (deg).
DEFAULT_BASE_DEG = [156.0, 86.0, 90.0, 140.0, 127.0, 97.0, 147.0]
# How far past the end-effector frame the real gripper tip might reach (m),
# along its tool axis. Generous for adaptor + 2F-85 on j2s7s300_end_effector.
TIP_REACH_M = 0.08
LIMIT_MARGIN_DEG = 5.0
# Points below this (m above the base mount) must keep --min-base-radius from
# the base's vertical axis: the base column and joint-1/2 housings reach ~0.3 m.
BASE_COLUMN_TOP_M = 0.40
STILL_DEG_S = 0.5
JS_TOPIC = "/gen2/joint_states_lowlevel"
GRAV_TOPIC = "/gen2_torque_control/firmware_gravity_torque"


def sweep_angles(start: float, stop: float, step: float,
                 both_ways: bool) -> list[tuple[float, str]]:
    """[(angle_deg, 'up'|'down')]: start..stop inclusive, then back down."""
    if step <= 0:
        raise ValueError("--step must be > 0")
    n = int(math.floor(abs(stop - start) / step + 1e-9))
    sign = 1.0 if stop >= start else -1.0
    up = [start + sign * i * step for i in range(n + 1)]
    out = [(a, "up") for a in up]
    if both_ways:
        out += [(a, "down") for a in reversed(up[:-1])]
    return out


# ── Pre-flight geometry check (pinocchio, no ROS) ─────────────────────────────

def _q(model, deg):
    import pinocchio as pin
    q = pin.neutral(model)
    for jid in range(1, N_JOINTS + 1):
        j = model.joints[jid]
        a = math.radians(deg[jid - 1])
        if j.nq == 2:
            q[j.idx_q:j.idx_q + 2] = [math.cos(a), math.sin(a)]
        else:
            q[j.idx_q] = a
    return q


def load_model(urdf: str):
    import pinocchio as pin
    full = pin.buildModelFromUrdf(urdf)
    extra = list(range(N_JOINTS + 1, full.njoints))
    return pin.buildReducedModel(full, extra, pin.neutral(full)) if extra else full


def checked_points(model, data, deg) -> dict:
    """{name: world position} of the points the pre-flight keeps clear."""
    import pinocchio as pin
    pin.framesForwardKinematics(model, data, _q(model, deg))
    pts = {f"joint {j}": data.oMi[j].translation for j in range(3, N_JOINTS + 1)}
    for name in ("j2s7s300_end_effector", "j2s7s300_ee_link"):
        if model.existFrame(name):
            M = data.oMf[model.getFrameId(name)]
            pts["end effector"] = M.translation
            pts["gripper tip (est.)"] = M.translation + TIP_REACH_M * M.rotation[:, 2]
            break
    return pts


def lowest_point(model, data, deg) -> tuple[float, str]:
    """Height (m) and name of the lowest checked point at pose deg."""
    name, p = min(checked_points(model, data, deg).items(), key=lambda kv: kv[1][2])
    return float(p[2]), name


def closest_to_base(model, data, deg) -> tuple[float, str]:
    """Horizontal distance (m) from the base's vertical axis, and name, of the
    closest checked point that is low enough to reach the base column."""
    near = [(math.hypot(p[0], p[1]), n) for n, p in checked_points(model, data, deg).items()
            if p[2] < BASE_COLUMN_TOP_M]
    return min(near) if near else (float("inf"), "")


def limit_violations(model, deg) -> list[str]:
    bad = []
    for jid in range(1, N_JOINTS + 1):
        if model.joints[jid].nq == 2:      # continuous
            continue
        i = model.joints[jid].idx_q
        lo, hi = (math.degrees(model.lowerPositionLimit[i]),
                  math.degrees(model.upperPositionLimit[i]))
        if not lo + LIMIT_MARGIN_DEG <= deg[jid - 1] <= hi - LIMIT_MARGIN_DEG:
            bad.append(f"joint {jid} at {deg[jid - 1]:.0f} deg (limits {lo:.0f}..{hi:.0f}, "
                       f"keeping {LIMIT_MARGIN_DEG:.0f} deg margin)")
    return bad


def closest_to_upper_arm(model, data, deg) -> tuple[float, str]:
    """Distance (m), and name, of the wrist/end-effector point closest to the
    upper arm (the segment from joint 2 to joint 4)."""
    import numpy as np
    pts = checked_points(model, data, deg)          # also runs the kinematics
    a, b = data.oMi[2].translation, data.oMi[4].translation
    ab = b - a
    best = (float("inf"), "")
    for name in ("joint 6", "joint 7", "end effector", "gripper tip (est.)"):
        if name not in pts:
            continue
        p = pts[name]
        t = float(np.clip(np.dot(p - a, ab) / np.dot(ab, ab), 0.0, 1.0))
        best = min(best, (float(np.linalg.norm(p - (a + t * ab))), name))
    return best


def executed_path(current_deg, poses, step_deg=1.0):
    """The poses the arm passes through: from current_deg through each pose in
    turn, as straight joint-space lines in steps of at most step_deg, with
    continuous joints (1, 3, 5, 7) taking the short way as the bridge's move
    does. Returns (path, reached) -- reached[i] is pose i as actually
    commanded (continuous joints may differ from the file by 360 deg)."""
    path, reached = [], []
    prev = list(current_deg) if current_deg is not None else list(poses[0])
    for pose in poses:
        target = [nearest_equivalent_deg(t, c) if i in CONTINUOUS else t
                  for i, (t, c) in enumerate(zip(pose, prev))]
        n = max(1, int(math.ceil(max(abs(a - b) for a, b in zip(target, prev)) / step_deg)))
        path += [[c + (t - c) * k / n for c, t in zip(prev, target)] for k in range(n + 1)]
        reached.append(target)
        prev = target
    return path, reached


def preflight(model, current_deg, poses, min_height, min_base_radius=0.15,
              min_self_clearance=0.15):
    """(problems, lowest height, lowest point's name) for moving from
    current_deg through poses in order; problems is empty if it's clear."""
    data = model.createData()
    problems = []
    path, reached = executed_path(current_deg, poses)
    for pose in reached:
        problems += limit_violations(model, pose)
    low, where, at = min((lowest_point(model, data, p) + (p,) for p in path),
                         key=lambda t: t[0])
    if low < min_height:
        problems.append(f"{where} goes down to {low:.3f} m (< --min-height {min_height} m) "
                        f"at pose {[round(x) for x in at]} deg")
    near, nwhere, nat = min((closest_to_base(model, data, p) + (p,) for p in path),
                            key=lambda t: t[0])
    if near < min_base_radius:
        problems.append(f"{nwhere} comes within {near:.3f} m of the base's axis (< "
                        f"--min-base-radius {min_base_radius} m) at pose "
                        f"{[round(x) for x in nat]} deg")
    self_d, swhere, sat = min((closest_to_upper_arm(model, data, p) + (p,) for p in path),
                              key=lambda t: t[0])
    if self_d < min_self_clearance:
        problems.append(f"{swhere} comes within {self_d:.3f} m of the upper arm (< "
                        f"--min-self-clearance {min_self_clearance} m) at pose "
                        f"{[round(x) for x in sat]} deg")
    return problems, low, where


def read_pose_file(path):
    """[(label, [7 angles deg])] from a CSV with a 'label,q1_deg..q7_deg' header
    ('#' comments allowed), as tools/make_pose_list.py writes."""
    out = []
    with open(path, newline="") as f:
        rows = [(n, r) for n, r in enumerate(csv.reader(f), start=1)
                if r and not r[0].lstrip().startswith("#")]
    want = ["label"] + [f"q{i}_deg" for i in range(1, N_JOINTS + 1)]
    if not rows or [c.strip() for c in rows[0][1]] != want:
        sys.exit(f"{path}: first non-comment line must be {','.join(want)}")
    for n, r in rows[1:]:
        try:
            out.append((r[0], [float(x) for x in r[1:N_JOINTS + 1]]))
        except (ValueError, IndexError):
            sys.exit(f"{path}:{n}: bad row {r}")
        if len(out[-1][1]) != N_JOINTS:
            sys.exit(f"{path}:{n}: needs {N_JOINTS} angles")
    if not out:
        sys.exit(f"{path}: no poses")
    return out


# ── ROS side ──────────────────────────────────────────────────────────────────

def run(args) -> None:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray, String
    from std_srvs.srv import Trigger

    joint = args.joint - 1
    if args.poses:
        # (first two CSV columns, pose): pose index and label.
        plan = [((i, label), pose) for i, (label, pose) in enumerate(read_pose_file(args.poses))]
        cols = ["pose", "label"]
    else:
        plan = []
        for angle, direction in sweep_angles(args.start, args.stop, args.step,
                                             not args.one_way):
            p = list(args.base)
            p[joint] = angle
            plan.append(((angle, direction), p))
        cols = ["target_deg", "direction"]
    poses = [p for _, p in plan]

    rclpy.init()
    node = Node("joint_sweep")
    state = {"js": None, "grav": None, "status": None, "move": None}
    samples = {"js": [], "grav": []}
    recording = {"on": False}

    def on_js(msg):
        state["js"] = msg
        if recording["on"]:
            samples["js"].append((list(msg.position), list(msg.velocity), list(msg.effort)))

    def on_grav(msg):
        state["grav"] = msg
        if recording["on"]:
            samples["grav"].append(list(msg.effort))

    node.create_subscription(JointState, JS_TOPIC, on_js, 50)
    node.create_subscription(JointState, GRAV_TOPIC, on_grav, 10)
    node.create_subscription(String, "/gen2_torque_control/status",
                             lambda m: state.__setitem__("status", m.data), 10)
    node.create_subscription(String, "/gen2_torque_control/move_status",
                             lambda m: state.__setitem__("move", m.data), 10)
    move_pub = node.create_publisher(
        Float64MultiArray, "/gen2_torque_control/move_to_joint_angles", 10)
    abort = node.create_client(Trigger, "/gen2_torque_control/abort_move")

    def spin_for(sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    def check_disabled():
        if state["status"] == "ENABLED":
            raise RuntimeError("The bridge reports ENABLED (torque mode). This sweep only "
                               "runs in position mode -- disable torque mode first.")

    try:
        deadline = time.time() + 5.0
        while time.time() < deadline and (state["js"] is None or state["status"] is None
                                          or state["grav"] is None):
            rclpy.spin_once(node, timeout_sec=0.1)
        if state["js"] is None or state["status"] is None:
            sys.exit(f"No {JS_TOPIC} / status from gen2_torque_node -- is the bridge running?")
        if state["grav"] is None:
            sys.exit(f"No {GRAV_TOPIC} -- is the bridge running?")
        check_disabled()
        deadline = time.time() + 5.0
        while move_pub.get_subscription_count() == 0 and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if move_pub.get_subscription_count() == 0:
            sys.exit("gen2_torque_node isn't subscribed to move_to_joint_angles yet.")

        current = [math.degrees(p) for p in state["js"].position[:N_JOINTS]]
        model = load_model(args.urdf)
        problems, low, where = preflight(model, current, poses, args.min_height,
                                         args.min_base_radius, args.min_self_clearance)
        if args.poses:
            print(f"Plan: {len(plan)} poses from {args.poses}.")
        else:
            print(f"Plan: joint {args.joint} through {len(plan)} stops "
                  f"({poses[0][joint]:.0f} -> {max(p[joint] for p in poses):.0f}"
                  f"{'' if args.one_way else ' and back'} deg), other joints at "
                  f"{[round(b) for b in args.base]} deg.")
        print(f"Lowest point along the way: {where} at {low:.3f} m above the base mount.")
        if problems:
            sys.exit("Refusing to move:\n  " + "\n  ".join(problems))
        if args.dry_run:
            print("Dry run: not moving.")
            return

        with open(args.out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["# payload_assumed", *args.payload]
                       + (["poses_file", os.path.basename(args.poses)] if args.poses
                          else ["base_deg", *args.base]))
            w.writerow(cols + ["move_status", "still"]
                       + [f"q{i}_deg" for i in range(1, 8)]
                       + [f"meas{i}" for i in range(1, 8)]
                       + [f"est{i}" for i in range(1, 8)]
                       + [f"meas_std{i}" for i in range(1, 8)])
            print(f"\n{'stop':>16s}  meas-est j1..j7 (N*m)")
            for (key1, key2), pose in plan:
                check_disabled()
                status = None
                for attempt in range(2):
                    state["move"] = None
                    move_pub.publish(Float64MultiArray(data=[math.radians(x) for x in pose]))
                    t_end = time.time() + 60.0
                    while time.time() < t_end:
                        rclpy.spin_once(node, timeout_sec=0.05)
                        check_disabled()
                        m = state["move"]
                        if m and m not in ("IDLE", "MOVING"):
                            break
                    status = state["move"] or "NO_STATUS"
                    if status == "SUCCEEDED":
                        break
                spin_for(args.settle_sec)
                samples["js"].clear()
                samples["grav"].clear()
                recording["on"] = True
                spin_for(args.sample_sec)
                recording["on"] = False
                if not samples["js"] or not samples["grav"]:
                    print(f"{key1!s:>7s} {key2!s:>8s}  no samples -- skipped")
                    continue

                def mean(rows):
                    return [sum(c) / len(c) for c in zip(*rows)]

                pos = [math.degrees(x) for x in mean([s[0] for s in samples["js"]])][:N_JOINTS]
                vmax = max(abs(math.degrees(v)) for s in samples["js"] for v in s[1][:N_JOINTS])
                meas = mean([s[2] for s in samples["js"]])[:N_JOINTS]
                std = [math.sqrt(sum((x - m) ** 2 for x in c) / len(c))
                       for c, m in zip(zip(*[s[2][:N_JOINTS] for s in samples["js"]]), meas)]
                est = mean(samples["grav"])[:N_JOINTS]
                still = vmax < STILL_DEG_S
                w.writerow([key1, key2, status, int(still)] + pos + meas + est + std)
                f.flush()
                diff = [m - e for m, e in zip(meas, est)]
                flag = "" if status == "SUCCEEDED" else f"  [{status}]"
                flag += "" if still else "  [moving while sampled]"
                print(f"{key1!s:>7s} {key2!s:>8s}  "
                      + " ".join(f"{d:6.2f}" for d in diff) + flag)
        print(f"\nWrote {args.out}.")
    except KeyboardInterrupt:
        print("\nInterrupted -- aborting the current move.")
        if abort.wait_for_service(timeout_sec=1.0):
            fut = abort.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, fut, timeout_sec=2.0)
    except RuntimeError as exc:
        print(f"\nStopped: {exc}")
        if abort.wait_for_service(timeout_sec=1.0):
            fut = abort.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, fut, timeout_sec=2.0)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main() -> None:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out", help="CSV to write")
    ap.add_argument("--joint", type=int, default=4, help="1-based joint to sweep")
    ap.add_argument("--start", type=float, default=60.0, help="deg")
    ap.add_argument("--stop", type=float, default=300.0, help="deg")
    ap.add_argument("--step", type=float, default=10.0, help="deg")
    ap.add_argument("--one-way", action="store_true",
                    help="don't sweep back down (the return sweep checks hysteresis)")
    ap.add_argument("--base", type=float, nargs=N_JOINTS, default=DEFAULT_BASE_DEG,
                    metavar="DEG", help="pose for the other joints, deg (Kinova convention)")
    ap.add_argument("--settle-sec", type=float, default=1.5,
                    help="wait after each move before sampling (3 rides out table shake)")
    ap.add_argument("--sample-sec", type=float, default=1.0)
    ap.add_argument("--min-height", type=float, default=0.10,
                    help="lowest any checked point may go, m above the base mount")
    ap.add_argument("--min-base-radius", type=float, default=0.15,
                    help="closest any checked point below 0.4 m may come to the "
                         "base's vertical axis, m")
    ap.add_argument("--min-self-clearance", type=float, default=0.15,
                    help="closest the wrist/gripper may come to the upper arm, m")
    ap.add_argument("--poses", default="",
                    help="visit the poses in this file (tools/make_pose_list.py) instead "
                         "of sweeping one joint")
    ap.add_argument("--payload", type=float, nargs=4, default=[0.56, 0.0, 0.0, -0.159],
                    metavar=("KG", "X", "Y", "Z"),
                    help="payload you believe the firmware has (recorded only)")
    ap.add_argument("--urdf", default=DEFAULT_URDF)
    ap.add_argument("--dry-run", action="store_true",
                    help="check the plan against the bridge's current pose, don't move")
    args = ap.parse_args()
    if not 1 <= args.joint <= N_JOINTS:
        sys.exit(f"--joint is 1..{N_JOINTS}")
    run(args)


if __name__ == "__main__":
    main()
