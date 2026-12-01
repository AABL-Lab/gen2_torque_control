#!/usr/bin/env python3
"""
Generate a list of varied, pre-flight-checked poses for joint_sweep.py
--poses, for identifying a gravity model (firmware OPTIMAL parameters or a
pinocchio model).

Poses are random within the joint ranges below, with joint 1 fixed (it
carries no gravity torque, so turning it adds nothing but risk). Each one,
and the straight joint-space path to it from the previous pose, must pass
joint_sweep.preflight: height above the base mount, base-column and
upper-arm clearance, joint limits. Poses are ordered greedily by the
longest single-joint move, to keep moves short.

The list starts and ends at candle (sensor-drift check), marks every
--holdout-every'th pose 'holdout' (scored, never fitted), and revisits two
poses at the end ('repeat_of_N') to check repeatability.

It also reports how well the poses excite the gravity model: the rank and
condition number of pinocchio's gravity regressor stacked over the fit
poses (joints 2-6), and the estimated run time.

Usage:
    python3 make_pose_list.py OUT.csv [--n 36] [--seed 1] [--j1 156]
        [--holdout-every 4] [--min-height 0.10] [--min-base-radius 0.15]
        [--min-self-clearance 0.15] [--range J LO HI ...]
"""

import argparse
import os
import random
import sys

sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import joint_sweep as js  # noqa: E402

CANDLE = [180.0] * 7
# Sampling ranges (deg, Kinova convention). Joint 4 stays inside the arm -0
# ripple table (60..325 since 2026-11-20) so every pose is correctable.
RANGES = {1: (0, 360), 2: (100, 260), 3: (0, 360), 4: (65, 295),
          5: (0, 360), 6: (75, 285), 7: (0, 360)}
SPEED_DEG_S = (10.0, 20.0)   # bridge move_speed_deg_s: joints 1-3, joints 4-7


def move_sec(a, b) -> float:
    d = [abs(x - y) for x, y in zip(a, b)]
    return max(max(d[:3]) / SPEED_DEG_S[0], max(d[3:]) / SPEED_DEG_S[1])


def short_way(target, prev):
    return [js.nearest_equivalent_deg(t, p) if i in js.CONTINUOUS else t
            for i, (t, p) in enumerate(zip(target, prev))]


def clear(model, a, b, args) -> bool:
    problems, _, _ = js.preflight(model, a, [b], args.min_height, args.min_base_radius,
                                  args.min_self_clearance)
    return not problems


def sample_pose(rng, j1, ranges=None):
    """ranges: {joint: [(lo, hi), ...]} -- a joint with several intervals is
    sampled uniformly over their union. Defaults to RANGES."""
    ranges = ranges or {j: [r] for j, r in RANGES.items()}
    p = []
    for i in range(1, 8):
        iv = ranges[i]
        x = rng.uniform(0.0, sum(hi - lo for lo, hi in iv))
        for lo, hi in iv:
            if x <= hi - lo:
                p.append(lo + x)
                break
            x -= hi - lo
    p[0] = j1
    return [round(x, 1) for x in p]


def parse_ranges(specs):
    """--range J LO HI (repeatable; repeating a joint gives a union) over RANGES."""
    ranges = {j: [r] for j, r in RANGES.items()}
    given = {}
    for j, lo, hi in specs:
        j = int(j)
        if not 2 <= j <= 7 or not lo < hi:
            sys.exit(f"--range {j} {lo} {hi}: joint must be 2..7 and LO < HI.")
        given.setdefault(j, []).append((lo, hi))
    ranges.update(given)
    return ranges


def generate(model, args):
    rng = random.Random(args.seed)
    pool = []
    tries = 0
    while len(pool) < args.n and tries < 200 * args.n:
        tries += 1
        p = sample_pose(rng, args.j1, getattr(args, "ranges", None))
        if clear(model, None, p, args):
            pool.append(p)
    if len(pool) < args.n:
        sys.exit(f"Only found {len(pool)} clear poses in {tries} tries; relax the limits.")
    start = list(CANDLE)
    start[0] = args.j1
    order, prev = [], start
    while pool:
        ranked = sorted(pool, key=lambda p: move_sec(prev, short_way(p, prev)))
        for p in ranked:
            if clear(model, prev, p, args):
                break
        else:
            sys.exit("No clear path from the current pose to any remaining pose.")
        pool.remove(p)
        p = short_way(p, prev)
        order.append(p)
        prev = p
    labeled = [("candle_start", start)]
    for i, p in enumerate(order):
        tag = "holdout" if args.holdout_every and (i + 1) % args.holdout_every == 0 else "fit"
        labeled.append((tag, p))
    for k in (1, len(order) // 2):
        labeled.append((f"repeat_of_{k}", order[k - 1]))
    labeled.append(("candle_end", start))
    return labeled


def excitation(model, labeled):
    import numpy as np
    import pinocchio as pin
    data = model.createData()
    rows = []
    for tag, p in labeled:
        if tag != "fit":
            continue
        q = js._q(model, p)
        Y = pin.computeJointTorqueRegressor(model, data, q, np.zeros(model.nv), np.zeros(model.nv))
        rows.append(Y[1:6, 10:])           # joints 2-6; link 1 can't show in their gravity
    Y = np.vstack(rows)
    sv = np.linalg.svd(Y, compute_uv=False)
    tol = sv[0] * 1e-8
    rank = int((sv > tol).sum())
    return rank, sv[0] / sv[rank - 1]


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("--n", type=int, default=36, help="random poses (plus candles and repeats)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--j1", type=float, default=156.0,
                    help="fixed joint 1 angle, deg (156: the direction used so far)")
    ap.add_argument("--holdout-every", type=int, default=4)
    ap.add_argument("--min-height", type=float, default=0.10)
    ap.add_argument("--min-base-radius", type=float, default=0.15)
    ap.add_argument("--min-self-clearance", type=float, default=0.15)
    ap.add_argument("--settle-sec", type=float, default=3.0, help="for the time estimate")
    ap.add_argument("--range", type=float, nargs=3, action="append", default=[],
                    metavar=("J", "LO", "HI"),
                    help="sample joint J (2..7) in LO..HI deg instead of the default; repeat "
                         "a joint for a union of intervals, e.g. to target a region the "
                         "first list missed")
    ap.add_argument("--urdf", default=js.DEFAULT_URDF)
    args = ap.parse_args()
    args.ranges = parse_ranges(args.range)

    model = js.load_model(args.urdf)
    labeled = generate(model, args)
    problems, low, where = js.preflight(model, labeled[0][1], [p for _, p in labeled],
                                        args.min_height, args.min_base_radius,
                                        args.min_self_clearance)
    if problems:
        sys.exit("Generated list fails the pre-flight (bug):\n  " + "\n  ".join(problems))
    rank, cond = excitation(model, labeled)
    secs = sum(move_sec(a, b) + args.settle_sec + 1.0
               for (_, a), (_, b) in zip(labeled, labeled[1:]))
    with open(args.out, "w") as f:
        rng_txt = "".join(f" --range {int(j)} {lo:g} {hi:g}" for j, lo, hi in getattr(args, "range", []))
        f.write(f"# Poses for joint_sweep.py --poses; make_pose_list.py --n {args.n} "
                f"--seed {args.seed} --j1 {args.j1}{rng_txt}\n")
        f.write(f"# Lowest point on the path {low:.3f} m ({where}); gravity regressor rank "
                f"{rank}, condition {cond:.0f} over the fit poses.\n")
        f.write("label," + ",".join(f"q{i}_deg" for i in range(1, 8)) + "\n")
        for tag, p in labeled:
            f.write(tag + "," + ",".join(f"{x:.1f}" for x in p) + "\n")
    n_fit = sum(t == "fit" for t, _ in labeled)
    n_hold = sum(t == "holdout" for t, _ in labeled)
    print(f"{len(labeled)} stops ({n_fit} fit, {n_hold} holdout, 2 repeats, candle at both "
          f"ends). Lowest point {low:.3f} m ({where}). Gravity regressor rank {rank}, "
          f"condition {cond:.0f}. Estimated run {secs / 60:.1f} min at "
          f"--settle-sec {args.settle_sec}. Wrote {args.out}.")


if __name__ == "__main__":
    main()
