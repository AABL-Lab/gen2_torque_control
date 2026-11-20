#!/usr/bin/env python3
"""
Build a torque correction table (gen2_torque_control/torque_correction.py)
from joint_sweep.py output.

For each sweep stop, offset = measured torque - firmware gravity estimate
on the swept joint. Stops at the same target (the up and down passes) are
averaged, at their mean actual angle. The bridge adds this offset to the
joint's command in torque mode, so the joint's sensor ends up where the
firmware's estimate says the true torque should be.

Use a sweep where the swept joint carries little gravity load (for joint 4,
joint_sweep.py's default pose, with joint 4's axis vertical). There the
offset is mostly the angle-dependent sensor error, not a gravity-model
error that would change with pose.

Usage:
    python3 make_correction_table.py SWEEP.csv OUT.csv [--also SWEEP2.csv ...]
        [--joint 4] [--note TEXT]
"""

import argparse
import csv
import datetime
import os
import statistics
import sys

N_JOINTS = 7


def read_sweep(path):
    with open(path, newline="") as f:
        rows = list(csv.reader(f))
    if len(rows) < 3 or rows[1][:2] != ["target_deg", "direction"]:
        sys.exit(f"{path} doesn't look like joint_sweep.py output.")
    hdr = rows[1]
    return rows[0], [dict(zip(hdr, r)) for r in rows[2:]]


def swept_joint(rows) -> int:
    """1-based joint whose angle varies most across the sweep."""
    spans = []
    for j in range(1, N_JOINTS + 1):
        q = [float(r[f"q{j}_deg"]) for r in rows]
        spans.append(max(q) - min(q))
    return spans.index(max(spans)) + 1


def build(rows, joint):
    """[(angle_deg, offset_nm, n, spread_nm)] sorted by angle."""
    by_target = {}
    for r in rows:
        by_target.setdefault(float(r["target_deg"]), []).append(
            (float(r[f"q{joint}_deg"]), float(r[f"meas{joint}"]) - float(r[f"est{joint}"])))
    out = []
    for _, pts in sorted(by_target.items()):
        angle = statistics.fmean(a for a, _ in pts)
        offs = [o for _, o in pts]
        out.append((angle, statistics.fmean(offs), len(offs), max(offs) - min(offs)))
    return sorted(out)


def base_pose(meta):
    """The '# payload_assumed ... base_deg ...' header's base_deg values."""
    return meta[meta.index("base_deg") + 1:] if "base_deg" in meta else None


def merge(joint, sweeps):
    """One table from one or more sweeps of `joint` (path, meta, rows).
    Sweeps of the same joint must share a base pose; prints how far apart
    they are at the targets they share."""
    if len({tuple(base_pose(m) or ()) for _, m, _ in sweeps}) > 1:
        sys.exit(f"Sweeps of joint {joint} use different base poses: "
                 + "; ".join(f"{os.path.basename(p)} {base_pose(m)}" for p, m, _ in sweeps))
    if len(sweeps) > 1:
        per = [{round(a): o for a, o, _, _ in build(rows, joint)} for _, _, rows in sweeps]
        shared = sorted(set(per[0]).intersection(*per[1:]))
        for a in shared:
            offs = [t[a] for t in per]
            print(f"Joint {joint} at {a} deg in every sweep: offsets "
                  f"{', '.join(f'{o:+.3f}' for o in offs)} (spread {max(offs) - min(offs):.3f})")
    return build([r for _, _, rows in sweeps for r in rows], joint)


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sweep")
    ap.add_argument("out")
    ap.add_argument("--joint", type=int, default=0,
                    help="1-based joint (default: the one the sweep moved)")
    ap.add_argument("--note", default="", help="extra comment line for the file header")
    ap.add_argument("--also", action="append", default=[], metavar="SWEEP",
                    help="another sweep to include; repeatable. A second sweep of the same "
                         "joint (e.g. extending its range) must use the same base pose; "
                         "where the two overlap their stops are averaged")
    args = ap.parse_args()

    if args.joint and args.also:
        print(f"--joint {args.joint} applies to every sweep given.")
    by_joint = {}
    for path in [args.sweep] + args.also:
        meta, rows = read_sweep(path)
        joint = args.joint or swept_joint(rows)
        bad = [r for r in rows if r.get("move_status") != "SUCCEEDED" or r.get("still") != "1"]
        if bad:
            print(f"Note: {path}: {len(bad)} stop(s) weren't a clean SUCCEEDED/still -- "
                  "included anyway.")
        by_joint.setdefault(joint, []).append((path, meta, rows))
    tables = []
    for joint, sweeps in by_joint.items():
        tables.append((joint, ", ".join(os.path.basename(p) for p, _, _ in sweeps),
                       sweeps[0][1], merge(joint, sweeps)))
    with open(args.out, "w", newline="") as f:
        f.write("# Torque correction table for gen2_torque_control (torque_correction.py).\n")
        f.write("# Added to the joint's torque command in torque mode.\n")
        f.write("# offset = mean(measured - firmware gravity estimate) per sweep stop.\n")
        for joint, path, meta, table in tables:
            worst = max(s for *_, s in table)
            f.write(f"# Joint {joint}: {path} ({' '.join(meta)}); largest "
                    f"up/down spread {worst:.3f} N*m.\n")
        f.write(f"# Built {datetime.date.today().isoformat()}.\n")
        if args.note:
            f.write(f"# {args.note}\n")
        w = csv.writer(f)
        w.writerow(["joint", "angle_deg", "offset_nm"])
        for joint, _, _, table in sorted(tables):
            for angle, off, _, _ in table:
                w.writerow([joint, f"{angle:.2f}", f"{off:.3f}"])
    for joint, _, _, table in sorted(tables):
        worst = max(s for *_, s in table)
        offs = [o for _, o, _, _ in table]
        print(f"Joint {joint}: {len(table)} points, {table[0][0]:.1f}..{table[-1][0]:.1f} deg, "
              f"offsets {min(offs):+.2f}..{max(offs):+.2f} N*m; largest up/down spread "
              f"{worst:.3f} N*m.")
    print(f"Wrote {args.out}.")


if __name__ == "__main__":
    main()
