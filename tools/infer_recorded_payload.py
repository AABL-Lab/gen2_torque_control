#!/usr/bin/env python3
"""
Work out which gravity payload the firmware held while a pose-list sweep was
recorded, from a payload_frame_probe.py record taken later at one of its
poses.

The probe's 'zero' reading is the firmware's estimate with payload 0 at that
pose; the sweep's estimate there includes whatever payload it held. The
difference is that payload's torque, which is linear in (m, m*cz) for a mass
on the payload frame's z axis (cx = cy = 0, as the bridge uses) -- solved
by least squares over joints 2-6. Use a pose where the payload makes a big
difference (e.g. gravity_s1 pose 15).

The arm never stops exactly where it did during the sweep (moves finish
within 2 deg), and near a loaded pose a fraction of a degree changes the
gravity torque by tenths of a N*m. So the change in gravity torque between
the two poses, from the URDF model, is subtracted first; the firmware's
model is close enough to the URDF's that the leftover error is small.

Usage:
    python3 infer_recorded_payload.py SWEEP.csv PROBE.jsonl
"""

import argparse
import importlib.util
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location(
    "fit_gravity_correction", os.path.join(HERE, "fit_gravity_correction.py"))
fitmod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fitmod)
gc = fitmod.gc

MATCH_DEG = 1.5     # probe pose within this of a sweep pose (every joint, mod 360)


def angle_gap(a, b):
    return max(abs((x - y + 180.0) % 360.0 - 180.0) for x, y in zip(a, b))


def infer(model, data, sweep_rows, probe_entries, joints=(2, 3, 4, 5, 6)):
    """[(probe index, sweep row index, gap deg, m, cz, rms resid, diff, pose term)]."""
    import pinocchio as pin
    jm = [j - 1 for j in joints]
    out = []
    for k, e in enumerate(probe_entries):
        zero = {v["name"]: v for v in e["variants"]}["zero"]
        q = zero["position_deg"]
        gaps = [angle_gap(q, r["q"]) for r in sweep_rows]
        i = int(np.argmin(gaps))
        qs = sweep_rows[i]["q"]
        pose_term = (pin.computeGeneralizedGravity(model, data, gc.q_from_deg(model, qs, 7))
                     - pin.computeGeneralizedGravity(model, data, gc.q_from_deg(model, q, 7)))[jm]
        diff = (sweep_rows[i]["est"] - np.asarray(zero["estimate"]))[jm] - pose_term
        # The payload's torque is evaluated at the sweep pose, where it was held.
        q = qs
        a = fitmod.payload_torque(model, data, q, [1.0, 0, 0, 0])[jm]
        b = fitmod.payload_torque(model, data, q, [1.0, 0, 0, 1.0])[jm] - a   # per unit m*cz
        x, *_ = np.linalg.lstsq(np.column_stack([a, b]), diff, rcond=None)
        m = x[0]
        cz = x[1] / m if abs(m) > 1e-3 else float("nan")
        resid = diff - np.column_stack([a, b]) @ x
        out.append((k, i, gaps[i], m, cz, float(np.sqrt((resid ** 2).mean())), diff,
                    pose_term))
    return out


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sweep")
    ap.add_argument("probe")
    ap.add_argument("--urdf", default=fitmod.DEFAULT_URDF)
    args = ap.parse_args()
    _, rows = fitmod.read_pose_sweep(args.sweep)
    with open(args.probe) as f:
        entries = [json.loads(line) for line in f if line.strip()]
    if not entries:
        sys.exit(f"No records in {args.probe}.")
    model = gc.load_model(args.urdf, fitmod.N)
    data = model.createData()
    for k, i, gap, m, cz, rms, diff, pose_term in infer(model, data, rows, entries):
        print(f"probe record {k + 1}: nearest sweep pose {i} ({rows[i]['label']}), "
              f"{gap:.1f} deg away")
        if gap > MATCH_DEG:
            print("   too far from any sweep pose to compare -- skipped")
            continue
        print(f"   gravity change from the pose difference (removed), j2..j6: "
              f"{np.round(pose_term, 3)}")
        print(f"   sweep estimate - probe zero-payload estimate - that, j2..j6: "
              f"{np.round(diff, 3)}")
        print(f"   => recorded payload about [{m:.3f}, 0, 0, {cz:.3f}]  (fit residual "
              f"{rms:.3f} N*m)")
        print(f"   refit: python3 tools/fit_gravity_correction.py config/gravity_correction_arm0"
              f".json {os.path.basename(args.sweep)} --payload 0.56 0 0 -0.159 "
              f"--recorded-payload {m:.3f} 0 0 {cz:.3f} --recorded-payload-checked")


if __name__ == "__main__":
    main()
