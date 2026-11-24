#!/usr/bin/env python3
"""
Fit a gravity correction (gen2_torque_control/gravity_correction.py) from
pose-list sweeps (joint_sweep.py --poses), and write it as JSON for the
bridge's gravity_correction_file.

What it fits, per pose and joint:

    target = measured - ripple(q) - firmware estimate
             + payload_torque(recorded payload) - payload_torque(--payload)

i.e. what the bridge must add on top of the firmware's model so the arm gets
the torque it actually needs, when the bridge enables with --payload. The
last two terms convert from the payload the firmware held while the sweep
was recorded (--recorded-payload, required: the sweep's '# payload_assumed'
header only records what joint_sweep was told, so it isn't trusted) to the
one you'll run with.
A point mass in the payload frame (j2s7s300_end_effector, found with
payload_frame_probe.py) lies in the same linear model, so this is exact.

Model: target = Y(q) @ theta (+ per-joint offsets), Y = pinocchio's gravity
regressor for links 2-7 of --urdf. Gravity identifies only some combinations
of theta; the fit uses the minimum-norm solution on that subspace. Fitted on
'fit' poses; 'holdout' poses are scored only.

Usage:
    python3 fit_gravity_correction.py OUT.json SWEEP.csv [SWEEP2.csv ...]
        --payload 0.56 0 0 -0.159 --recorded-payload KG X Y Z
        [--ripple config/ripple_arm0.csv] [--joints 2 3 4 5 6] [--no-offsets]
        [--candle-weight 3]
        [--urdf config/gen2_kinova_flat.urdf] [--note TEXT]
"""

import argparse
import csv
import datetime
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))

from gen2_torque_control import gravity_correction as gc  # noqa: E402
from gen2_torque_control.torque_correction import (  # noqa: E402
    TorqueCorrection, load_table_file,
)

N = 7
CONTINUOUS = [0, 2, 4, 6]
G = 9.81
PAYLOAD_FRAME = "j2s7s300_end_effector"
DEFAULT_URDF = os.path.join(HERE, "..", "config", "gen2_kinova_flat.urdf")
DEFAULT_RIPPLE = os.path.join(HERE, "..", "config", "ripple_arm0.csv")
N_CHECK_POSES = 3


def read_pose_sweep(path):
    """(header_payload or None, rows) from a joint_sweep.py --poses CSV."""
    with open(path, newline="") as f:
        rows = list(csv.reader(f))
    if len(rows) < 3 or rows[1][:2] != ["pose", "label"]:
        sys.exit(f"{path} isn't joint_sweep.py --poses output (needs pose,label columns).")
    payload = None
    if rows[0] and rows[0][0] == "# payload_assumed":
        payload = [float(v) for v in rows[0][1:5]]
    hdr = rows[1]
    out = []
    for r in rows[2:]:
        d = dict(zip(hdr, r))
        out.append({
            "label": d["label"],
            "q": [float(d[f"q{j}_deg"]) for j in range(1, N + 1)],
            "meas": np.array([float(d[f"meas{j}"]) for j in range(1, N + 1)]),
            "est": np.array([float(d[f"est{j}"]) for j in range(1, N + 1)]),
        })
    return payload, out


def payload_torque(model, data, pos_deg, payload):
    """Holding torque of SetGravityPayload [m, cx, cy, cz]: a point mass at c in
    the payload frame (pinocchio's gravity sign convention, which the firmware
    shares -- payload_frame_probe.py analyze reports it)."""
    import pinocchio as pin
    m, c = payload[0], np.asarray(payload[1:])
    if m == 0.0:
        return np.zeros(N)
    q = gc.q_from_deg(model, pos_deg, N)
    fid = model.getFrameId(PAYLOAD_FRAME)
    pin.computeJointJacobians(model, data, q)
    pin.updateFramePlacements(model, data)
    M = data.oMf[fid]
    J = pin.getFrameJacobian(model, data, fid, pin.LOCAL_WORLD_ALIGNED)
    r = M.rotation @ c                                    # frame origin -> point, world
    Jv = J[:3] - np.cross(r, J[3:].T).T                   # v_p = v_o + w x r
    return (Jv.T @ np.array([0.0, 0.0, m * G]))[:N]


def fit(model, data, rows, ripple, rec_payload, op_payload, joints, offsets,
        candle_weight=0.0):
    """Returns (theta, offsets_nm, rank, report dict, per-row targets/Y).
    candle_weight > 0 also fits the 'candle_*' stops, each counted that many
    times: joint 2 carries almost no gravity there, so they pin its offset,
    which the loaded poses alone leave loose."""
    jm = [j - 1 for j in joints]
    Ys, T = [], []
    for r in rows:
        Y = gc.regressor(model, data, r["q"], N)
        t = (r["meas"] - np.asarray(ripple.offsets(r["q"], N)) - r["est"]
             + payload_torque(model, data, r["q"], rec_payload)
             - payload_torque(model, data, r["q"], op_payload))
        Ys.append(Y)
        T.append(t)
    Ys, T = np.array(Ys), np.array(T)
    lab = np.array([r["label"] for r in rows])
    fitm = lab == "fit"
    candm = np.char.startswith(lab.astype(str), "candle")
    if fitm.sum() < 3:
        sys.exit("Need at least 3 'fit' poses.")
    weight = np.where(candm, candle_weight, 1.0)
    ncols = Ys.shape[2]

    def design(mask):
        A, b = [], []
        for i in np.where(mask)[0]:
            for k, j in enumerate(jm):
                row = list(Ys[i, j])
                if offsets:
                    o = [0.0] * len(jm)
                    o[k] = 1.0
                    row += o
                w = np.sqrt(weight[i])
                A.append([w * v for v in row])
                b.append(w * T[i, j])
        return np.array(A), np.array(b)

    A, b = design(fitm | (candm if candle_weight > 0 else np.zeros_like(fitm)))
    U, s, Vt = np.linalg.svd(A, full_matrices=False)
    rank = int((s > s[0] * 1e-8).sum())
    x = Vt[:rank].T @ ((U[:, :rank].T @ b) / s[:rank])
    theta = x[:ncols]
    offs = np.zeros(N)
    if offsets:
        offs[jm] = x[ncols:]

    def corr(i):
        c = Ys[i] @ theta + offs
        out = np.zeros(N)
        out[jm] = c[jm]
        return out

    C = np.array([corr(i) for i in range(len(rows))])
    report = {}
    for name, mask in (("fit", fitm), ("holdout", lab == "holdout"), ("candle", candm)):
        if mask.any():
            report[name] = {
                "poses": int(mask.sum()),
                "rms_before_nm": np.sqrt((T[mask][:, jm] ** 2).mean(0)).round(3).tolist(),
                "rms_after_nm": np.sqrt(
                    ((T[mask] - C[mask])[:, jm] ** 2).mean(0)).round(3).tolist(),
            }
    report["max_abs_correction_nm"] = float(np.abs(C).max().round(3))
    return theta, offs, rank, report, C


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("sweeps", nargs="+")
    ap.add_argument("--payload", type=float, nargs=4, required=True,
                    metavar=("KG", "X", "Y", "Z"),
                    help="gravity_payload the bridge will enable with")
    ap.add_argument("--recorded-payload", type=float, nargs=4, required=True,
                    metavar=("KG", "X", "Y", "Z"),
                    help="payload the firmware actually held during the sweeps. Check it "
                         "(payload_frame_probe.py record at a sweep pose) -- the CSV header "
                         "only says what joint_sweep was told")
    ap.add_argument("--recorded-payload-checked", action="store_true",
                    help="the recorded payload was confirmed on the arm; without this the "
                         "bridge warns that the correction is provisional")
    ap.add_argument("--ripple", default=DEFAULT_RIPPLE)
    ap.add_argument("--joints", type=int, nargs="+", default=[2, 3, 4, 5, 6])
    ap.add_argument("--candle-weight", type=float, default=0.0,
                    help="also fit the candle_start/candle_end stops, each counted this many "
                         "times (3 on arm -0): they pin joint 2's offset at near-zero load. "
                         "0: scored only")
    ap.add_argument("--no-offsets", action="store_true",
                    help="no per-joint constants (they assume zeroing at candle each session)")
    ap.add_argument("--urdf", default=DEFAULT_URDF)
    ap.add_argument("--note", default="")
    args = ap.parse_args()

    rows = []
    for path in args.sweeps:
        hp, rs = read_pose_sweep(path)
        if hp is not None and hp != list(args.recorded_payload):
            print(f"Note: {path}'s header says payload {hp}; using --recorded-payload "
                  f"{args.recorded_payload}.")
        rows += rs
    rec = list(args.recorded_payload)
    model = gc.load_model(args.urdf, N)
    data = model.createData()
    ripple = TorqueCorrection(load_table_file(args.ripple, N), 1.0, CONTINUOUS)
    theta, offs, rank, report, C = fit(model, data, rows, ripple, rec, args.payload,
                                       args.joints, not args.no_offsets, args.candle_weight)

    fit_rows = [i for i, r in enumerate(rows) if r["label"] == "fit"][:N_CHECK_POSES]
    spec = {
        "format": gc.FORMAT,
        "urdf": os.path.basename(args.urdf),
        "joints": args.joints,
        "theta": theta.tolist(),
        "offsets_nm": offs.tolist(),
        "payload": list(args.payload),
        "recorded_payload": rec,
        "recorded_payload_checked": bool(args.recorded_payload_checked),
        "ripple_table": os.path.basename(args.ripple),
        "sources": [os.path.basename(p) for p in args.sweeps],
        "identifiable_params": rank,
        "candle_weight": args.candle_weight,
        "report": report,
        "built": datetime.date.today().isoformat(),
        "note": args.note,
        "summary": (f"from {', '.join(os.path.basename(p) for p in args.sweeps)}; holdout rms "
                    f"{report.get('holdout', {}).get('rms_after_nm')}"),
        "check_poses": [{"q_deg": rows[i]["q"], "c_nm": C[i].tolist()} for i in fit_rows],
    }
    with open(args.out, "w") as f:
        json.dump(spec, f, indent=1)
    # Round-trip through the bridge's loader (checks the check poses).
    gc.GravityCorrection(spec, args.urdf, N)

    print(f"{len(rows)} poses from {len(args.sweeps)} sweep(s); {rank} identifiable parameters"
          f"{'' if args.no_offsets else ' (incl. offsets)'}.")
    print(f"Recorded payload {rec}; fitted for {args.payload}.")
    jl = " ".join(f"{'j' + str(j):>6s}" for j in args.joints)
    print(f"{'':10s} {'rms before':>14s} {jl}   {'after':>6s} {jl}")
    for name in ("fit", "holdout", "candle"):
        if name in report:
            rb = " ".join(f"{v:6.3f}" for v in report[name]["rms_before_nm"])
            ra = " ".join(f"{v:6.3f}" for v in report[name]["rms_after_nm"])
            print(f"{name:10s} {report[name]['poses']:3d} poses     {rb}          {ra}")
    print(f"Largest correction {report['max_abs_correction_nm']:.2f} N*m; offsets "
          f"{np.round(offs[[j - 1 for j in args.joints]], 3).tolist()}. Wrote {args.out}.")


if __name__ == "__main__":
    main()
