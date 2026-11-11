#!/usr/bin/env python3
"""
Find the frame SetGravityPayload's centre of mass is given in, and check
what the firmware's own gravity model already includes.

The payload [m, cx, cy, cz] is a point mass the firmware adds to its gravity
model. Its torque at pose q is J_p(q)^T * (m*g up), where p is the point c
in some frame near the arm's end. Kinova doesn't say which frame. This
probe sets known test payloads and reads back how the firmware's gravity
estimate (GetAngularTorqueGravityEstimation) changes, then fits the point
each one acts at:

  [1, 0, 0, 0]  -> the payload frame's origin
  [2, 0, 0, 0]  -> same origin, twice the torque (linearity check)
  [1, d, 0, 0]  -> origin + d * (payload x axis), likewise y and z

Subcommands:

  record   At the arm's CURRENT pose, in position mode (the arm holds itself
           -- torque mode is never entered), set each test payload, sample
           the estimate, and append one JSON line to LOG. Then restore the
           payload (--restore, default the bridge's 0.55 0 0 0). Repeat at
           4+ poses; see "Poses" below.
  analyze  Fit across every pose in LOG. Reports each test payload's point
           in link_7 of --urdf, the payload frame's origin and axes, and
           compares the payload-0 estimate with pinocchio's gravity torque
           for the URDF with and without its end-effector mass (does the
           firmware's base model include the Kinova hand?).

record needs only the SDK. Stop gen2_torque_node first (one USB session).
analyze needs pinocchio and never touches the arm.

Poses: a vertical point mass's position along gravity doesn't change any
torque, so one pose can't locate the point in 3D. Use poses where the wrist
is out to the side (not candle, where payload torques are ~0) and the tool
axis points different ways -- e.g. one bent pose at three joint-7 angles 90
deg apart, plus one with the tool axis tilted up or down. analyze reports
whether the poses pin every direction down.

Usage:
    python3 payload_frame_probe.py record LOG.jsonl [--offset 0.1] [--settle-sec 1.5]
        [--samples 20] [--restore 0.55 0 0 0] [--lib-dir DIR]
    python3 payload_frame_probe.py analyze LOG.jsonl [--urdf URDF]
"""

from __future__ import annotations

import argparse
import json
import math
import os
import statistics
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

N_JOINTS = 7
G = 9.81
DEFAULT_URDF = os.path.expanduser(
    "~/sandbox/src/springcontroller/springcontroller/flat_urdf_files/"
    "gen2_kinova_flat.urdf")
LINK7 = "j2s7s300_link_7"
# End-effector frames to also report the payload frame in, if the URDF has them.
EE_FRAMES = ("j2s7s300_end_effector", "j2s7s300_ee_base")
# Below this the estimate "didn't respond" to a 1 kg test payload.
RESPONSE_MIN_NM = 0.05
# Joints whose bend decides how much payload torque a pose produces (0-based).
BEND_JOINTS = (1, 3, 5)
NEAR_CANDLE_DEG = 20.0
MOVED_WARN_DEG = 0.5


def test_payloads(offset: float) -> list[tuple[str, list[float]]]:
    return [
        ("zero", [0.0, 0.0, 0.0, 0.0]),
        ("m1", [1.0, 0.0, 0.0, 0.0]),
        ("m2", [2.0, 0.0, 0.0, 0.0]),
        ("x", [1.0, offset, 0.0, 0.0]),
        ("y", [1.0, 0.0, offset, 0.0]),
        ("z", [1.0, 0.0, 0.0, offset]),
        ("zero_again", [0.0, 0.0, 0.0, 0.0]),
    ]


# ── record ────────────────────────────────────────────────────────────────────

def _sample(sdk, n: int, period: float) -> dict:
    est, meas, pos = [], [], []
    for _ in range(n):
        est.append(sdk.get_angular_torque_gravity_estimation()[:N_JOINTS])
        meas.append(sdk.get_angular_force()[:N_JOINTS])
        pos.append(sdk.get_angular_position()[:N_JOINTS])
        time.sleep(period)

    def mean(rows):
        return [statistics.fmean(c) for c in zip(*rows)]

    def std(rows):
        return [statistics.pstdev(c) for c in zip(*rows)]

    return {"estimate": mean(est), "estimate_std": std(est), "measured": mean(meas),
            "position_deg": mean(pos), "position_std_deg": std(pos)}


def record(args) -> None:
    from gen2_torque_control.kinova_sdk import (
        KinovaSdk, reexec_with_ld_library_path, resolve_lib_dir,
    )

    lib_dir = resolve_lib_dir(args.lib_dir)
    reexec_with_ld_library_path(lib_dir)
    sdk = KinovaSdk(lib_dir)
    # Same connect sequence as the bridge and torque_switch_probe.
    sdk.get_api_version()
    sdk.init_api()
    try:
        devices = sdk.get_devices()
        if not devices:
            sys.exit("No Kinova arm found on USB.")
        sdk.set_active_device(devices[0])
        sdk.get_general_informations()
        sdk.start_control_api()
        sdk.stop_control_api()
        sdk.start_control_api()
        if sdk.get_trajectory_torque_mode() == 1:
            sys.exit("The arm is in torque mode. This probe runs in position mode only; "
                     "disable torque mode (or stop gen2_torque_node) first.")

        pos = sdk.get_angular_position()[:N_JOINTS]
        print(f"Arm {devices[0].serial}, pose (deg): {[round(p, 1) for p in pos]}")
        if all(abs(pos[j] - 180.0) < NEAR_CANDLE_DEG for j in BEND_JOINTS):
            print(f"WARNING: joints 2, 4, 6 are all within {NEAR_CANDLE_DEG:.0f} deg of "
                  "candle -- payload torques are small here. Bend the arm so the wrist "
                  "is out to the side.")

        entry = {"time": time.time(), "serial": devices[0].serial,
                 "offset_m": args.offset, "variants": []}
        try:
            for name, payload in test_payloads(args.offset):
                sdk.set_gravity_payload(payload)
                time.sleep(args.settle_sec)
                s = _sample(sdk, args.samples, args.sample_period)
                entry["variants"].append({"name": name, "payload": payload, **s})
                print(f"  {name:10s} {payload}  estimate "
                      f"{[round(v, 3) for v in s['estimate']]}")
        finally:
            sdk.set_gravity_payload(args.restore)
            print(f"Payload restored to {args.restore}.")
    finally:
        sdk.close_api()

    _report_record(entry)
    with open(args.log, "a") as f:
        f.write(json.dumps(entry) + "\n")
    print(f"Appended to {args.log}.")


def _report_record(entry: dict) -> None:
    by = {v["name"]: v for v in entry["variants"]}
    zero = by["zero"]["estimate"]
    print("\nChange in the firmware's gravity estimate vs payload 0 (N*m):")
    print(f"{'payload':10s} " + " ".join(f"{'j' + str(i + 1):>7s}" for i in range(N_JOINTS)))
    for v in entry["variants"][1:]:
        d = [a - b for a, b in zip(v["estimate"], zero)]
        print(f"{v['name']:10s} " + " ".join(f"{x:7.3f}" for x in d))
    resp = max(abs(a - b) for a, b in zip(by["m1"]["estimate"], zero))
    if resp < RESPONSE_MIN_NM:
        print(f"\nWARNING: a 1 kg payload changed the estimate by at most {resp:.3f} N*m. "
              "Either this pose gives the payload almost no lever arm, or the firmware "
              "doesn't update its estimate for the payload in position mode.")
    drift = max(abs(a - b) for a, b in zip(by["zero_again"]["estimate"], zero))
    print(f"Payload-0 estimate repeatability (first vs last): {drift:.3f} N*m max.")
    p0 = by["zero"]["position_deg"]
    moved = max(abs(a - b) for v in entry["variants"] for a, b in zip(v["position_deg"], p0))
    if moved > MOVED_WARN_DEG:
        print(f"WARNING: the arm moved {moved:.2f} deg during the probe -- the payload "
              "may feed into the position controller.")
    noisy = max(max(v["estimate_std"]) for v in entry["variants"])
    print(f"Largest estimate std within one setting: {noisy:.3f} N*m.")


# ── analyze ───────────────────────────────────────────────────────────────────

def load_arm_model(urdf: str):
    """The URDF reduced to its first 7 joints (gripper joints locked at neutral)."""
    import pinocchio as pin
    full = pin.buildModelFromUrdf(urdf)
    extra = list(range(N_JOINTS + 1, full.njoints))
    if not extra:
        return full
    return pin.buildReducedModel(full, extra, pin.neutral(full))


def q_from_deg(model, pos_deg):
    """Kinova degrees -> pinocchio q. Same convention as the bridge: degrees ->
    radians, no wrapping; continuous joints are (cos, sin)."""
    import pinocchio as pin
    q = pin.neutral(model)
    for jid in range(1, N_JOINTS + 1):
        j = model.joints[jid]
        a = math.radians(pos_deg[jid - 1])
        if j.nq == 2:
            q[j.idx_q:j.idx_q + 2] = [math.cos(a), math.sin(a)]
        else:
            q[j.idx_q] = a
    return q


def point_mass_rows(model, data, q):
    """A (7x4) such that A @ [s, s*cx, s*cy, s*cz] is the holding torque of a
    point mass s (kg) at c in link_7's frame -- the same sign convention as
    pinocchio's computeGeneralizedGravity. Linear in the unknowns: the
    up-force's torque at joint i is z.(w_i x (p - a_i)) with
    p = o7 + R7 c, and z.(w_i x R7 c) = c . R7^T (z x w_i)."""
    import numpy as np
    import pinocchio as pin
    fid = model.getFrameId(LINK7)
    pin.computeJointJacobians(model, data, q)
    pin.updateFramePlacements(model, data)
    J = pin.getFrameJacobian(model, data, fid, pin.LOCAL_WORLD_ALIGNED)
    R7 = data.oMf[fid].rotation
    jv, jw = J[:3, :N_JOINTS], J[3:, :N_JOINTS]
    z_cross_w = np.vstack([-jw[1], jw[0], np.zeros(N_JOINTS)])     # z x w_i, 3x7
    return G * np.column_stack([jv[2], (R7.T @ z_cross_w).T])


def fit_point(A_blocks, b_blocks):
    """Least squares over every pose: returns (s, c, rms residual per joint,
    singular values of the c-part)."""
    import numpy as np
    A = np.vstack(A_blocks)
    b = np.concatenate(b_blocks)
    x, *_ = np.linalg.lstsq(A, b, rcond=None)
    resid = (A @ x - b).reshape(len(b_blocks), N_JOINTS)
    rms = np.sqrt(np.mean(resid ** 2, axis=0))
    s = x[0]
    c = x[1:] / s if abs(s) > 1e-6 else np.full(3, np.nan)
    # Observability of the point given the mass: columns 1-3.
    sv = np.linalg.svd(A[:, 1:], compute_uv=False)
    return s, c, rms, sv


def fit_variants(model, entries):
    """{variant name: (s, c, rms, sv)} for every non-zero test payload."""
    import numpy as np
    data = model.createData()
    rows, deltas = [], {}
    for e in entries:
        by = {v["name"]: v for v in e["variants"]}
        zero = (np.array(by["zero"]["estimate"]) + np.array(by["zero_again"]["estimate"])) / 2
        q = q_from_deg(model, by["zero"]["position_deg"])
        rows.append(point_mass_rows(model, data, q))
        for name, v in by.items():
            if name.startswith("zero"):
                continue
            deltas.setdefault(name, []).append(np.array(v["estimate"]) - zero)
    return {name: fit_point(rows, d) for name, d in deltas.items()}


def payload_frame(fits, offset):
    """(origin, R) of the payload frame in link_7: R's columns are its x, y, z
    axes, from the x/y/z offset fits."""
    import numpy as np
    origin = fits["m1"][1]
    R = np.column_stack([(fits[a][1] - origin) / offset for a in ("x", "y", "z")])
    return origin, R


def base_model_check(model, entries):
    """Compare the payload-0 estimate with pinocchio's gravity torque for the
    URDF as-is and with link_7's mass removed. Returns
    {hypothesis: (best scalar a, rms per joint of fw - a*pin)}."""
    import numpy as np
    import pinocchio as pin
    no_ee = model.copy()
    no_ee.inertias[N_JOINTS] = pin.Inertia.Zero()
    m7 = model.inertias[N_JOINTS].mass
    out = {}
    for label, m in ((f"URDF as-is (link_7 {m7:.2f} kg)", model),
                     ("URDF without link_7's mass", no_ee)):
        d = m.createData()
        fw, pn = [], []
        for e in entries:
            by = {v["name"]: v for v in e["variants"]}
            fw.append(np.array(by["zero"]["estimate"]))
            q = q_from_deg(m, by["zero"]["position_deg"])
            pn.append(pin.computeGeneralizedGravity(m, d, q))
        fw, pn = np.array(fw), np.array(pn)
        a = float(np.sum(fw * pn) / np.sum(pn * pn))
        out[label] = (a, np.sqrt(np.mean((fw - a * pn) ** 2, axis=0)))
    return out


def _fmt(v, scale=1.0, w=8, p=1):
    return " ".join(f"{x * scale:{w}.{p}f}" for x in v)


def analyze(args) -> None:
    import numpy as np
    import pinocchio as pin

    with open(args.log) as f:
        entries = [json.loads(line) for line in f if line.strip()]
    if not entries:
        sys.exit(f"No records in {args.log}.")
    offsets = {e["offset_m"] for e in entries}
    if len(offsets) != 1:
        sys.exit(f"Records use different --offset values {sorted(offsets)}; "
                 "analyze one at a time.")
    offset = offsets.pop()
    model = load_arm_model(args.urdf)
    print(f"{len(entries)} pose(s), offset {offset} m, URDF {os.path.basename(args.urdf)}")
    print("Points are in that URDF's link_7 frame, in mm.\n")

    fits = fit_variants(model, entries)
    print(f"{'payload':8s} {'mass seen':>9s}   {'point (x, y, z) mm':>26s}   "
          f"rms resid per joint (N*m)")
    for name in ("m1", "m2", "x", "y", "z"):
        s, c, rms, _ = fits[name]
        print(f"{name:8s} {s:9.3f}   {_fmt(c, 1000)}   {_fmt(rms, w=6, p=3)}")

    sv = fits["m1"][3]
    print(f"\nObservability (singular values of the point fit, largest first): "
          f"{_fmt(sv, w=7, p=2)}")
    if sv[-1] < 0.1 * sv[0]:
        print("WARNING: one direction is poorly constrained -- add poses with the tool "
              "axis pointing other ways (see 'Poses' in --help). Points below may be off "
              "along that direction.")

    s1, s2 = fits["m1"][0], fits["m2"][0]
    print(f"\nLinearity: 2 kg seen as {s2:.3f} vs 1 kg as {s1:.3f} (ratio {s2 / s1:.3f}, "
          "expect 2). A mass seen as about -1 means the firmware's torque sign is "
          "opposite pinocchio's.")

    origin, R = payload_frame(fits, offset)
    print(f"\nPayload frame origin in link_7: {_fmt(origin, 1000)} mm")
    print("Payload frame axes in link_7 (columns x, y, z; should be orthonormal):")
    for row in R:
        print("   " + _fmt(row, w=7, p=3))
    print(f"   column norms {_fmt(np.linalg.norm(R, axis=0), w=6, p=3)}, "
          f"det {np.linalg.det(R):.3f}")

    data = model.createData()
    pin.framesForwardKinematics(model, data, pin.neutral(model))
    o7 = data.oMf[model.getFrameId(LINK7)]
    for ee in EE_FRAMES:
        if not model.existFrame(ee):
            continue
        rel = o7.actInv(data.oMf[model.getFrameId(ee)])   # ee in link_7
        print(f"\nIn {ee} (at {_fmt(rel.translation, 1000)} mm from link_7):")
        print(f"   origin {_fmt(rel.actInv(origin), 1000)} mm")
        Re = rel.rotation.T @ R
        print("   axes (columns x, y, z):")
        for row in Re:
            print("   " + _fmt(row, w=7, p=3))

    print("\nDoes the firmware's payload-0 model include an end effector?")
    print("Best fit fw ~ a * pinocchio; rms of fw - a*pin per joint (N*m):")
    for label, (a, rms) in base_model_check(model, entries).items():
        print(f"   {label:34s} a={a:6.3f}   {_fmt(rms, w=6, p=3)}")
    print("   (a near +-1 with the smaller residual is the better match; the URDF's "
          "own masses are Kinova's published ones, not the firmware's.)")

    zeros = [{x["name"]: x for x in e["variants"]}["zero"] for e in entries]
    meas = np.array([z["measured"] for z in zeros])
    fw0 = np.array([z["estimate"] for z in zeros])
    print("\nMeasured torque minus payload-0 estimate, per pose (N*m) -- what the real "
          "payload has to account for (meaningful only after zero_torque_sensors):")
    for k, row in enumerate(meas - fw0):
        print(f"   pose {k + 1}: {_fmt(row, w=7, p=3)}")


def main() -> None:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("record", help="probe the arm at its current pose")
    r.add_argument("log")
    r.add_argument("--offset", type=float, default=0.1,
                   help="CoM offset (m) for the x/y/z test payloads")
    r.add_argument("--settle-sec", type=float, default=1.5,
                   help="wait after each SetGravityPayload before sampling")
    r.add_argument("--samples", type=int, default=20)
    r.add_argument("--sample-period", type=float, default=0.05)
    r.add_argument("--restore", type=float, nargs=4, default=[0.55, 0.0, 0.0, 0.0],
                   metavar=("KG", "X", "Y", "Z"))
    r.add_argument("--lib-dir", default="")
    a = sub.add_parser("analyze", help="fit the payload frame from LOG (no arm needed)")
    a.add_argument("log")
    a.add_argument("--urdf", default=DEFAULT_URDF)
    args = ap.parse_args()
    (record if args.cmd == "record" else analyze)(args)


if __name__ == "__main__":
    main()
