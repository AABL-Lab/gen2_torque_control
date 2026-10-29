#!/usr/bin/env python3
"""
Find which setup step stops the Gen2 from entering torque mode.

Runs the position -> torque switch several ways (see
torque_switch.probe_variants) and reports, for each, whether and when
GetTrajectoryTorqueMode reported torque mode. Every variant streams zero
torques and returns the arm to position mode afterwards.

Plain Python, no ROS. Stop gen2_torque_node first (one USB session at a
time). The arm must already be in the candle pose (every joint at pi rad),
ideally with zero_torque_sensors just run -- gravity torque is ~0 there, so
a wrong gravity model can't make the arm move much.

Stand by the arm while it runs.

Usage:
    python3 torque_switch_probe.py [--variants A,B,C,D] [--confirm-sec 3] [--hold-sec 5]
        [--payload 0.93 0 0 0] [--safety-factor 1.0] [--lib-dir DIR]
"""

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from gen2_torque_control.controller import (  # noqa: E402
    CANDLE_CHECK_JOINTS, CANDLE_DEG, CANDLE_TOLERANCE_DEG, candle_pose_violations,
    nearest_equivalent_deg,
)
from gen2_torque_control.kinova_sdk import (  # noqa: E402
    ROBOT_TYPE_NAMES, KinovaSdk, reexec_with_ld_library_path, resolve_lib_dir,
)
from gen2_torque_control.torque_switch import (  # noqa: E402
    probe_variants, protection_runs, run_probe_variant,
)

N_JOINTS = 7
CANDLE_SPEEDS_DEG_S = (10.0, 20.0)   # same as the bridge's move_speed_deg_s default
CANDLE_TIMEOUT_SEC = 40.0


def return_to_candle(sdk) -> bool:
    """Position-mode move to candle (continuous joints take the short way), as the
    bridge's move_to_joint_angles does. True once joints 1-6 are within tolerance."""
    pos = sdk.get_angular_position()[:N_JOINTS]
    if not candle_pose_violations(pos, CANDLE_CHECK_JOINTS):
        return True
    cont = (0, 2, 4, 6)
    target = [nearest_equivalent_deg(CANDLE_DEG, p) if i in cont else CANDLE_DEG
              for i, p in enumerate(pos)]
    print("    moving back to candle...")
    sdk.switch_trajectory_torque(False)
    sdk.erase_all_trajectories()
    sdk.set_angular_control()
    sdk.send_angular_position(target, *CANDLE_SPEEDS_DEG_S)
    deadline = time.time() + CANDLE_TIMEOUT_SEC
    while time.time() < deadline:
        time.sleep(0.2)
        if not candle_pose_violations(sdk.get_angular_position()[:N_JOINTS],
                                      CANDLE_CHECK_JOINTS):
            time.sleep(1.0)   # let it settle before torque mode
            return True
    sdk.erase_all_trajectories()
    return False


def main() -> None:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--variants", default="A,B,C,D")
    ap.add_argument("--confirm-sec", type=float, default=3.0)
    ap.add_argument("--hold-sec", type=float, default=0.0,
                    help="After reaching torque mode, keep it (streaming zeros) this long "
                         "and record whether/when the arm drops out on its own.")
    ap.add_argument("--payload", type=float, nargs=4, default=[0.93, 0.0, 0.0, 0.0],
                    metavar=("KG", "X", "Y", "Z"))
    ap.add_argument("--safety-factor", type=float, default=1.0)
    ap.add_argument("--robot-protection", default="",
                    help="Comma-separated SetTorqueRobotProtection levels, e.g. 0,1,2. "
                         "Runs one interactive hold per level (instead of --variants): "
                         "returns to candle, waits for Enter, enables, and records "
                         "whether your press makes it drop out. Default hold 15 s.")
    ap.add_argument("--lib-dir", default="")
    args = ap.parse_args()

    if args.robot_protection:
        try:
            levels = [int(x) for x in args.robot_protection.split(",") if x.strip()]
        except ValueError:
            sys.exit("--robot-protection takes integers, e.g. 0,1,2")
        runs = protection_runs(levels, args.safety_factor, args.payload)
        hold_sec = args.hold_sec or 15.0
    else:
        variants = probe_variants(args.safety_factor, args.payload)
        names = [v.strip().upper() for v in args.variants.split(",") if v.strip()]
        unknown = [n for n in names if n not in variants]
        if unknown:
            sys.exit(f"Unknown variants {unknown}; choose from {sorted(variants)}.")
        runs = [(n, variants[n]) for n in names]
        hold_sec = args.hold_sec
    interactive = bool(args.robot_protection)

    lib_dir = resolve_lib_dir(args.lib_dir)
    reexec_with_ld_library_path(lib_dir)
    sdk = KinovaSdk(lib_dir)
    # Same connect sequence as the bridge (controller._connect), which
    # mirrors kinova-ros's.
    sdk.get_api_version()
    sdk.init_api()
    try:
        devices = sdk.get_devices()
        if not devices:
            sys.exit("No Kinova arm found on USB.")
        sdk.set_active_device(devices[0])
        sdk.get_general_informations()
        print(f"Arm model {sdk.get_client_model()!r}, robot type "
              f"{ROBOT_TYPE_NAMES.get(sdk.get_quick_status().RobotType, '?')}")
        sdk.start_control_api()
        sdk.stop_control_api()
        sdk.start_control_api()

        pos = sdk.get_angular_position()[:N_JOINTS]
        off = candle_pose_violations(pos, CANDLE_CHECK_JOINTS)
        if off:
            sys.exit(f"Not in the candle pose: joints {off} are more than "
                     f"{math.radians(CANDLE_TOLERANCE_DEG):.2f} rad from pi "
                     "(joint 7 isn't checked). "
                     f"Positions (rad): {[round(math.radians(p), 3) for p in pos]}")

        print(f"Arm {devices[0].serial} at candle. Running {[n for n, _ in runs]}; "
              f"payload {args.payload[0]:.2f} kg. Note whether the arm goes compliant.\n")
        rows = []
        for name, setup in runs:
            print(f"--- {name}: {setup}")
            if interactive:
                if not return_to_candle(sdk):
                    print("    could not return to candle -- stopping.")
                    break
                input(f"    Hand ready? Press Enter to enable ({hold_sec:.0f} s hold), then "
                      "give the arm your standard gentle press... ")
            result = run_probe_variant(sdk, setup, N_JOINTS, args.confirm_sec,
                                       hold_sec=hold_sec)
            print(f"    {'TORQUE MODE' if result.ok else 'no torque mode'} -- "
                  f"{result.describe()}"
                  + (f" -- DROPPED at {result.stayed_until_sec:.2f}s" if result.dropped else ""))
            rows.append((name, result))
            time.sleep(1.0)

        print("\nSummary")
        print(f"{'run':8s} {'reached torque mode':20s} {'after':>8s} "
              f"{'stayed until':>13s}  values seen (value @ s)")
        for name, r in rows:
            after = f"{r.waited_sec:.2f}s" if r.ok else "never"
            if r.stayed_until_sec is None:
                stayed = "-"
            else:
                stayed = f"{r.stayed_until_sec:.2f}s" + (" DROP" if r.dropped else "")
            seen = ", ".join(f"{m} @ {t:.2f}" for t, m in r.modes_seen)
            print(f"{name:8s} {('yes' if r.ok else 'no'):20s} {after:>8s} {stayed:>13s}  {seen}")
    finally:
        try:
            sdk.switch_trajectory_torque(False)
        finally:
            sdk.close_api()


if __name__ == "__main__":
    main()
