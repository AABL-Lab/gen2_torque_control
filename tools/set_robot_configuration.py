#!/usr/bin/env python3
"""
Report, and optionally change, the Gen2 arm's stored robot configuration.

The bridge needs the controller in its 7-DOF spherical configuration
(SPHERICAL_7DOF_SERVICE). In "Generic Robot Mode" it doesn't report joint 7
and has no JACO model for torque-mode gravity compensation.

Default is read-only: prints the arm model, robot type, stored
RobotConfigSelect, torque-sensor flags and joint angles. Writing only
happens with --set / --set-id, after a typed confirmation. The write
(SetRobotConfiguration) is persistent and takes effect after the arm is
power-cycled.

Plain Python, no ROS. Stop gen2_torque_node first (one USB session at a
time).

Usage:
    python3 set_robot_configuration.py                      # report only
    python3 set_robot_configuration.py --set spherical_7dof # write config 8
    python3 set_robot_configuration.py --set-id N           # write any ROBOT_CONFIG_* id
                                                            # (e.g. to restore the old one)
"""

import argparse
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from gen2_torque_control.kinova_sdk import (  # noqa: E402
    ACTUATOR_ADDRESSES, PERIPHERAL_TYPE_NAMES,
    CLIENT_CONFIG_ROBOT_CONFIG_SELECT_OFFSET, CLIENT_CONFIG_TORQUE_SENSORS_ENABLE_OFFSET,
    ROBOT_CONFIG_SPHERICAL_7DOF_SERVICE, ROBOT_TYPE_NAMES, KinovaSdk, client_config_int,
    client_config_model, reexec_with_ld_library_path, resolve_lib_dir,
)

# ROBOT_CONFIG_* ids (KinovaTypes.h). 4 is listed twice there
# (GENERIC_ROBOT and JACOV2_4DOF_SERVICE).
ROBOT_CONFIG_NAMES = {
    0: "JACOV1_ASSISTIVE", 1: "MICO_6DOF_SERVICE", 2: "MICO_4DOF_SERVICE",
    3: "JACOV2_6DOF_SERVICE", 4: "GENERIC_ROBOT / JACOV2_4DOF_SERVICE",
    5: "MICO_6DOF_ASSISTIVE", 6: "JACOV2_6DOF_ASSISTIVE",
    7: "SPHERICAL_6DOF_SERVICE", 8: "SPHERICAL_7DOF_SERVICE", 255: "ERROR",
}
NAMED_CONFIGS = {"spherical_7dof": ROBOT_CONFIG_SPHERICAL_7DOF_SERVICE}


def report(sdk) -> int:
    """Print the arm's current configuration; return its RobotConfigSelect."""
    cfg = sdk.get_client_configurations()
    status = sdk.get_quick_status()
    config_select = client_config_int(cfg, CLIENT_CONFIG_ROBOT_CONFIG_SELECT_OFFSET)
    torque_enable = client_config_int(cfg, CLIENT_CONFIG_TORQUE_SENSORS_ENABLE_OFFSET)
    pos = sdk.get_angular_position()
    print(f"  model:                    {client_config_model(cfg)!r}")
    print(f"  robot type (QuickStatus): "
          f"{ROBOT_TYPE_NAMES.get(status.RobotType, '?')} ({status.RobotType})")
    print(f"  RobotConfigSelect:        "
          f"{ROBOT_CONFIG_NAMES.get(config_select, '?')} ({config_select})")
    print(f"  TorqueSensorsEnable:      {torque_enable}")
    print(f"  torque sensors status:    {status.TorqueSensorsStatus}")
    print(f"  joint angles (rad):       {[round(math.radians(p), 4) for p in pos]}")

    inventory = sdk.get_peripheral_inventory()
    print(f"  detected devices ({len(inventory)}):")
    for p in sorted(inventory, key=lambda p: p.Address):
        joint = (ACTUATOR_ADDRESSES.index(p.Address) + 1
                 if p.Address in ACTUATOR_ADDRESSES else None)
        print(f"    address {p.Address:3d}  {PERIPHERAL_TYPE_NAMES.get(p.Type, p.Type)!s:30s} "
              f"code version {p.CodeVersion:#x}" + (f"  (joint {joint})" if joint else ""))
    found = {p.Address for p in inventory}
    missing = [i + 1 for i, a in enumerate(ACTUATOR_ADDRESSES) if a not in found]
    if missing:
        print(f"  !! no actuator detected for joint(s) {missing} "
              f"(expected at address(es) {[ACTUATOR_ADDRESSES[j - 1] for j in missing]})")
    return config_select


def main() -> None:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    group = ap.add_mutually_exclusive_group()
    group.add_argument("--set", choices=sorted(NAMED_CONFIGS))
    group.add_argument("--set-id", type=int, choices=sorted(ROBOT_CONFIG_NAMES))
    ap.add_argument("--lib-dir", default="")
    args = ap.parse_args()
    target = NAMED_CONFIGS[args.set] if args.set else args.set_id

    lib_dir = resolve_lib_dir(args.lib_dir)
    reexec_with_ld_library_path(lib_dir)
    sdk = KinovaSdk(lib_dir)
    sdk.get_api_version()
    sdk.init_api()
    try:
        devices = sdk.get_devices()
        if not devices:
            sys.exit("No Kinova arm found on USB.")
        sdk.set_active_device(devices[0])
        sdk.get_general_informations()
        print(f"Arm {devices[0].serial}:")
        before = report(sdk)
        if target is None:
            print("\nRead-only. Pass --set spherical_7dof to change it.")
            return

        if sdk.get_trajectory_torque_mode() == 1:
            sys.exit("\nThe arm is in torque mode -- stop the bridge first. Not writing.")
        name = ROBOT_CONFIG_NAMES[target]
        print(f"\nAbout to write RobotConfigSelect = {name} ({target}).")
        print(f"This is stored on the arm. To undo later: --set-id {before}")
        if input("Type 'yes' to write: ").strip().lower() != "yes":
            sys.exit("Not written.")
        sdk.set_robot_configuration(target)
        print("\nWritten. Configuration now reads:")
        report(sdk)
        print("\nPower-cycle the arm (off, wait ~10 s, on), then relaunch the bridge and "
              "check its 'robot type' log line and joint 7.")
    finally:
        sdk.close_api()


if __name__ == "__main__":
    main()
