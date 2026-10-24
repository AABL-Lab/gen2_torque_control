#!/usr/bin/env python3
"""
Report, and optionally change, the Gen2 arm's stored robot configuration.

The bridge needs the controller in its 7-DOF spherical configuration
(SPHERICAL_7DOF_SERVICE). In "Generic Robot Mode" it doesn't report joint 7
and has no JACO model for torque-mode gravity compensation.

Every run (including report-only) first saves the arm's whole current
ClientConfigurations to ~/gen2_client_config_backups/, as a restore point.

Default is read-only: prints the arm model, robot type, stored
RobotConfigSelect, torque-sensor flags, actuator count, detected devices and
joint angles. Writes need a typed confirmation and are persistent (stored on
the arm); power-cycle the arm afterwards:

  --set spherical_7dof        SetRobotConfiguration(8), after StartControlAPI
  --set-id N                  SetRobotConfiguration(N), any ROBOT_CONFIG_* id
  --write-config-select N     SetClientConfigurations with only RobotConfigSelect
                              changed to N (everything else written back as read)
  --restore-client-config F   SetClientConfigurations from a backup file
  --torque-sensors on|off     SetClientConfigurations with only TorqueSensorsEnable
                              changed (torque mode needs the torque sensors on)

Plain Python, no ROS. Stop gen2_torque_node first (one USB session at a
time).
"""

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from gen2_torque_control.kinova_sdk import (  # noqa: E402
    ACTUATOR_ADDRESSES, CLIENT_CONFIG_ROBOT_CONFIG_SELECT_OFFSET,
    CLIENT_CONFIG_TORQUE_SENSORS_ENABLE_OFFSET, CLIENT_CONFIGURATIONS_SIZE,
    PERIPHERAL_TYPE_NAMES, ROBOT_CONFIG_SPHERICAL_7DOF_SERVICE, ROBOT_TYPE_NAMES,
    KinovaSdk, client_config_int, client_config_model, connected_actuator_count,
    main_firmware_version,
    reexec_with_ld_library_path, resolve_lib_dir, with_client_config_int,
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
BACKUP_DIR = os.path.expanduser("~/gen2_client_config_backups")


def report(sdk) -> bytes:
    """Print the arm's current configuration; return its raw ClientConfigurations."""
    cfg = sdk.get_client_configurations()
    general = sdk.get_general_informations()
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
    print(f"  ConnectedActuatorCount:   {connected_actuator_count(general)}")
    version, revision = main_firmware_version(general)
    print(f"  main (base) firmware:     code version {version:#x}, revision {revision}")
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
    return cfg


def backup(serial: str, cfg: bytes) -> str:
    os.makedirs(BACKUP_DIR, exist_ok=True)
    path = os.path.join(BACKUP_DIR, f"{serial}_{time.strftime('%Y%m%d-%H%M%S')}.bin")
    with open(path, "wb") as f:
        f.write(cfg)
    return path


def confirm(action: str) -> None:
    print(f"\nAbout to {action}.")
    print("This is stored on the arm.")
    if input("Type 'yes' to write: ").strip().lower() != "yes":
        sys.exit("Not written.")


def main() -> None:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    group = ap.add_mutually_exclusive_group()
    group.add_argument("--set", choices=sorted(NAMED_CONFIGS))
    group.add_argument("--set-id", type=int, choices=sorted(ROBOT_CONFIG_NAMES))
    group.add_argument("--write-config-select", type=int, choices=sorted(ROBOT_CONFIG_NAMES))
    group.add_argument("--restore-client-config", metavar="FILE")
    group.add_argument("--torque-sensors", choices=["on", "off"])
    ap.add_argument("--lib-dir", default="")
    args = ap.parse_args()
    robot_config = NAMED_CONFIGS[args.set] if args.set else args.set_id

    restore = None
    if args.restore_client_config:
        with open(args.restore_client_config, "rb") as f:
            restore = f.read()
        if len(restore) != CLIENT_CONFIGURATIONS_SIZE:
            sys.exit(f"{args.restore_client_config} is {len(restore)} bytes, expected "
                     f"{CLIENT_CONFIGURATIONS_SIZE} -- not a ClientConfigurations backup.")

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
        print(f"Arm {devices[0].serial}:")
        cfg = report(sdk)
        print(f"  backup of this configuration: {backup(devices[0].serial, cfg)}")

        writing = (robot_config is not None or args.write_config_select is not None
                   or restore is not None or args.torque_sensors is not None)
        if not writing:
            print("\nRead-only. See --help for the write options.")
            return
        if sdk.get_trajectory_torque_mode() == 1:
            sys.exit("\nThe arm is in torque mode -- stop the bridge first. Not writing.")

        # kinova-ros starts the control API before sending any command.
        sdk.start_control_api()
        if robot_config is not None:
            confirm(f"call SetRobotConfiguration({robot_config}) "
                    f"[{ROBOT_CONFIG_NAMES[robot_config]}]")
            sdk.set_robot_configuration(robot_config)
        elif args.write_config_select is not None:
            n = args.write_config_select
            confirm(f"write ClientConfigurations with RobotConfigSelect = "
                    f"{ROBOT_CONFIG_NAMES[n]} ({n}), all other fields unchanged")
            sdk.set_client_configurations(
                with_client_config_int(cfg, CLIENT_CONFIG_ROBOT_CONFIG_SELECT_OFFSET, n))
        elif args.torque_sensors is not None:
            value = 1 if args.torque_sensors == "on" else 0
            confirm(f"write ClientConfigurations with TorqueSensorsEnable = {value}, "
                    "all other fields unchanged")
            sdk.set_client_configurations(
                with_client_config_int(cfg, CLIENT_CONFIG_TORQUE_SENSORS_ENABLE_OFFSET, value))
        else:
            confirm(f"write ClientConfigurations from {args.restore_client_config}")
            sdk.set_client_configurations(restore)

        print("\nWritten. Configuration now reads:")
        report(sdk)
        print("\nPower-cycle the arm (off, wait ~10 s, on), then rerun this report and "
              "check the robot type and joint 7.")
    finally:
        sdk.close_api()


if __name__ == "__main__":
    main()
