import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from gen2_torque_control.kinova_sdk import default_lib_dir


def _bridge_node(context, *args, **kwargs):
    # Resolved here rather than in the node: the SDK's command layer
    # dlopen()s its comm layer by bare file name, so the directory has to be
    # on LD_LIBRARY_PATH from the moment the process starts.
    explicit = LaunchConfiguration("kinova_lib_dir").perform(context)
    lib_dir = os.path.expanduser(explicit) if explicit else default_lib_dir()
    return [Node(
        package="gen2_torque_control",
        executable="gen2_torque_node",
        name="gen2_torque_node",
        output="screen",
        parameters=[{
            "kinova_lib_dir": lib_dir,
            "control_rate_hz": float(LaunchConfiguration("control_rate_hz").perform(context)),
            "gravity_payload": LaunchConfiguration("gravity_payload"),
            "torque_correction_file": LaunchConfiguration("torque_correction_file"),
            "torque_correction_scale": float(
                LaunchConfiguration("torque_correction_scale").perform(context)),
            "gravity_correction_file": LaunchConfiguration("gravity_correction_file"),
            "gravity_correction_scale": float(
                LaunchConfiguration("gravity_correction_scale").perform(context)),
            "ignore_silent_joints": LaunchConfiguration("ignore_silent_joints"),
            "torque_robot_protection": LaunchConfiguration("torque_robot_protection"),
            "enable_mismatch_limit_nm": float(
                LaunchConfiguration("enable_mismatch_limit_nm").perform(context)),
            "zero_temp_warn_c": float(
                LaunchConfiguration("zero_temp_warn_c").perform(context)),
            "auto_reenable_per_min": int(
                LaunchConfiguration("auto_reenable_per_min").perform(context)),
            "gripper_port": LaunchConfiguration("gripper_port"),
            # int(): the node declares these as integers, and a launch
            # argument is always a string.
            "gripper_force": int(LaunchConfiguration("gripper_force").perform(context)),
            "gripper_speed": int(LaunchConfiguration("gripper_speed").perform(context)),
        }],
        remappings=[
            ("joint_states", "/gen2/joint_states_lowlevel"),
        ],
        additional_env={
            "LD_LIBRARY_PATH": os.pathsep.join(
                p for p in (lib_dir, os.environ.get("LD_LIBRARY_PATH", "")) if p),
        },
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "kinova_lib_dir", default_value="",
            description="Directory holding USBCommandLayerUbuntu.so / USBCommLayerUbuntu.so. "
                        "Empty: this package's installed copy "
                        "(see kinova_sdk.candidate_lib_dirs)."),
        DeclareLaunchArgument(
            "control_rate_hz", default_value="50.0",
            description="Torque command and feedback rate, Hz. 50: on arm -0 the firmware "
                        "drops out of torque mode at random with commands at 100 Hz, and not "
                        "at 50 Hz (tools/api_hold_test.py, 2026-12-09; see README). The "
                        "*_every tick counts assume 50 Hz."),
        DeclareLaunchArgument(
            "gravity_payload", default_value="[0.56, 0.0, 0.0, -0.159]",
            description="Firmware gravity payload [mass_kg, com_x, com_y, com_z]. Default: "
                        "arm -0 (adaptor + Robotiq 2F-85), fitted -- see README 'Gravity "
                        "correction'. gravity_correction_file must match it."),
        DeclareLaunchArgument(
            "torque_correction_file", default_value="ripple_arm0.csv",
            description="Angle-indexed torque correction table: a path, or a file name in "
                        "this package's config/. Default: arm -0's sensor ripple. '' = none."),
        DeclareLaunchArgument(
            "torque_correction_scale", default_value="1.0",
            description="Multiplies the correction table's offsets, 0..1.5 "
                        "(0 = off, 0.5 = cautious first test)."),
        DeclareLaunchArgument(
            "gravity_correction_file", default_value="gravity_correction_arm0.json",
            description="Pinocchio correction to the firmware's gravity model: a path, or a "
                        "file name in config/. Default: arm -0's. '' = none. gravity_payload "
                        "must match the payload it was fitted for (the bridge won't start "
                        "otherwise)."),
        DeclareLaunchArgument(
            "gravity_correction_scale", default_value="1.0",
            description="Multiplies the gravity correction, 0..1.5 (0 = off, 0.5 = cautious "
                        "first test)."),
        DeclareLaunchArgument(
            "ignore_silent_joints", default_value="[-1]",
            description="0-based joints allowed to report no data without blocking "
                        "torque enable, e.g. '[6]' for joint 7. '[-1]' means none."),
        DeclareLaunchArgument(
            "torque_robot_protection", default_value="-1",
            description="SetTorqueRobotProtection level applied on enable; -1 = don't set "
                        "(firmware's own). Choose with torque_switch_probe.py "
                        "--robot-protection."),
        DeclareLaunchArgument(
            "enable_mismatch_limit_nm", default_value="2.0",
            description="Refuse torque enable if any joint's torque sensor is further than "
                        "this (N*m) from the firmware's gravity estimate -- the firmware "
                        "itself drops out of torque mode at about 2 N*m. 0 = no check."),
        DeclareLaunchArgument(
            "zero_temp_warn_c", default_value="10.0",
            description="Warn when an actuator's temperature has moved more than this (C) "
                        "since zero_torque_sensors -- joint 2's sensor drifts with heat. "
                        "0 = no warning."),
        DeclareLaunchArgument(
            "auto_reenable_per_min", default_value="2",
            description="Re-enable torque automatically after the firmware drops it on its "
                        "own, at most this many times per minute; 0 = off (use 0 with "
                        "tools/dropout_test.py)."),
        DeclareLaunchArgument(
            "gripper_port", default_value="/dev/robotiq_2f85",
            description="Serial port of the Robotiq 2F-85's RS-485 adapter "
                        "(udev/11-robotiq-2f85.rules); '' = no gripper."),
        DeclareLaunchArgument(
            "gripper_force", default_value="0",
            description="Robotiq grip force, 0..255; 0 = gentlest (still firm) and "
                        "quiet. Higher grips harder but hums while holding."),
        DeclareLaunchArgument(
            "gripper_speed", default_value="128",
            description="Robotiq open/close speed, 0..255."),
        OpaqueFunction(function=_bridge_node),
    ])
