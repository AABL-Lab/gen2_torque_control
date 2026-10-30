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
            "gravity_payload": LaunchConfiguration("gravity_payload"),
            "ignore_silent_joints": LaunchConfiguration("ignore_silent_joints"),
            "torque_robot_protection": LaunchConfiguration("torque_robot_protection"),
            "traj_kp": LaunchConfiguration("traj_kp"),
            "traj_path_tol_deg": LaunchConfiguration("traj_path_tol_deg"),
            "traj_goal_tol_deg": LaunchConfiguration("traj_goal_tol_deg"),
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
            "gravity_payload", default_value="[0.55, 0.0, 0.0, 0.0]",
            description="Firmware gravity payload [mass_kg, com_x, com_y, com_z] "
                        "(adaptor + Robotiq 2F-85)"),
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
            "traj_kp", default_value="2.0",
            description="FollowJointTrajectory position-error gain [1/s] added to the "
                        "trajectory's own velocity."),
        DeclareLaunchArgument(
            "traj_path_tol_deg", default_value="10.0",
            description="Default per-joint path tolerance [deg] when a goal sets none."),
        DeclareLaunchArgument(
            "traj_goal_tol_deg", default_value="2.0",
            description="Default per-joint goal tolerance [deg] when a goal sets none."),
        OpaqueFunction(function=_bridge_node),
    ])
