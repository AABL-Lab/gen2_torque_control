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
            "gravity_payload", default_value="[0.93, 0.0, 0.0, 0.0]",
            description="Firmware gravity payload [mass_kg, com_x, com_y, com_z] "
                        "(adaptor + Robotiq 2F-85)"),
        OpaqueFunction(function=_bridge_node),
    ])
