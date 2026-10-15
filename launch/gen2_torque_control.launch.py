import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULT_LIB_DIR = os.path.expanduser(
    '~/sandbox/src/kinova-ros/kinova_driver/lib/x86_64-linux-gnu')


def generate_launch_description():
    lib_dir = LaunchConfiguration('kinova_lib_dir')
    return LaunchDescription([
        DeclareLaunchArgument(
            'kinova_lib_dir', default_value=DEFAULT_LIB_DIR,
            description='Directory holding USBCommandLayerUbuntu.so / USBCommLayerUbuntu.so'),
        DeclareLaunchArgument(
            'gravity_payload', default_value='[0.93, 0.0, 0.0, 0.0]',
            description='Firmware gravity payload [mass_kg, com_x, com_y, com_z] '
                        '(adaptor + Robotiq 2F-85)'),
        Node(
            package='gen2_torque_control',
            executable='gen2_torque_node',
            name='gen2_torque_node',
            output='screen',
            parameters=[{
                'kinova_lib_dir': lib_dir,
                'gravity_payload': LaunchConfiguration('gravity_payload'),
            }],
            remappings=[
                ('joint_states', '/gen2/joint_states_lowlevel'),
            ],
            # The command layer dlopen()s the comm layer by bare file name.
            additional_env={
                'LD_LIBRARY_PATH': [lib_dir, ':', os.environ.get('LD_LIBRARY_PATH', '')],
            },
        ),
    ])
