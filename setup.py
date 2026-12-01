import glob

from setuptools import find_packages, setup

package_name = 'gen2_torque_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob.glob('launch/*.launch.py')),
        # Kinova's Gen2 USB SDK (from kinova-ros), so nothing at runtime
        # depends on a ROS 1 checkout. See kinova_sdk.candidate_lib_dirs.
        ('share/' + package_name + '/lib/x86_64-linux-gnu',
            glob.glob('lib/x86_64-linux-gnu/*.so')),
        ('share/' + package_name + '/lib', ['lib/LICENSE.kinova']),
        ('share/' + package_name + '/udev', glob.glob('udev/*.rules')),
        # Torque correction tables (torque_correction.py), per arm.
        ('share/' + package_name + '/config',
            glob.glob('config/*.csv') + glob.glob('config/*.json') + glob.glob('config/*.urdf')),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Kat Allen',
    maintainer_email='kat.allen@tufts.edu',
    description='ROS 2 joint-torque bridge for the Kinova Gen2 JACO',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'gen2_torque_node = gen2_torque_control.gen2_torque_control_node:main',
        ],
    },
)
