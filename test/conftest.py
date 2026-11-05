import os
import random
import sys

# Make `import fake_sdk` work from the test files.
sys.path.insert(0, os.path.dirname(__file__))
# Test this source tree, not a gen2_torque_control already installed in
# install/ (a sourced workspace puts that on PYTHONPATH ahead of the CWD).
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

# Isolate the in-process ROS tests (test_fjt_action.py) on a private DDS
# domain. On the default domain their action client also reaches a *real*
# gen2_torque_control node running on this machine and sends it goals --
# which happened once (goals were rejected on start tolerance, nothing
# moved). Must be set before rclpy.init(). Linux-safe domain IDs: 1..101.
os.environ["ROS_DOMAIN_ID"] = str(random.Random(os.getpid()).randint(60, 101))
os.environ.pop("ROS_LOCALHOST_ONLY", None)
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
