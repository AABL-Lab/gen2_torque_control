import os
import sys

# Make `import fake_sdk` work from the test files.
sys.path.insert(0, os.path.dirname(__file__))
# Test this source tree, not a gen2_torque_control already installed in
# install/ (a sourced workspace puts that on PYTHONPATH ahead of the CWD).
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
