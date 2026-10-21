"""ctypes layouts vs the SDK headers, and symbol resolution. Never calls InitAPI."""

import ctypes
import os

import pytest

from gen2_torque_control import kinova_sdk as k

LIB_DIR = k.default_lib_dir()
HAVE_LIBS = os.path.isfile(os.path.join(LIB_DIR, k.USB_COMMAND_LIBRARY))


def test_struct_sizes_match_headers():
    # Values from sizeof() on KinovaTypes.h / Kinova.API.USBCommLayerUbuntu.h
    # compiled with g++ on x86_64.
    assert ctypes.sizeof(k.TrajectoryPoint) == 120
    assert ctypes.sizeof(k.UserPosition) == 76
    assert ctypes.sizeof(k.AngularPosition) == 40
    assert ctypes.sizeof(k.KinovaDevice) == 60
    assert ctypes.sizeof(k.TrajectoryFIFO) == 12
    assert ctypes.sizeof(k.QuickStatus) == 14
    assert k.QuickStatus.RobotType.offset == 11
    assert k.QuickStatus.TorqueSensorsStatus.offset == 13


@pytest.mark.skipif(not HAVE_LIBS, reason="Kinova SDK .so not found")
def test_all_symbols_resolve():
    sdk = k.KinovaSdk(LIB_DIR)
    assert set(sdk._fn) == set(k._SIGNATURES)
