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
    assert ctypes.sizeof(k.PeripheralInfo) == 20
    assert k.QuickStatus.RobotType.offset == 11
    assert k.QuickStatus.TorqueSensorsStatus.offset == 13


def test_client_configurations_fields():
    raw = bytearray(k.CLIENT_CONFIGURATIONS_SIZE)
    raw[k.CLIENT_CONFIG_MODEL_OFFSET:k.CLIENT_CONFIG_MODEL_OFFSET + 8] = b"j2s7s300"
    raw[k.CLIENT_CONFIG_ROBOT_CONFIG_SELECT_OFFSET:
        k.CLIENT_CONFIG_ROBOT_CONFIG_SELECT_OFFSET + 4] = (8).to_bytes(4, "little")
    raw[k.CLIENT_CONFIG_TORQUE_SENSORS_ENABLE_OFFSET:
        k.CLIENT_CONFIG_TORQUE_SENSORS_ENABLE_OFFSET + 4] = (1).to_bytes(4, "little")
    raw = bytes(raw)
    assert k.client_config_model(raw) == "j2s7s300"
    assert k.client_config_int(raw, k.CLIENT_CONFIG_ROBOT_CONFIG_SELECT_OFFSET) == 8
    assert k.client_config_int(raw, k.CLIENT_CONFIG_TORQUE_SENSORS_ENABLE_OFFSET) == 1


@pytest.mark.skipif(not HAVE_LIBS, reason="Kinova SDK .so not found")
def test_all_symbols_resolve():
    sdk = k.KinovaSdk(LIB_DIR)
    assert set(sdk._fn) == set(k._SIGNATURES)
