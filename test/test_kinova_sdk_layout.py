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
    assert ctypes.sizeof(k.SensorsInfo) == 60
    assert ctypes.sizeof(k.SystemError) == 236
    assert k.SystemError.ErrorType.offset == 4
    assert k.SystemError.SystemTime.offset == 16
    assert k.SystemError.LayerErrorStatus.offset == 20
    assert k.SystemError.LifeTime.offset == 28
    assert k.SystemError.DataCount.offset == 32
    assert k.SystemError.Data.offset == 36
    assert len(k.ERROR_LOGGER_TYPE_NAMES) == 18
    assert k.ERROR_LOGGER_TYPE_NAMES[5] == "Actuator_Temperature"
    assert k.ERROR_LOGGER_TYPE_NAMES[16] == "RobotStatus_Build_Incomplete"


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
    # with_client_config_int changes exactly that field
    changed = k.with_client_config_int(raw, k.CLIENT_CONFIG_ROBOT_CONFIG_SELECT_OFFSET, 4)
    assert k.client_config_int(changed, k.CLIENT_CONFIG_ROBOT_CONFIG_SELECT_OFFSET) == 4
    diff = [i for i, (a, b) in enumerate(zip(raw, changed)) if a != b]
    off = k.CLIENT_CONFIG_ROBOT_CONFIG_SELECT_OFFSET
    assert diff and all(off <= i < off + 4 for i in diff)
    assert ctypes.sizeof(k.ClientConfigurationsByValue) == k.CLIENT_CONFIGURATIONS_SIZE


def test_connected_actuator_count():
    general = bytearray(k.GENERAL_INFORMATIONS_SIZE)
    off = k.GENERAL_INFO_CONNECTED_ACTUATOR_COUNT_OFFSET
    general[off:off + 2] = (7).to_bytes(2, "little")
    assert k.connected_actuator_count(bytes(general)) == 7
    general[72:76] = (0x60204).to_bytes(4, "little")
    general[76:80] = (3).to_bytes(4, "little")
    assert k.main_firmware_version(bytes(general)) == (0x60204, 3)


@pytest.mark.skipif(not HAVE_LIBS, reason="Kinova SDK .so not found")
def test_all_symbols_resolve():
    sdk = k.KinovaSdk(LIB_DIR)
    assert set(sdk._fn) == set(k._SIGNATURES)
