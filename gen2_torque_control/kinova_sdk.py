"""
kinova_sdk.py
─────────────
Thin ctypes wrapper around Kinova's Gen2 (JACO2/MICO2) USB SDK -- the same
prebuilt USBCommandLayerUbuntu.so / USBCommLayerUbuntu.so that kinova-ros's
ROS 1 kinova_driver dlopen()s (see kinova_driver/src/kinova_api.cpp). No
rclpy here, so this can be unit-tested and faked without a ROS graph.

Struct layouts mirror kinova_driver/include/kinova/KinovaTypes.h and
Kinova.API.USBCommLayerUbuntu.h. All exported functions are extern "C";
C++ reference parameters (Foo&) are pointers in the ABI, so they're passed
with ctypes.byref().

Units are the SDK's own: degrees, degrees/s, N*m. Unit conversion to
URDF radians is the node's job, not this module's.

Not thread-safe: the SDK holds one global USB session. Callers must
serialise every call (the node does this with its _sdk_lock).
"""

from __future__ import annotations

import ctypes
import os
from typing import Optional, Sequence

NO_ERROR_KINOVA = 1
# InitAPI's result when no arm is visible on USB (Kinova.API.USBCommLayerUbuntu.h).
ERROR_NO_DEVICE_FOUND = 1015
# Returned by some setters on a benign "normal NACK" (see
# kinova_comm.cpp's setRobotCOMParam); not treated as an error there.
JACO_NACK_NORMAL = 2005

COMMAND_SIZE = 70
MAX_ACTUATORS = 7
GRAVITY_PARAM_SIZE = 42
GRAVITY_PAYLOAD_SIZE = 4
SERIAL_LENGTH = 20
MAX_KINOVA_DEVICE = 20

# GENERALCONTROL_TYPE
POSITION = 0
TORQUE = 1

# TORQUECONTROL_TYPE
DIRECTTORQUE = 0
IMPEDANCEANGULAR = 1
IMPEDANCECARTESIAN = 2

# GRAVITY_TYPE
MANUAL_INPUT = 0
OPTIMAL = 1

# POSITION_TYPE
ANGULAR_POSITION = 2

# HAND_MODE
HAND_NOMOVEMENT = 0

# Actuator bus addresses, joint_1..joint_7, used by SetTorqueZero (see
# kinova_comm.cpp's setZeroTorque). Joint 7 is 25, not 22.
ACTUATOR_ADDRESSES = (16, 17, 18, 19, 20, 21, 25)

USB_COMMAND_LIBRARY = "USBCommandLayerUbuntu.so"
USB_COMM_LIBRARY = "USBCommLayerUbuntu.so"
# (comm layer, command layer) file names. The first pair is kinova-ros's
# copy (API 5.2.0, bundled in lib/); the second is Kinova's own SDK 1.5.1
# KinovaAPI-6.1.0 .deb, which has identical struct layouts.
LIBRARY_NAME_PAIRS = (
    (USB_COMM_LIBRARY, USB_COMMAND_LIBRARY),
    ("Kinova.API.CommLayerUbuntu.so", "Kinova.API.USBCommandLayerUbuntu.so"),
)


def library_names_in(lib_dir: str) -> Optional[tuple[str, str]]:
    """The (comm, command) pair present in lib_dir, or None."""
    for pair in LIBRARY_NAME_PAIRS:
        if all(os.path.isfile(os.path.join(lib_dir, n)) for n in pair):
            return pair
    return None


class AngularInfo(ctypes.Structure):
    _fields_ = [(f"Actuator{i}", ctypes.c_float) for i in range(1, 8)]

    def to_list(self) -> list[float]:
        return [getattr(self, f"Actuator{i}") for i in range(1, 8)]

    @classmethod
    def from_list(cls, values: Sequence[float]) -> "AngularInfo":
        info = cls()
        for i, v in enumerate(values):
            setattr(info, f"Actuator{i + 1}", float(v))
        return info


class CartesianInfo(ctypes.Structure):
    _fields_ = [(n, ctypes.c_float) for n in ("X", "Y", "Z", "ThetaX", "ThetaY", "ThetaZ")]


class FingersPosition(ctypes.Structure):
    _fields_ = [(f"Finger{i}", ctypes.c_float) for i in range(1, 4)]


class AngularPosition(ctypes.Structure):
    _fields_ = [("Actuators", AngularInfo), ("Fingers", FingersPosition)]


class SensorsInfo(ctypes.Structure):
    """KinovaTypes.h SensorsInfo: 15 floats."""
    _fields_ = ([(n, ctypes.c_float) for n in (
        "Voltage", "Current", "AccelerationX", "AccelerationY", "AccelerationZ")]
        + [(f"ActuatorTemp{i}", ctypes.c_float) for i in range(1, 8)]
        + [(f"FingerTemp{i}", ctypes.c_float) for i in range(1, 4)])


class Limitation(ctypes.Structure):
    _fields_ = [(n, ctypes.c_float) for n in (
        "speedParameter1", "speedParameter2", "speedParameter3",
        "forceParameter1", "forceParameter2", "forceParameter3",
        "accelerationParameter1", "accelerationParameter2", "accelerationParameter3",
    )]


class UserPosition(ctypes.Structure):
    _fields_ = [
        ("Type", ctypes.c_int),              # POSITION_TYPE
        ("Delay", ctypes.c_float),
        ("CartesianPosition", CartesianInfo),
        ("Actuators", AngularInfo),
        ("HandMode", ctypes.c_int),          # HAND_MODE
        ("Fingers", FingersPosition),
    ]


class TrajectoryPoint(ctypes.Structure):
    _fields_ = [
        ("Position", UserPosition),
        ("LimitationsActive", ctypes.c_int),
        ("SynchroType", ctypes.c_int),
        ("Limitations", Limitation),
    ]


class TrajectoryFIFO(ctypes.Structure):
    _fields_ = [
        ("TrajectoryCount", ctypes.c_uint),
        ("UsedPercentage", ctypes.c_float),
        ("MaxSize", ctypes.c_uint),
    ]


class QuickStatus(ctypes.Structure):
    _fields_ = [(n, ctypes.c_ubyte) for n in (
        "Finger1Status", "Finger2Status", "Finger3Status", "RetractType",
        "RetractComplexity", "ControlEnableStatus", "ControlActiveModule",
        "ControlFrameType", "CartesianFaultState", "ForceControlStatus",
        "CurrentLimitationStatus", "RobotType", "RobotEdition", "TorqueSensorsStatus",
    )]


ERROR_LAYER_COUNT = 7
ERROR_DATA_COUNT_MAX = 50


class SystemError(ctypes.Structure):
    """One entry of the arm's error log (kept in its flash memory)."""
    _fields_ = [
        ("ErrorHeader", ctypes.c_uint),
        ("ErrorType", ctypes.c_int),               # errorLoggerType
        ("FirmwareVersion", ctypes.c_int),
        ("KeosVersion", ctypes.c_int),
        ("SystemTime", ctypes.c_uint),
        ("LayerErrorStatus", ctypes.c_bool * ERROR_LAYER_COUNT),
        ("LifeTime", ctypes.c_int),
        ("DataCount", ctypes.c_int),
        ("Data", ctypes.c_uint * ERROR_DATA_COUNT_MAX),
    ]


# errorLoggerType (KinovaTypes.h), in enum order.
ERROR_LOGGER_TYPE_NAMES = (
    "ERROR_NOTINITIALIZED", "keos_err1", "keos_err2", "keos_err3", "User_err_start_marker",
    "Actuator_Temperature", "Actuator_TemperatureOK", "Finger_Temperature",
    "Finger_TemperatureOK", "voltage", "voltageOK", "current_FingersClosing",
    "current_FingersOpening", "current_FingersOK", "current_Actuators",
    "current_ActuatorsOK", "RobotStatus_Build_Incomplete", "errorLogger_END",
)


class PeripheralInfo(ctypes.Structure):
    _fields_ = [(n, ctypes.c_uint) for n in (
        "Handle", "Type", "Port", "Address", "CodeVersion")]


MAX_INVENTORY = 15
PeripheralInventory = PeripheralInfo * MAX_INVENTORY

# PERIPHERAL_TYPE (KinovaTypes.h)
PERIPHERAL_TYPE_NAMES = {
    0: "NONE", 1: "ANY", 2: "UNKNOWN",
    100: "ACTUATOR_GENERIC", 101: "ACTUATOR_BIG_19NM", 102: "ACTUATOR_BIG_37NM",
    103: "ACTUATOR_SMALL_7NM", 104: "ACTUATOR_K75_SINUS", 105: "ACTUATOR_K75PLUS_SINUS",
    106: "ACTUATOR_K58_SINUS", 107: "ACTUATOR_A58_SINUS_AURIS",
    108: "ACTUATOR_A75PLUS_SINUS_AURIS", 109: "ACTUATOR_A75_SINUS_AURIS",
    200: "LINEAR_ACTUATOR_GENERIC", 201: "LINEAR_ACTUATOR_120N",
    300: "JOYSTICK", 301: "VIRTUAL_JOYSTICK", 302: "KINOVA_JOYSTICK_3AXIS",
    303: "UNIVERSAL_INTERFACE_V2", 400: "CAN_INTERFACE",
}


# ROBOT_TYPE (KinovaTypes.h)
ROBOT_TYPE_NAMES = {
    0: "JACOV1_ASSISTIVE", 1: "MICO_6DOF_SERVICE", 2: "MICO_4DOF_SERVICE",
    3: "JACOV2_6DOF_SERVICE", 4: "JACOV2_4DOF_SERVICE", 5: "MICO_6DOF_ASSISTIVE",
    6: "JACOV2_6DOF_ASSISTIVE", 7: "SPHERICAL_6DOF_SERVICE", 8: "SPHERICAL_7DOF_SERVICE",
    254: "GENERIC_ROBOT", 255: "ROBOT_ERROR",
}
SPHERICAL_7DOF_SERVICE = 8

# GeneralInformations / ClientConfigurations are only fetched (kinova-ros
# fetches them during connect), not parsed beyond the model string, so they
# are opaque buffers of sizeof() from the real headers (g++, x86_64).
GENERAL_INFORMATIONS_SIZE = 920
CLIENT_CONFIGURATIONS_SIZE = 2480
CLIENT_CONFIG_MODEL_OFFSET = 80
CLIENT_CONFIG_ROBOT_CONFIG_SELECT_OFFSET = 1688   # int
CLIENT_CONFIG_TORQUE_SENSORS_ENABLE_OFFSET = 1692  # int

# SetRobotConfiguration IDs (KinovaTypes.h ROBOT_CONFIG_*).
ROBOT_CONFIG_SPHERICAL_7DOF_SERVICE = 8
GeneralInformationsBuffer = ctypes.c_ubyte * GENERAL_INFORMATIONS_SIZE
ClientConfigurationsBuffer = ctypes.c_ubyte * CLIENT_CONFIGURATIONS_SIZE
GENERAL_INFO_CONNECTED_ACTUATOR_COUNT_OFFSET = 88  # unsigned short
GENERAL_INFO_CODE_VERSION_OFFSET = 72   # unsigned int, main (base) firmware version
GENERAL_INFO_CODE_REVISION_OFFSET = 76  # unsigned int


class ClientConfigurationsByValue(ctypes.Structure):
    """SetClientConfigurations takes the struct by value."""
    _fields_ = [("raw", ClientConfigurationsBuffer)]


API_VERSION_COUNT = 3


class KinovaDevice(ctypes.Structure):
    _fields_ = [
        ("SerialNumber", ctypes.c_char * SERIAL_LENGTH),
        ("Model", ctypes.c_char * SERIAL_LENGTH),
        ("VersionMajor", ctypes.c_int),
        ("VersionMinor", ctypes.c_int),
        ("VersionRelease", ctypes.c_int),
        ("DeviceType", ctypes.c_int),
        ("DeviceID", ctypes.c_int),
    ]

    @property
    def serial(self) -> str:
        return self.SerialNumber.decode(errors="replace").strip("\x00 ")


CommandArray = ctypes.c_float * COMMAND_SIZE
GravityParamArray = ctypes.c_float * GRAVITY_PARAM_SIZE
PayloadArray = ctypes.c_float * GRAVITY_PAYLOAD_SIZE
DeviceArray = KinovaDevice * MAX_KINOVA_DEVICE

_P = ctypes.POINTER
_I = ctypes.c_int

# name -> argtypes. Every function returns int (an error code, except
# GetDevices which returns the device count).
_SIGNATURES: dict[str, list] = {
    "InitAPI": [],
    "CloseAPI": [],
    "RefresDevicesList": [],  # sic -- the SDK's own spelling
    "GetDevices": [DeviceArray, _P(_I)],
    "SetActiveDevice": [KinovaDevice],
    "GetAPIVersion": [ctypes.c_int * API_VERSION_COUNT],
    "GetGeneralInformations": [_P(GeneralInformationsBuffer)],
    "GetClientConfigurations": [_P(ClientConfigurationsBuffer)],
    "GetQuickStatus": [_P(QuickStatus)],
    "GetSensorsInfo": [_P(SensorsInfo)],
    "GetSystemErrorCount": [_P(ctypes.c_uint)],
    "GetSystemError": [ctypes.c_uint, _P(SystemError)],
    "SetRobotConfiguration": [_I],
    "SetClientConfigurations": [ClientConfigurationsByValue],
    "GetPeripheralInventory": [PeripheralInventory],
    "StartControlAPI": [],
    "StopControlAPI": [],
    "SetAngularControl": [],
    "SwitchTrajectoryTorque": [_I],
    "GetTrajectoryTorqueMode": [_P(_I)],
    "SetTorqueControlType": [_I],
    "SendAngularTorqueCommand": [CommandArray],
    "SetTorqueSafetyFactor": [ctypes.c_float],
    "SetTorqueInactivityType": [_I],
    "SetTorqueRobotProtection": [_I],
    "SetTorqueZero": [_I],
    "SetGravityType": [_I],
    "SetGravityPayload": [PayloadArray],
    "SetGravityOptimalZParam": [GravityParamArray],
    "SetGravityManualInputParam": [GravityParamArray],
    "GetAngularTorqueGravityEstimation": [CommandArray],
    "GetAngularPosition": [_P(AngularPosition)],
    "GetAngularVelocity": [_P(AngularPosition)],
    "GetAngularForce": [_P(AngularPosition)],
    "GetAngularForceGravityFree": [_P(AngularPosition)],
    "GetAngularCurrent": [_P(AngularPosition)],
    "SendAdvanceTrajectory": [TrajectoryPoint],
    "EraseAllTrajectories": [],
    "GetGlobalTrajectoryInfo": [_P(TrajectoryFIFO)],
}


class KinovaSdkError(RuntimeError):
    """An SDK call returned something other than NO_ERROR_KINOVA."""

    def __init__(self, func: str, code: int) -> None:
        super().__init__(f"{func} returned error code {code}")
        self.func = func
        self.code = code


class KinovaSdkLoadError(OSError):
    """The SDK's .so files couldn't be found or loaded -- a setup problem,
    not a lost connection to the arm."""


LIB_DIR_ENV = "KINOVA_SDK_LIB_DIR"

# Fallbacks after the installed copy: kinova-ros's own lib dir, in its
# current and previous checkout locations.
_FALLBACK_LIB_DIRS = (
    "~/sandbox/third_party/kinova-ros/kinova_driver/lib/x86_64-linux-gnu",
    "~/sandbox/src/kinova-ros/kinova_driver/lib/x86_64-linux-gnu",
)


def _installed_lib_dir() -> Optional[str]:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(
            get_package_share_directory("gen2_torque_control"), "lib", "x86_64-linux-gnu")
    except Exception:
        return None


def candidate_lib_dirs(explicit: str = "") -> list[str]:
    """Where to look for the SDK, in order: explicit path, $KINOVA_SDK_LIB_DIR,
    this package's installed copy, then kinova-ros checkouts."""
    dirs = [explicit, os.environ.get(LIB_DIR_ENV, ""), _installed_lib_dir() or "",
            *_FALLBACK_LIB_DIRS]
    return [os.path.expanduser(d) for d in dirs if d]


def resolve_lib_dir(explicit: str = "") -> str:
    """First candidate directory that holds a complete SDK library pair."""
    tried = candidate_lib_dirs(explicit)
    for d in tried:
        if library_names_in(d):
            return d
    raise KinovaSdkLoadError(
        f"Kinova SDK (any of {list(LIBRARY_NAME_PAIRS)}) not found in any of: "
        f"{tried}. Rebuild gen2_torque_control (it installs its own copy), or set "
        f"kinova_lib_dir / ${LIB_DIR_ENV}.")


def default_lib_dir() -> str:
    """resolve_lib_dir(), or the first candidate if none has the libraries
    (so callers get a path to report rather than an exception)."""
    try:
        return resolve_lib_dir()
    except KinovaSdkLoadError:
        return candidate_lib_dirs()[0]


def client_config_model(raw: bytes) -> str:
    field = raw[CLIENT_CONFIG_MODEL_OFFSET:CLIENT_CONFIG_MODEL_OFFSET + SERIAL_LENGTH]
    return field.split(b"\x00", 1)[0].decode(errors="replace").strip()


def client_config_int(raw: bytes, offset: int) -> int:
    return int.from_bytes(raw[offset:offset + 4], "little", signed=True)


def with_client_config_int(raw: bytes, offset: int, value: int) -> bytes:
    """Copy of raw with one int field replaced."""
    out = bytearray(raw)
    out[offset:offset + 4] = int(value).to_bytes(4, "little", signed=True)
    return bytes(out)


def main_firmware_version(general_info: bytes) -> tuple[int, int]:
    """(CodeVersion, CodeRevision) of the base's main firmware."""
    def u32(off):
        return int.from_bytes(general_info[off:off + 4], "little")
    return u32(GENERAL_INFO_CODE_VERSION_OFFSET), u32(GENERAL_INFO_CODE_REVISION_OFFSET)


def connected_actuator_count(general_info: bytes) -> int:
    off = GENERAL_INFO_CONNECTED_ACTUATOR_COUNT_OFFSET
    return int.from_bytes(general_info[off:off + 2], "little")


def reexec_with_ld_library_path(lib_dir: str) -> None:
    """For standalone tools: the SDK's command layer dlopen()s its comm layer
    by bare file name, which only searches LD_LIBRARY_PATH as set at process
    start -- so re-exec the current script once with lib_dir on it (what
    gen2_torque_control.launch.py does for the node)."""
    import sys
    current = os.environ.get("LD_LIBRARY_PATH", "")
    if lib_dir in current.split(os.pathsep):
        return
    env = dict(os.environ, LD_LIBRARY_PATH=os.pathsep.join(p for p in (lib_dir, current) if p))
    os.execve(sys.executable, [sys.executable, *sys.argv], env)


def _float_array(array_type, values: Sequence[float]):
    arr = array_type()
    if len(values) > len(arr):
        raise ValueError(f"{len(values)} values don't fit in a {len(arr)}-float array")
    for i, v in enumerate(values):
        arr[i] = float(v)
    return arr


class KinovaSdk:
    """Loads the Gen2 USB SDK and exposes the subset springcontroller needs."""

    def __init__(self, lib_dir: Optional[str] = None) -> None:
        self.lib_dir = resolve_lib_dir(lib_dir or "")
        # The comm layer must be loaded first and RTLD_GLOBAL, same as
        # kinova_api.cpp's loadLibraries() order. The command layer also
        # dlopen()s the comm layer itself by bare file name, so lib_dir must
        # be on LD_LIBRARY_PATH from process start (the launch file sets it).
        mode = ctypes.RTLD_GLOBAL
        comm_name, command_name = library_names_in(self.lib_dir)
        try:
            self._comm = ctypes.CDLL(os.path.join(self.lib_dir, comm_name), mode=mode)
            self._lib = ctypes.CDLL(os.path.join(self.lib_dir, command_name), mode=mode)
        except OSError as exc:
            raise KinovaSdkLoadError(f"Could not load the Kinova SDK from {self.lib_dir}: {exc}")
        self._fn = {}
        for name, argtypes in _SIGNATURES.items():
            fn = getattr(self._lib, name)
            fn.argtypes = argtypes
            fn.restype = ctypes.c_int
            self._fn[name] = fn

    def _call(self, name: str, *args, ok_codes: tuple[int, ...] = (NO_ERROR_KINOVA,)) -> int:
        code = self._fn[name](*args)
        if code not in ok_codes:
            raise KinovaSdkError(name, code)
        return code

    # ── Session ───────────────────────────────────────────────────────────────

    def init_api(self) -> None:
        self._call("InitAPI")

    def close_api(self) -> None:
        self._call("CloseAPI")

    def get_devices(self) -> list[KinovaDevice]:
        self._call("RefresDevicesList")
        devices = DeviceArray()
        result = ctypes.c_int(0)
        count = self._fn["GetDevices"](devices, ctypes.byref(result))
        if result.value != NO_ERROR_KINOVA:
            raise KinovaSdkError("GetDevices", result.value)
        return [devices[i] for i in range(max(0, min(count, MAX_KINOVA_DEVICE)))]

    def set_active_device(self, device: KinovaDevice) -> None:
        self._call("SetActiveDevice", device)

    def get_api_version(self) -> tuple[int, ...]:
        version = (ctypes.c_int * API_VERSION_COUNT)()
        self._call("GetAPIVersion", version)
        return tuple(version)

    def get_general_informations(self) -> bytes:
        buf = GeneralInformationsBuffer()
        self._call("GetGeneralInformations", ctypes.byref(buf))
        return bytes(buf)

    def get_client_configurations(self) -> bytes:
        buf = ClientConfigurationsBuffer()
        self._call("GetClientConfigurations", ctypes.byref(buf))
        return bytes(buf)

    def get_client_model(self) -> str:
        """ClientConfigurations.Model, e.g. "j2s7s300" on a correctly set-up arm."""
        return client_config_model(self.get_client_configurations())

    def get_peripheral_inventory(self) -> list[PeripheralInfo]:
        """Devices the arm's base has detected on its bus (actuators, joystick...).
        Empty slots have Type 0 (NONE)."""
        inventory = PeripheralInventory()
        self._call("GetPeripheralInventory", inventory)
        return [p for p in inventory if p.Type != 0]

    def set_client_configurations(self, raw: bytes) -> None:
        """Writes the arm's whole stored ClientConfigurations (persistent).
        raw must be a full struct as returned by get_client_configurations."""
        if len(raw) != CLIENT_CONFIGURATIONS_SIZE:
            raise ValueError(f"ClientConfigurations must be {CLIENT_CONFIGURATIONS_SIZE} bytes")
        config = ClientConfigurationsByValue()
        ctypes.memmove(config.raw, raw, CLIENT_CONFIGURATIONS_SIZE)
        self._call("SetClientConfigurations", config)

    def set_robot_configuration(self, config_id: int) -> None:
        """Writes the arm's stored robot configuration (ROBOT_CONFIG_*).
        Persistent; takes effect after the arm is power-cycled."""
        self._call("SetRobotConfiguration", config_id)

    def get_quick_status(self) -> QuickStatus:
        status = QuickStatus()
        self._call("GetQuickStatus", ctypes.byref(status))
        return status

    # ── Diagnostics: sensors and the arm's error log ──────────────────────────

    def get_system_error_count(self) -> int:
        count = ctypes.c_uint(0)
        self._call("GetSystemErrorCount", ctypes.byref(count))
        return count.value

    def get_system_error(self, index: int) -> SystemError:
        err = SystemError()
        self._call("GetSystemError", ctypes.c_uint(index), ctypes.byref(err))
        return err

    def start_control_api(self) -> None:
        self._call("StartControlAPI")

    def stop_control_api(self) -> None:
        self._call("StopControlAPI")

    # ── Torque mode ───────────────────────────────────────────────────────────

    def switch_trajectory_torque(self, torque: bool) -> None:
        self._call("SwitchTrajectoryTorque", TORQUE if torque else POSITION)

    def get_trajectory_torque_mode(self) -> int:
        """1 while the arm is in torque mode, 0 in position (trajectory) mode."""
        mode = ctypes.c_int(-1)
        self._call("GetTrajectoryTorqueMode", ctypes.byref(mode))
        return mode.value

    def set_torque_control_type(self, control_type: int) -> None:
        self._call("SetTorqueControlType", control_type)

    def send_angular_torque_command(self, torques_nm: Sequence[float]) -> None:
        self._call("SendAngularTorqueCommand", _float_array(CommandArray, torques_nm))

    def set_torque_safety_factor(self, factor: float) -> None:
        self._call("SetTorqueSafetyFactor", float(factor))

    def set_torque_robot_protection(self, level: int) -> None:
        """Torque-mode protection level. Undocumented beyond the signature; kinova-ros
        binds it but never calls it. Live tests suggest some protection freezes the
        arm (back to position mode) on abrupt external torque, e.g. a press or bounce."""
        self._call("SetTorqueRobotProtection", int(level))

    def set_torque_inactivity_type(self, inactivity_type: int) -> None:
        """0: fall back to position mode, 1: zero torque, on command timeout."""
        self._call("SetTorqueInactivityType", inactivity_type)

    def set_torque_zero(self, actuator_address: int) -> None:
        self._call("SetTorqueZero", actuator_address)

    # ── Gravity model ─────────────────────────────────────────────────────────

    def set_gravity_type(self, gravity_type: int) -> None:
        self._call("SetGravityType", gravity_type)

    def set_gravity_payload(self, payload: Sequence[float]) -> None:
        """[mass_kg, com_x, com_y, com_z]"""
        if len(payload) != GRAVITY_PAYLOAD_SIZE:
            raise ValueError(f"payload must have {GRAVITY_PAYLOAD_SIZE} values")
        self._call("SetGravityPayload", _float_array(PayloadArray, payload))

    def set_gravity_optimal_z_param(self, params: Sequence[float]) -> None:
        self._call("SetGravityOptimalZParam", _float_array(GravityParamArray, params),
                   ok_codes=(NO_ERROR_KINOVA, JACO_NACK_NORMAL))

    def set_gravity_manual_input_param(self, params: Sequence[float]) -> None:
        self._call("SetGravityManualInputParam", _float_array(GravityParamArray, params),
                   ok_codes=(NO_ERROR_KINOVA, JACO_NACK_NORMAL))

    def get_angular_torque_gravity_estimation(self) -> list[float]:
        arr = CommandArray()
        self._call("GetAngularTorqueGravityEstimation", arr)
        return list(arr[:MAX_ACTUATORS])

    # ── Feedback (degrees, degrees/s, N*m) ────────────────────────────────────

    def _angular(self, name: str) -> list[float]:
        pos = AngularPosition()
        self._call(name, ctypes.byref(pos))
        return pos.Actuators.to_list()

    def get_angular_position(self) -> list[float]:
        return self._angular("GetAngularPosition")

    def get_angular_velocity(self) -> list[float]:
        return self._angular("GetAngularVelocity")

    def get_angular_force(self) -> list[float]:
        return self._angular("GetAngularForce")

    def get_angular_force_gravity_free(self) -> list[float]:
        return self._angular("GetAngularForceGravityFree")

    def get_angular_current(self) -> list[float]:
        """Motor current per actuator, A."""
        return self._angular("GetAngularCurrent")

    def get_sensors_info(self) -> dict:
        """Base voltage (V) and current (A), base accelerations (g), actuator
        and finger temperatures (deg C)."""
        info = SensorsInfo()
        self._call("GetSensorsInfo", ctypes.byref(info))
        return {
            "voltage_v": info.Voltage,
            "current_a": info.Current,
            "accel": [info.AccelerationX, info.AccelerationY, info.AccelerationZ],
            "actuator_temp_c": [getattr(info, f"ActuatorTemp{i}") for i in range(1, 8)],
            "finger_temp_c": [getattr(info, f"FingerTemp{i}") for i in range(1, 4)],
        }

    # ── High-level position moves ─────────────────────────────────────────────

    def set_angular_control(self) -> None:
        self._call("SetAngularControl")

    def send_angular_position(self, target_deg: Sequence[float],
                              speed_joints_123: float, speed_joints_4567: float) -> None:
        """Queue one ANGULAR_POSITION point with speed limits [deg/s]."""
        point = TrajectoryPoint()
        point.Position.Type = ANGULAR_POSITION
        point.Position.HandMode = HAND_NOMOVEMENT
        point.Position.Actuators = AngularInfo.from_list(target_deg)
        point.LimitationsActive = 1
        point.Limitations.speedParameter1 = float(speed_joints_123)
        point.Limitations.speedParameter2 = float(speed_joints_4567)
        self._call("SendAdvanceTrajectory", point)

    def erase_all_trajectories(self) -> None:
        self._call("EraseAllTrajectories")

    def get_trajectory_count(self) -> int:
        fifo = TrajectoryFIFO()
        self._call("GetGlobalTrajectoryInfo", ctypes.byref(fifo))
        return fifo.TrajectoryCount
