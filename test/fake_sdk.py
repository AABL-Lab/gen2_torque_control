"""In-memory stand-in for kinova_sdk.KinovaSdk, recording every call."""

from gen2_torque_control.kinova_sdk import (
    KinovaSdkError, QuickStatus, SPHERICAL_7DOF_SERVICE, SystemError,
)


class FakeDevice:
    def __init__(self, serial: str = "PJ00000001") -> None:
        self.serial = serial


class FakeSdk:

    def __init__(self) -> None:
        self.calls: list[str] = []
        self.torque_mode = 0
        self.position = [180.0] * 7
        self.velocity = [0.0] * 7
        self.force = [0.0] * 7
        self.gravity = [0.0] * 7
        self.current = [0.0] * 7
        self.temps = [30.0] * 7
        self.last_torque_cmd = None
        self.fail: set[str] = set()       # method names that raise
        self.refuse_torque_mode = False   # SwitchTrajectoryTorque accepted, mode stays 0
        self.devices = [FakeDevice()]
        self.robot_type = SPHERICAL_7DOF_SERVICE
        # Firmware diagnostics: the error log as (ErrorType, [data...]) and
        # QuickStatus fields to report.
        self.error_log: list[tuple[int, list[int]]] = []
        self.status_fields: dict[str, int] = {}
        self.voltage = 24.0

    def _rec(self, name: str) -> None:
        self.calls.append(name)
        if name in self.fail:
            raise KinovaSdkError(name, 99)

    def init_api(self): self._rec("init_api")
    def close_api(self): self._rec("close_api")

    def get_devices(self):
        self._rec("get_devices")
        return list(self.devices)

    def set_active_device(self, d): self._rec("set_active_device")

    def get_api_version(self):
        self._rec("get_api_version")
        return (5, 2, 0)

    def get_general_informations(self):
        self._rec("get_general_informations")
        return b""

    def get_client_model(self):
        self._rec("get_client_model")
        return "j2s7s300"

    def get_quick_status(self):
        self._rec("get_quick_status")
        status = QuickStatus()
        status.RobotType = self.robot_type
        for name, value in self.status_fields.items():
            setattr(status, name, value)
        return status

    def get_system_error_count(self):
        self._rec("get_system_error_count")
        return len(self.error_log)

    def get_system_error(self, index):
        self._rec(f"get_system_error({index})")
        err_type, data = self.error_log[index]
        err = SystemError()
        err.ErrorType = err_type
        err.DataCount = len(data)
        for i, d in enumerate(data):
            err.Data[i] = d
        return err

    def start_control_api(self): self._rec("start_control_api")
    def stop_control_api(self): self._rec("stop_control_api")
    def set_torque_control_type(self, t): self._rec("set_torque_control_type")
    def set_torque_safety_factor(self, f): self._rec("set_torque_safety_factor")
    def set_torque_inactivity_type(self, t): self._rec(f"set_torque_inactivity_type({t})")
    def set_torque_zero(self, a): self._rec(f"set_torque_zero({a})")

    def set_torque_robot_protection(self, level):
        self._rec(f"set_torque_robot_protection({level})")

    def set_gravity_type(self, t): self._rec("set_gravity_type")
    def set_gravity_payload(self, p): self._rec("set_gravity_payload")
    def set_gravity_optimal_z_param(self, p): self._rec("set_gravity_optimal_z_param")
    def set_gravity_manual_input_param(self, p): self._rec("set_gravity_manual_input_param")
    def set_angular_control(self): self._rec("set_angular_control")
    def erase_all_trajectories(self): self._rec("erase_all_trajectories")

    def send_angular_torque_command(self, t):
        self._rec("send_angular_torque_command")
        self.last_torque_cmd = list(t)

    def switch_trajectory_torque(self, torque):
        self._rec(f"switch_trajectory_torque({torque})")
        if not (torque and self.refuse_torque_mode):
            self.torque_mode = 1 if torque else 0

    def get_trajectory_torque_mode(self):
        self._rec("get_trajectory_torque_mode")
        return self.torque_mode

    def get_angular_position(self):
        self._rec("get_angular_position")
        return list(self.position)

    def get_angular_velocity(self):
        self._rec("get_angular_velocity")
        return list(self.velocity)

    def get_angular_force(self):
        self._rec("get_angular_force")
        return list(self.force)

    def get_angular_torque_gravity_estimation(self):
        self._rec("get_angular_torque_gravity_estimation")
        return list(self.gravity)

    def get_angular_current(self):
        self._rec("get_angular_current")
        return list(self.current)

    def get_sensors_info(self):
        self._rec("get_sensors_info")
        return {"voltage_v": self.voltage, "current_a": 0.5, "accel": [0.0, 0.0, -1.0],
                "actuator_temp_c": list(self.temps), "finger_temp_c": [0.0] * 3}

    def send_angular_position(self, target, s1, s2):
        self._rec("send_angular_position")
        self.move_target = list(target)
