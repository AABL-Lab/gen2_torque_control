"""
firmware_diag.py
────────────────
The arm firmware's own view of what went wrong, for the log: its error log
(GetSystemErrorCount/GetSystemError, kept in the arm's flash), the
QuickStatus flags, and the power/temperature sensors. ROS-free; the
controller calls it with the SDK lock held and logs what it returns.

Nothing here may break the control loop: every SDK call is wrapped, and a
failure comes back as a text line instead of an exception.
"""

from __future__ import annotations

from typing import Optional

from gen2_torque_control.kinova_sdk import ERROR_LOGGER_TYPE_NAMES

# QuickStatus fields worth reporting (the finger/retract/robot-type fields
# say nothing about faults).
STATUS_FIELDS = (
    "ControlEnableStatus", "ControlActiveModule", "ControlFrameType",
    "CartesianFaultState", "ForceControlStatus", "CurrentLimitationStatus",
    "TorqueSensorsStatus",
)
# Data words shown per error-log entry (the struct holds up to 50).
DATA_WORDS = 8


def error_type_name(code: int) -> str:
    if 0 <= code < len(ERROR_LOGGER_TYPE_NAMES):
        return ERROR_LOGGER_TYPE_NAMES[code]
    return f"type {code}"


def describe_error(index: int, err) -> str:
    n = max(0, min(int(err.DataCount), len(err.Data)))
    data = [int(err.Data[i]) for i in range(min(n, DATA_WORDS))]
    more = f" (+{n - DATA_WORDS} more)" if n > DATA_WORDS else ""
    layers = [i for i, on in enumerate(err.LayerErrorStatus) if on]
    return (f"#{index} {error_type_name(int(err.ErrorType))} firmware {err.FirmwareVersion:#x} "
            f"lifetime {err.LifeTime} layers {layers} data {data}{more}")


def status_dict(status) -> dict:
    return {f: int(getattr(status, f)) for f in STATUS_FIELDS}


def describe_sensors(info: dict) -> str:
    """info: KinovaSdk.get_sensors_info()'s dict."""
    temps = [round(t, 1) for t in info["actuator_temp_c"]]
    ax, ay, az = info["accel"]
    return (f"supply {info['voltage_v']:.1f} V {info['current_a']:.2f} A; actuator temps (C) "
            f"{temps}; accel (g) [{ax:.2f}, {ay:.2f}, {az:.2f}]")


class FirmwareMonitor:
    """Tracks the firmware error log and status flags between polls."""

    def __init__(self) -> None:
        self.error_count: Optional[int] = None
        self.status: Optional[dict] = None

    def baseline(self, sdk, show_last: int = 3) -> list[str]:
        """At connect: remember where the error log ends; report its size and
        the newest few entries (they predate this session)."""
        lines = []
        try:
            self.error_count = sdk.get_system_error_count()
            lines.append(f"Firmware error log holds {self.error_count} entries"
                         + (f"; newest {min(show_last, self.error_count)}:"
                            if self.error_count else "."))
            for i in range(max(0, self.error_count - show_last), self.error_count):
                lines.append("  " + self._entry(sdk, i))
        except Exception as exc:
            lines.append(f"Firmware error log unreadable: {exc}")
        try:
            self.status = status_dict(sdk.get_quick_status())
        except Exception as exc:
            lines.append(f"Firmware status unreadable: {exc}")
        return lines

    def poll(self, sdk) -> tuple[list[str], list[str]]:
        """(new error-log entries, status-flag changes) since the last call."""
        errors, changes = [], []
        try:
            count = sdk.get_system_error_count()
            if self.error_count is not None and count > self.error_count:
                for i in range(self.error_count, count):
                    errors.append(self._entry(sdk, i))
            self.error_count = count
        except Exception as exc:
            errors.append(f"(error log unreadable: {exc})")
        try:
            status = status_dict(sdk.get_quick_status())
            if self.status is not None:
                changes = [f"{k} {self.status[k]}->{v}" for k, v in status.items()
                           if self.status.get(k) != v]
            self.status = status
        except Exception as exc:
            changes.append(f"(status unreadable: {exc})")
        return errors, changes

    def snapshot(self, sdk, show_last: int = 5) -> list[str]:
        """Everything the firmware will tell us, for right after a fault."""
        lines = []
        try:
            lines.append(f"status {status_dict(sdk.get_quick_status())}")
        except Exception as exc:
            lines.append(f"status unreadable: {exc}")
        try:
            lines.append(describe_sensors(sdk.get_sensors_info()))
        except Exception as exc:
            lines.append(f"sensors unreadable: {exc}")
        try:
            count = sdk.get_system_error_count()
            new = count - self.error_count if self.error_count is not None else None
            lines.append(f"error log: {count} entries"
                         + (f", {new} new since the last check" if new is not None else ""))
            for i in range(max(0, count - show_last), count):
                lines.append("  " + self._entry(sdk, i))
            self.error_count = count
        except Exception as exc:
            lines.append(f"error log unreadable: {exc}")
        return lines

    @staticmethod
    def _entry(sdk, index: int) -> str:
        try:
            return describe_error(index, sdk.get_system_error(index))
        except Exception as exc:
            return f"#{index} unreadable: {exc}"
