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


def entry_signature(err) -> tuple:
    """Everything in an error-log entry, for spotting entries that changed."""
    n = max(0, min(int(err.DataCount), len(err.Data)))
    return (int(err.ErrorType), int(err.FirmwareVersion), int(err.KeosVersion),
            int(err.SystemTime), tuple(bool(b) for b in err.LayerErrorStatus),
            int(err.LifeTime), n, tuple(int(err.Data[i]) for i in range(n)))


# The END marker is what fills arm -0's (full, 250-entry) log; anything else is listed.
UNREMARKABLE_TYPES = {"errorLogger_END"}
MAX_LISTED = 10


class FirmwareMonitor:
    """Tracks the firmware error log and status flags between polls.

    Arm -0's log is full (250 entries), so new errors may overwrite old
    slots without the count changing. read_all/diff_all compare every
    entry instead; the caller passes a read_one that takes the SDK lock per
    entry, so the control loop keeps running in between."""

    def __init__(self) -> None:
        self.error_count: Optional[int] = None
        self.status: Optional[dict] = None
        self.entries: Optional[list] = None      # [(signature, err)] from the last full read

    @staticmethod
    def read_all(count: int, read_one) -> list:
        out = []
        for i in range(count):
            try:
                err = read_one(i)
                out.append((entry_signature(err), err))
            except Exception as exc:
                out.append((("unreadable", str(exc)), None))
        return out

    def summarize_all(self, count: int, read_one) -> list[str]:
        """At connect: read every entry, remember them, and summarize."""
        self.entries = self.read_all(count, read_one)
        if not self.entries:
            return []
        types: dict = {}
        notable = []
        for i, (sig, err) in enumerate(self.entries):
            name = "unreadable" if err is None else error_type_name(int(err.ErrorType))
            types[name] = types.get(name, 0) + 1
            if err is not None and name not in UNREMARKABLE_TYPES:
                notable.append(describe_error(i, err))
        lines = ["Firmware error log by type: "
                 + ", ".join(f"{k} {v}" for k, v in sorted(types.items(), key=lambda kv: -kv[1]))]
        if notable:
            lines.append(f"Error-log entries other than {', '.join(sorted(UNREMARKABLE_TYPES))} "
                         f"({len(notable)}; first {min(len(notable), MAX_LISTED)}):")
            lines += ["  " + t for t in notable[:MAX_LISTED]]
        return lines

    def diff_all(self, count: int, read_one) -> list[str]:
        """Re-read every entry; describe those that changed or are new since
        the last full read. Updates the stored copy."""
        now = self.read_all(count, read_one)
        if self.entries is None:
            self.entries = now
            return [f"error log: {count} entries (no earlier full read to compare with)"]
        changed = [i for i, (sig, _) in enumerate(now)
                   if i >= len(self.entries) or self.entries[i][0] != sig]
        self.entries = now
        if not changed:
            return [f"error log: no entry changed ({count} entries)"]
        lines = [f"error log: {len(changed)} entr{'y' if len(changed) == 1 else 'ies'} changed "
                 f"of {count}" + (f"; first {MAX_LISTED}:" if len(changed) > MAX_LISTED else ":")]
        for i in changed[:MAX_LISTED]:
            err = now[i][1]
            lines.append("  " + (describe_error(i, err) if err is not None
                                 else f"#{i} unreadable: {now[i][0][1]}"))
        return lines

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
                         + (f", {new} new since the last check" if new is not None else "")
                         + "; every entry is compared 2 s after the drop-out")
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
