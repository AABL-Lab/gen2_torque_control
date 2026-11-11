"""
Robotiq 2F-85 over Modbus RTU (the gripper's own RS-485 link, through a
USB-RS485 adapter -- not through the Kinova SDK). ROS-free, like
controller.py.

Register map, from Robotiq's 2F-85/2F-140 instruction manual:

  Requests, holding registers 1000-1002 (function 16):
    byte 0  action request: rACT bit 0, rGTO bit 3, rATR bit 4
    byte 1  reserved
    byte 2  reserved
    byte 3  rPR  position request (0 = open, 255 = closed)
    byte 4  rSP  speed            (0..255)
    byte 5  rFR  force            (0..255)
  Status, input registers 2000-2002 (function 4):
    byte 0  gACT bit 0, gGTO bit 3, gSTA bits 4-5, gOBJ bits 6-7
    byte 1  reserved
    byte 2  gFLT fault (low nibble)
    byte 3  gPR  echo of the position request
    byte 4  gPO  actual position
    byte 5  gCU  motor current

Activation (rACT 0 then 1) moves the jaws through their full travel to
calibrate, so it only happens on an explicit request.
"""
from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Callable, Optional

DEFAULT_SLAVE_ID = 9
_REQUEST_REGISTER = 1000
_STATUS_REGISTER = 2000
_N_REGISTERS = 3

# gSTA
STA_RESET = 0
STA_ACTIVATING = 1
STA_ACTIVATED = 3
# gOBJ
OBJ_MOVING = 0
OBJ_STOPPED_OPENING = 1   # contact while opening
OBJ_STOPPED_CLOSING = 2   # contact while closing
OBJ_AT_TARGET = 3         # reached the requested position, no object

# Sentences for the node's "object state" log line.
OBJ_DESCRIPTIONS = {
    OBJ_MOVING: "moving",
    OBJ_STOPPED_OPENING: "detected while opening",
    OBJ_STOPPED_CLOSING: "detected while closing",
    OBJ_AT_TARGET: "at requested position, no object",
}

_OBJ_NAMES = {
    OBJ_MOVING: "moving",
    OBJ_STOPPED_OPENING: "object (opening)",
    OBJ_STOPPED_CLOSING: "object (closing)",
    OBJ_AT_TARGET: "at target",
}


class GripperError(Exception):
    pass


def crc16_modbus(data: bytes) -> bytes:
    """CRC-16/MODBUS, low byte first as sent on the wire."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return bytes((crc & 0xFF, crc >> 8))


def _frame(body: bytes) -> bytes:
    return body + crc16_modbus(body)


@dataclass(frozen=True)
class GripperStatus:
    activated: bool       # gACT
    go_to: bool           # gGTO
    state: int            # gSTA
    object_status: int    # gOBJ
    fault: int            # gFLT
    requested_position: int
    position: int         # 0 open .. 255 closed
    current: int

    @classmethod
    def from_bytes(cls, b: bytes) -> "GripperStatus":
        return cls(
            activated=bool(b[0] & 0x01),
            go_to=bool(b[0] & 0x08),
            state=(b[0] >> 4) & 0x03,
            object_status=(b[0] >> 6) & 0x03,
            fault=b[2] & 0x0F,
            requested_position=b[3],
            position=b[4],
            current=b[5],
        )

    @property
    def ready(self) -> bool:
        return self.activated and self.state == STA_ACTIVATED

    def as_dict(self) -> dict:
        return {
            "activated": self.ready,
            "state": self.state,
            "object": _OBJ_NAMES[self.object_status],
            "object_code": self.object_status,  # raw gOBJ
            "position": self.position,
            "requested_position": self.requested_position,
            "current": self.current,
            "fault": self.fault,
        }


class Robotiq2F:
    """One gripper on one serial port. Not thread-safe -- callers serialize
    access (the node holds a lock around every call)."""

    def __init__(self, port: str, baud: int = 115200, slave_id: int = DEFAULT_SLAVE_ID,
                 timeout_sec: float = 0.2, serial_factory=None) -> None:
        self._port = port
        self._baud = baud
        self._slave_id = slave_id
        self._timeout_sec = timeout_sec
        self._serial_factory = serial_factory
        self._ser = None
        # Called after every write the gripper acknowledged, with
        # (act, go_to, position, speed, force) -- one hook for every write
        # path, so a log of it shows everything actually sent.
        self.on_write: Optional[Callable[[bool, bool, int, int, int], None]] = None

    @property
    def is_open(self) -> bool:
        return self._ser is not None

    def open(self) -> None:
        if self._ser is not None:
            return
        factory = self._serial_factory
        if factory is None:
            import serial  # pyserial; imported here so tests needn't have it
            factory = serial.Serial
        try:
            self._ser = factory(self._port, self._baud, timeout=self._timeout_sec)
        except Exception as e:  # serial.SerialException, PermissionError, ...
            raise GripperError(f"cannot open {self._port}: {e}") from e

    def close(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            finally:
                self._ser = None

    # ── Modbus transactions ────────────────────────────────────────────────

    def _transact(self, request: bytes, reply_len: int) -> bytes:
        self.open()
        try:
            self._ser.reset_input_buffer()
            self._ser.write(request)
            reply = self._ser.read(reply_len)
        except Exception as e:
            # Drop the port so the next call reopens it (e.g. after a
            # USB unplug/replug).
            self.close()
            raise GripperError(f"serial error on {self._port}: {e}") from e
        fc = request[1]
        # A Modbus exception reply is 5 bytes: id, fc | 0x80, code, CRC.
        if len(reply) >= 5 and reply[1] == (fc | 0x80) and reply[3:5] == crc16_modbus(reply[:3]):
            raise GripperError(f"gripper rejected function {fc} (Modbus exception {reply[2]})")
        if len(reply) != reply_len:
            raise GripperError(
                f"no/short reply from the gripper on {self._port} "
                f"({len(reply)}/{reply_len} bytes) -- powered, and slave id {self._slave_id}?")
        if crc16_modbus(reply[:-2]) != reply[-2:]:
            raise GripperError("reply failed its CRC check")
        if reply[0] != self._slave_id or reply[1] != fc:
            raise GripperError(f"unexpected reply header {reply[:2].hex()}")
        return reply

    def write_request(self, act: bool, go_to: bool, position: int, speed: int, force: int) -> None:
        for name, v in (("position", position), ("speed", speed), ("force", force)):
            if not 0 <= v <= 255:
                raise ValueError(f"{name} must be 0..255, got {v}")
        action = (0x01 if act else 0) | (0x08 if go_to else 0)
        body = bytes((
            self._slave_id, 0x10,
            _REQUEST_REGISTER >> 8, _REQUEST_REGISTER & 0xFF,
            0x00, _N_REGISTERS, 2 * _N_REGISTERS,
            action, 0x00, 0x00, position, speed, force,
        ))
        self._transact(_frame(body), 8)
        if self.on_write is not None:
            self.on_write(act, go_to, position, speed, force)

    def read_status(self) -> GripperStatus:
        body = bytes((
            self._slave_id, 0x04,
            _STATUS_REGISTER >> 8, _STATUS_REGISTER & 0xFF,
            0x00, _N_REGISTERS,
        ))
        reply = self._transact(_frame(body), 5 + 2 * _N_REGISTERS)
        if reply[2] != 2 * _N_REGISTERS:
            raise GripperError(f"unexpected status byte count {reply[2]}")
        return GripperStatus.from_bytes(reply[3:3 + 2 * _N_REGISTERS])

    # ── High-level ─────────────────────────────────────────────────────────

    def activate(self, timeout_sec: float = 10.0, poll_sec: float = 0.1,
                 sleep=time.sleep, clock=time.monotonic) -> GripperStatus:
        """Reset then activate; returns once gSTA reports activation
        complete. The jaws sweep open and closed while this runs."""
        self.write_request(act=False, go_to=False, position=0, speed=0, force=0)
        self.write_request(act=True, go_to=False, position=0, speed=0, force=0)
        deadline = clock() + timeout_sec
        while True:
            status = self.read_status()
            if status.ready:
                return status
            if status.fault:
                raise GripperError(f"activation fault 0x{status.fault:X}")
            if clock() > deadline:
                raise GripperError(f"activation not complete after {timeout_sec:.0f} s")
            sleep(poll_sec)

    def go_to(self, position: int, speed: int, force: int) -> None:
        """Start a move; returns without waiting for it to finish."""
        self.write_request(act=True, go_to=True, position=position, speed=speed, force=force)
