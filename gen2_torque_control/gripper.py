"""
Gripper plumbing for the node, ROS-free: one background thread polls the
Robotiq's status (and runs activation, which takes seconds), while open/close
commands run on the caller's thread. A lock serializes the serial port.

Kept off the node's executor because an unpowered or unplugged gripper
costs a full serial timeout per transaction.
"""
from __future__ import annotations

import threading
from typing import Callable, Optional

from gen2_torque_control.robotiq_2f import (
    OBJ_DESCRIPTIONS, GripperError, GripperStatus, Robotiq2F,
)

OPEN_POSITION = 0
CLOSED_POSITION = 255


class GripperManager:

    def __init__(self, gripper: Robotiq2F, speed: int, force: int, poll_sec: float,
                 log, on_status: Callable[[dict], None]) -> None:
        self._gripper = gripper
        self._speed = speed
        self._force = force
        self._poll_sec = poll_sec
        self._log = log
        self._on_status = on_status
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._activate_requested = threading.Event()
        self._activating = False
        self._last_error: Optional[str] = None
        self._status: Optional[GripperStatus] = None
        # gOBJ last logged; None = log the next reading whatever it is.
        self._last_object_status: Optional[int] = None
        self._write_count = 0
        gripper.on_write = self._log_write
        self._thread = threading.Thread(target=self._run, name="gripper", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2.0)
        # Bounded: an activation in flight holds the lock for up to 10 s,
        # and shutdown must not hang on it (the daemon thread dies with us).
        if self._lock.acquire(timeout=2.0):
            try:
                self._gripper.close()
            finally:
                self._lock.release()

    # ── Requests ───────────────────────────────────────────────────────────

    def request_activate(self) -> tuple[bool, str]:
        if self._activating:
            return False, "Gripper activation already in progress."
        self._activate_requested.set()
        return True, ("Gripper activation started -- the jaws sweep fully open and "
                      "closed. Watch gen2_torque_control/gripper_status for 'activated'.")

    def command(self, close: bool) -> tuple[bool, str]:
        if self._activating:
            return False, "Gripper is still activating."
        with self._lock:
            try:
                status = self._gripper.read_status()
                if not status.ready:
                    return False, ("Gripper is not activated -- call "
                                   "gen2_torque_control/gripper_activate first "
                                   "(the jaws sweep open and closed).")
                if status.fault:
                    return False, f"Gripper fault 0x{status.fault:X}; re-activate to clear."
                self._gripper.go_to(CLOSED_POSITION if close else OPEN_POSITION,
                                    self._speed, self._force)
            except GripperError as e:
                return False, f"Gripper command failed: {e}"
        return True, f"Gripper {'closing' if close else 'opening'}."

    # ── Background thread ──────────────────────────────────────────────────

    def _run(self) -> None:
        while not self._stop.is_set():
            if self._activate_requested.is_set():
                self._activate_requested.clear()
                self._activate()
            self._poll()
            self._stop.wait(self._poll_sec)

    def _activate(self) -> None:
        self._activating = True
        self._publish(extra={"activating": True})
        try:
            with self._lock:
                status = self._gripper.activate(timeout_sec=10.0)
            self._status = status
            self._log.info("Gripper activated.")
            self._log_object_state(status)
        except GripperError as e:
            self._log.error(f"Gripper activation failed: {e}")
            self._last_error = str(e)
        finally:
            self._activating = False

    def _poll(self) -> None:
        try:
            with self._lock:
                self._status = self._gripper.read_status()
            if self._last_error is not None:
                self._log.info("Gripper is responding again.")
            self._last_error = None
            self._log_object_state(self._status)
        except GripperError as e:
            self._status = None
            self._last_object_status = None
            if str(e) != self._last_error:  # log each new problem once
                self._log.warn(f"Gripper unavailable: {e}")
            self._last_error = str(e)
        self._publish()

    # ── Logging ────────────────────────────────────────────────────────────

    def _log_write(self, act: bool, go_to: bool, position: int, speed: int, force: int) -> None:
        """Every Modbus write the gripper acknowledged, numbered, so the log
        shows whether anything is sent beyond the one per command."""
        self._write_count += 1
        self._log.info(
            f"Gripper Modbus write #{self._write_count}: rACT={int(act)} rGTO={int(go_to)} "
            f"position={position} speed={speed} force={force}")

    def _log_object_state(self, status: GripperStatus) -> None:
        """One INFO line per change of gOBJ, not per poll. At the 0.5 s poll
        a quick move can finish between reads, so 'moving' may not appear."""
        if status.object_status == self._last_object_status:
            return
        self._last_object_status = status.object_status
        self._log.info(
            f"Gripper object state: {OBJ_DESCRIPTIONS[status.object_status]} "
            f"(gOBJ {status.object_status}) at position {status.position}/255, "
            f"current {status.current}.")

    def _publish(self, extra: Optional[dict] = None) -> None:
        if self._status is not None:
            msg = self._status.as_dict()
            msg["connected"] = True
        else:
            msg = {"connected": False, "activated": False, "error": self._last_error}
        msg["activating"] = self._activating
        msg.update(extra or {})
        self._on_status(msg)
