"""
torque_switch.py
────────────────
The Gen2 position → torque-mode switch, shared by the bridge's enable path
(controller.py) and the hardware probe (tools/torque_switch_probe.py), so
the probe tests exactly what the bridge runs.

Callers hold the SDK lock; nothing here locks.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Callable, Optional, Sequence

from gen2_torque_control.kinova_sdk import DIRECTTORQUE, MANUAL_INPUT, OPTIMAL

# GetTrajectoryTorqueMode's value while the arm is in torque mode.
TORQUE_MODE = 1


@dataclass
class TorqueSetup:
    """What to configure before switching. None means "don't call it" --
    kinova-ros's driver, the known-working reference, never calls
    SetTorqueControlType or SetTorqueInactivityType."""
    safety_factor: float
    payload: Sequence[float]
    control_type: Optional[int] = None
    inactivity_type: Optional[int] = None
    gravity_type: str = "unchanged"
    gravity_params: Sequence[float] = ()


def configure(sdk, setup: TorqueSetup) -> None:
    if setup.control_type is not None:
        sdk.set_torque_control_type(setup.control_type)
    sdk.set_torque_safety_factor(setup.safety_factor)
    if setup.inactivity_type is not None:
        sdk.set_torque_inactivity_type(setup.inactivity_type)
    if setup.gravity_type == "optimal":
        sdk.set_gravity_optimal_z_param(setup.gravity_params)
        sdk.set_gravity_type(OPTIMAL)
    elif setup.gravity_type == "manual":
        sdk.set_gravity_manual_input_param(setup.gravity_params)
        sdk.set_gravity_type(MANUAL_INPUT)
    sdk.set_gravity_payload(setup.payload)


@dataclass
class SwitchResult:
    ok: bool
    waited_sec: float
    # (seconds after the switch call, GetTrajectoryTorqueMode value), one
    # entry per change of value.
    modes_seen: list[tuple[float, int]] = field(default_factory=list)

    def describe(self) -> str:
        seen = ", ".join(f"{m} @ {t:.2f}s" for t, m in self.modes_seen) or "none"
        return f"GetTrajectoryTorqueMode values seen: {seen}; waited {self.waited_sec:.2f}s"


def switch_and_confirm(
    sdk,
    n_joints: int,
    confirm_sec: float,
    prime_frames: int = 10,
    period_sec: float = 0.01,
    sleep: Callable[[float], None] = time.sleep,
    clock: Callable[[], float] = time.perf_counter,
) -> SwitchResult:
    """Stream zero torques, request torque mode, and wait up to confirm_sec
    for the arm to report it (still streaming zeros, so the firmware's
    command-inactivity timeout never fires meanwhile). Leaves the arm in
    torque mode on success; on failure the caller decides what to restore."""
    zeros = [0.0] * n_joints
    # As kinova-ros's gravity_compensated_mode demo does: the first
    # torque-mode frame the firmware sees is a zero command.
    for _ in range(prime_frames):
        sdk.send_angular_torque_command(zeros)
        sleep(period_sec)
    sdk.switch_trajectory_torque(True)
    start = clock()
    result = SwitchResult(ok=False, waited_sec=0.0)
    while True:
        sdk.send_angular_torque_command(zeros)
        mode = sdk.get_trajectory_torque_mode()
        now = clock() - start
        if not result.modes_seen or result.modes_seen[-1][1] != mode:
            result.modes_seen.append((now, mode))
        result.waited_sec = now
        if mode == TORQUE_MODE:
            result.ok = True
            return result
        if now > confirm_sec:
            return result
        sleep(period_sec)


# ── Probe (tools/torque_switch_probe.py) ──────────────────────────────────────

def probe_variants(safety_factor: float, payload: Sequence[float]) -> dict[str, TorqueSetup]:
    """A: kinova-ros's sequence. B/C add one extra call each; D adds both
    (the bridge's original sequence)."""
    return {
        "A": TorqueSetup(safety_factor, payload),
        "B": TorqueSetup(safety_factor, payload, control_type=DIRECTTORQUE),
        "C": TorqueSetup(safety_factor, payload, inactivity_type=0),
        "D": TorqueSetup(safety_factor, payload, control_type=DIRECTTORQUE,
                         inactivity_type=0),
    }


def run_probe_variant(sdk, setup: TorqueSetup, n_joints: int, confirm_sec: float,
                      **switch_kwargs) -> SwitchResult:
    """configure + switch_and_confirm, then always back to position mode --
    including on an exception or Ctrl-C mid-variant."""
    try:
        configure(sdk, setup)
        return switch_and_confirm(sdk, n_joints, confirm_sec, **switch_kwargs)
    finally:
        sdk.switch_trajectory_torque(False)
