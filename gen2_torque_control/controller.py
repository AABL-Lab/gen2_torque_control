"""
controller.py
─────────────
ROS-free core of the Gen2 torque bridge: the mode state machine, the 50 Hz
control loop, the command watchdog, SDK-error debounce/reconnect, and the
high-level joint move. gen2_torque_control_node.py is a thin ROS shell
around this; tests drive it with a fake SDK (see test/fake_sdk.py).

Mirrors gen3_torque_control's safety structure, adapted to the Gen2 SDK:

* Low-level torque path only: SwitchTrajectoryTorque(TORQUE) +
  SendAngularTorqueCommand. Never StartForceControl (that's an admittance
  controller wrapped around the position controller).
* The firmware adds its own gravity compensation in torque mode -- a zero
  command holds the arm. springcontroller must run with
  add_gravity_compensation=false. The payload (adaptor + Robotiq 2F-85) is
  set with SetGravityPayload on every enable.
* SetTorqueInactivityType(0): if commands stop for 250 ms the firmware
  itself falls back to position mode -- a backstop under this module's own
  cmd_timeout_sec watchdog.
* Optional per-joint torque correction (torque_correction.py): an
  angle-indexed offset added to the command in torque mode, to cancel a
  joint's angle-dependent torque-sensor error (joint 4's 90-deg ripple on
  arm -0). Off unless torque_correction_file is set.
* Optional gravity correction (gravity_correction.py): a pinocchio-model
  torque added in torque mode to correct the firmware's own gravity model
  without changing it. Off unless gravity_correction_file is set; refuses to
  start if gravity_payload differs from the payload it was fitted for.
* The firmware can also leave torque mode on its own (the safety-factor
  velocity threshold). GetTrajectoryTorqueMode is polled while enabled so
  the published status never says ENABLED when the arm isn't in torque mode.

Threading: one control thread (_run) plus short-lived move threads. Every
SDK call goes through _sdk_lock -- the SDK holds one global USB session and
is not thread-safe. Mode transitions go through _state_lock.
"""

from __future__ import annotations

import collections
import enum
import math
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Optional, Protocol, Sequence

from gen2_torque_control.kinova_sdk import (
    ACTUATOR_ADDRESSES, DIRECTTORQUE, ERROR_NO_DEVICE_FOUND, IMPEDANCEANGULAR, IMPEDANCECARTESIAN,
    KinovaSdkError, KinovaSdkLoadError, ROBOT_TYPE_NAMES, SPHERICAL_7DOF_SERVICE,
)
from gen2_torque_control.firmware_diag import FirmwareMonitor
from gen2_torque_control.gravity_correction import GravityCorrection, load_gravity_correction
from gen2_torque_control.torque_correction import TorqueCorrection, load_table_file
from gen2_torque_control.torque_switch import TorqueSetup, configure, switch_and_confirm

# Bound on waiting for _sdk_lock from anything on the disable/shutdown/
# service path, so a wedged SDK call elsewhere can't hang those too.
LOCK_TIMEOUT_SEC = 1.0
RECONNECT_INTERVAL_SEC = 1.0
DEAD_LINK_WARN_AFTER_SEC = 5.0
DEAD_LINK_WARN_INTERVAL_SEC = 20.0

# Joint move: done when every joint is within this of its target.
MOVE_TOLERANCE_DEG = 2.0
MOVE_POLL_SEC = 0.1
# Stall: no joint moved more than MOVE_STALL_DEG within MOVE_STALL_SEC while
# still out of tolerance. Longer than kinova-ros's 0.5 s to leave room for
# the firmware's own start-of-trajectory ramp.
MOVE_STALL_DEG = 1.0
MOVE_STALL_SEC = 1.0

# zero_torque_sensors is only allowed in the "candle" pose (every joint at
# 180 deg, arm pointing straight up), per the kinova-ros README.
CANDLE_DEG = 180.0
CANDLE_TOLERANCE_DEG = 5.0
# 0-based joints the candle check looks at: joints 1-6. In the candle pose
# joint 7's axis is vertical, parallel to gravity, so its angle changes no
# joint's gravity torque and doesn't matter for zeroing.
CANDLE_CHECK_JOINTS = (0, 1, 2, 3, 4, 5)


def candle_pose_violations(pos_deg, joints=CANDLE_CHECK_JOINTS) -> list[int]:
    """1-based joints (among `joints`) more than CANDLE_TOLERANCE_DEG from candle."""
    return [i + 1 for i in joints
            if i < len(pos_deg) and abs(wrap_deg(pos_deg[i] - CANDLE_DEG)) > CANDLE_TOLERANCE_DEG]


# A joint whose position, velocity and effort all read exactly 0.0 for this
# many consecutive ticks (0.2 s at 50 Hz) isn't being reported by the SDK --
# a real encoder/torque sensor is never that exact.
SILENT_JOINT_TICKS = 10

# zero_torque_sensors also requires the arm to have settled: over the last
# SETTLE_SEC, every joint velocity under SETTLE_MAX_VEL_DEG_S, and joints 1-6
# within SETTLE_MAX_POS_RANGE_DEG and SETTLE_MAX_EFFORT_RANGE_NM (the torque
# sensors keep fluctuating while the arm still rings after a move; at rest
# they hold within a few hundredths of a N*m).
SETTLE_SEC = 1.0
SETTLE_MAX_VEL_DEG_S = 0.3
SETTLE_MAX_POS_RANGE_DEG = 0.1
SETTLE_MAX_EFFORT_RANGE_NM = 0.3


def settle_violations(samples, now: float, joints) -> list[str]:
    """Reasons the arm hasn't settled, from (t, pos_deg, vel_deg_s, effort_nm)
    samples; empty list if it has. `joints`: 0-based joints for the position
    and effort checks (velocity is checked on all)."""
    window = [s for s in samples if s[0] >= now - SETTLE_SEC]
    if not samples or samples[0][0] > now - SETTLE_SEC or len(window) < 2:
        return [f"less than {SETTLE_SEC:.0f} s of joint feedback yet"]
    reasons = []
    fast = sorted({i + 1 for _, _, vel, _ in window for i, v in enumerate(vel)
                   if abs(v) > SETTLE_MAX_VEL_DEG_S})
    if fast:
        reasons.append(f"joints {fast} still moving (> {SETTLE_MAX_VEL_DEG_S} deg/s)")
    drift = [j + 1 for j in joints
             if max(s[1][j] for s in window) - min(s[1][j] for s in window)
             > SETTLE_MAX_POS_RANGE_DEG]
    if drift:
        reasons.append(f"joints {drift} moved > {SETTLE_MAX_POS_RANGE_DEG} deg")
    ringing = [j + 1 for j in joints
               if max(s[3][j] for s in window) - min(s[3][j] for s in window)
               > SETTLE_MAX_EFFORT_RANGE_NM]
    if ringing:
        reasons.append(f"joints {ringing} torque still varying "
                       f"(> {SETTLE_MAX_EFFORT_RANGE_NM} N*m)")
    return reasons


# "firmware_default": never call SetTorqueControlType, as kinova-ros doesn't.
TORQUE_CONTROL_TYPES = {
    "firmware_default": None,
    "direct": DIRECTTORQUE,
    "impedance_angular": IMPEDANCEANGULAR,
    "impedance_cartesian": IMPEDANCECARTESIAN,
}
GRAVITY_TYPES = ("unchanged", "optimal", "manual")
MAX_CORRECTION_SCALE = 1.5
ENABLE_MISMATCH_SAMPLES = 5
# Arm -0's joint 4 sensor ripple (90 deg period) is most negative near these.
J4_RIPPLE_TROUGHS_DEG = (60, 150, 240, 330)


AUTO_REENABLE_WINDOW_SEC = 60.0
AUTO_REENABLE_MIN_HELD_SEC = 1.0    # shorter: the firmware rejected the pose -- don't retry
# Before an automatic re-enable the arm must have been still for
# AUTO_REENABLE_STILL_SEC (every joint under AUTO_REENABLE_STILL_DEG_S) within
# AUTO_REENABLE_SETTLE_TIMEOUT_SEC of the drop, and no joint may have moved more
# than AUTO_REENABLE_MAX_MOVE_DEG since the drop (on 2026-12-01 the arm fell
# several inches at a drop-out and the 1 s re-enable found it still moving).
DROP_FOLLOWUP_SEC = 2.0              # log the pose again this long after a drop-out
AUTO_REENABLE_STILL_SEC = 1.0
AUTO_REENABLE_STILL_DEG_S = 0.5
AUTO_REENABLE_SETTLE_TIMEOUT_SEC = 5.0
AUTO_REENABLE_MAX_MOVE_DEG = 3.0
ZERO_TEMP_MAX_AGE_SEC = 5.0          # diagnostics older than this don't count at zeroing
ZERO_TEMP_WARN_INTERVAL_SEC = 60.0


def zero_temp_drift_message(joint: int, t0: float, t: float, d: float) -> str:
    return (f"Joint {joint} is {d:+.0f} C from its temperature when the torque sensors were "
            f"zeroed ({t0:.0f} -> {t:.0f} C); its sensor reads off under load as it heats, "
            "so the arm may drift in torque mode. Re-zero at candle when convenient.")


def enable_mismatch_message(mismatch_nm: Sequence[float], limit_nm: float) -> str:
    """Why enable was refused: joints whose sensor reads more than limit_nm
    away from the firmware's gravity estimate."""
    bad = [(j + 1, m) for j, m in enumerate(mismatch_nm) if abs(m) > limit_nm]
    listed = ", ".join(f"joint {j} {m:+.2f} N*m" for j, m in bad)
    hint = ""
    if any(j == 4 for j, _ in bad):
        hint = (" Joint 4's sensor ripple is worst near "
                f"{'/'.join(str(a) for a in J4_RIPPLE_TROUGHS_DEG)} deg.")
    return (f"Not enabling: torque sensor vs the firmware's gravity estimate is off by "
            f"more than {limit_nm:.1f} N*m ({listed}). The firmware rejects torque mode "
            "at about 2 N*m and drops straight back out. Move that joint 10-20 deg (or "
            "check the arm isn't touching anything, and re-zero at candle if it's off "
            f"everywhere), then enable again.{hint}")


class Mode(enum.Enum):
    IDLE = "IDLE"            # position mode, accepting enable/move
    ENABLING = "ENABLING"    # enable sequence in progress
    TORQUE = "TORQUE"        # torque mode, streaming commands
    MOVING = "MOVING"        # high-level joint move in progress


class Logger(Protocol):
    def info(self, msg: str) -> None: ...
    def warn(self, msg: str) -> None: ...
    def error(self, msg: str) -> None: ...


@dataclass
class ControllerConfig:
    n_joints: int = 7
    torque_limit_nm: list[float] = field(
        default_factory=lambda: [40.0, 80.0, 40.0, 40.0, 20.0, 20.0, 20.0])
    # 50, not 100: on arm -0 (firmware 0x60205) the firmware drops out of
    # torque mode at random with commands at a steady 100 Hz, and not at 50 Hz
    # -- the bridge at 50 Hz held 300 s with no drop where 100 Hz dropped
    # within 20 s (2026-12-09; README "API-only hold test"). The *_every tick
    # counts below are set for 50 Hz.
    control_rate_hz: float = 50.0
    cmd_timeout_sec: float = 0.2
    cmd_stale_warn_sec: float = 0.05
    sdk_error_disconnect_count: int = 5
    move_timeout_sec: float = 30.0
    # [joints 1-3, joints 4-7] deg/s, same split as SendAdvanceTrajectory's
    # speedParameter1/2.
    move_speed_deg_s: list[float] = field(default_factory=lambda: [10.0, 20.0])
    torque_safety_factor: float = 1.0
    torque_control_type: str = "firmware_default"
    # SetTorqueInactivityType: what the firmware does if torque commands stop
    # for 250 ms (0: back to position mode, 1: zero torque). -1: don't call
    # it (kinova-ros doesn't; Jaco2's default is 1, a gravity-compensated
    # hold). cmd_timeout_sec's own watchdog applies either way.
    torque_inactivity_type: int = -1
    # SetTorqueRobotProtection level on enable; -1: don't call it (kinova-ros
    # doesn't). Pick a level with tools/torque_switch_probe.py --robot-protection.
    torque_robot_protection: int = -1
    # How long to wait for GetTrajectoryTorqueMode to report torque mode
    # after SwitchTrajectoryTorque(TORQUE).
    torque_mode_confirm_sec: float = 2.0
    gravity_type: str = "unchanged"
    gravity_params: list[float] = field(default_factory=list)
    # [mass_kg, com_x, com_y, com_z]
    # Tuned by feel on arm -0 (adaptor + Robotiq 2F-85): 0 sags, 0.75+ floats,
    # 0.5 near neutral without springs, 0.55 best with springs on. Less than
    # the real ~0.93 kg because the firmware's model already includes some
    # end-effector mass.
    gravity_payload: list[float] = field(default_factory=lambda: [0.55, 0.0, 0.0, 0.0])
    serial_number: str = ""
    # 0-based indices of the continuous joints (j2s7s300: joints 1, 3, 5, 7).
    continuous_joints: list[int] = field(default_factory=lambda: [0, 2, 4, 6])
    # 0-based joints zero_torque_sensors requires at candle (see
    # CANDLE_CHECK_JOINTS for why joint 7 is left out).
    candle_check_joints: list[int] = field(default_factory=lambda: list(CANDLE_CHECK_JOINTS))
    # 0-based joints allowed to be silent (all-zero feedback) without
    # blocking enable or forcing a disable -- e.g. [6] while the arm's
    # generic mode doesn't report joint 7. Their torque is still commanded.
    ignore_silent_joints: list[int] = field(default_factory=list)
    # Every Nth control tick: check the firmware is still in torque mode /
    # read the firmware's gravity-torque estimate (5 = 10 Hz at 50 Hz).
    mode_check_every: int = 5
    gravity_estimate_every: int = 5
    # Every Nth control tick (50 = 1 s), while torque mode is off: log new
    # entries in the arm's own error log and changes in its QuickStatus
    # flags. Not in torque mode: each read takes ~10 ms on arm -0, so a poll
    # stretched that tick to ~22 ms; the drop-out snapshot and the full-log
    # comparison after it cover torque mode. 0: off.
    firmware_check_every: int = 50
    # Read the whole firmware error log at connect and compare it 2 s after
    # each drop-out. Off by default: on arm -0 every entry is an
    # errorLogger_END marker and ~140 of 250 change within minutes regardless
    # (2026-12-01), and the 250 reads (~2.5 s) slowed the control loop to a
    # 40 ms tick just after an automatic re-enable.
    firmware_full_log: bool = False
    # Every Nth tick (50: 1 Hz), read actuator temperatures, motor currents
    # and base voltage/current for the diagnostics topic and drop-out
    # messages. 0: off.
    diagnostics_every: int = 50
    # See kinova_velocity_to_deg_s. 1.0: on arm -0 the SDK's velocity already
    # matches d(position)/dt (kinova-ros's x2 made it read double, which
    # doubled springcontroller's velocity damping).
    velocity_scale: float = 1.0
    # Angle-indexed per-joint torque offsets added to the command in torque
    # mode (torque_correction.py). "": none.
    torque_correction_file: str = ""
    # Multiplies every offset. 0 turns the correction off without removing the
    # file; 0.5 is a cautious first test.
    torque_correction_scale: float = 1.0
    # Pinocchio-model correction to the firmware's gravity model, added to the
    # command in torque mode (gravity_correction.py). "": none.
    gravity_correction_file: str = ""
    gravity_correction_scale: float = 1.0
    # Refuse to enable when any joint's torque sensor differs from the
    # firmware's gravity estimate by more than this (N*m), averaged over a few
    # reads just before switching. The firmware itself rejects torque mode at
    # about 2 N*m (it switches back within ~0.1 s); on arm -0 that's mostly
    # joint 4 near its sensor-ripple troughs (~60/150/240/330 deg). 0: no check.
    enable_mismatch_limit_nm: float = 2.0
    # Warn when a joint's actuator temperature has moved more than this (C)
    # since zero_torque_sensors ran. Arm -0's joint 2 sensor drifts with heat
    # (2026-11-24: ~0.011 N*m/C at no load, ~0.022 at 24 N*m), and an error
    # over ~0.3 N*m lets the arm drift in torque mode. 0: no warning.
    zero_temp_warn_c: float = 10.0
    # After the firmware drops torque mode on its own (not a watchdog, SDK or
    # user disable), re-enable after auto_reenable_delay_sec -- at most this
    # many times in any 60 s; a further drop within the minute stays disabled.
    # Arm -0 drops ~0.3-0.5/min at random with the arm still (README, "Open
    # issue"). Drops within AUTO_REENABLE_MIN_HELD_SEC of enabling are the
    # firmware rejecting the pose and are never retried. 0: off.
    auto_reenable_per_min: int = 2
    auto_reenable_delay_sec: float = 1.0

    def validate(self) -> None:
        if len(self.torque_limit_nm) != self.n_joints:
            raise ValueError(
                f"torque_limit_nm has {len(self.torque_limit_nm)} entries, "
                f"but n_joints={self.n_joints}.")
        if len(self.move_speed_deg_s) != 2:
            raise ValueError("move_speed_deg_s must be [joints_1_3, joints_4_7].")
        if self.torque_control_type not in TORQUE_CONTROL_TYPES:
            raise ValueError(
                f"torque_control_type must be one of {sorted(TORQUE_CONTROL_TYPES)}.")
        if self.torque_inactivity_type not in (-1, 0, 1):
            raise ValueError("torque_inactivity_type must be -1 (don't set), 0 or 1.")
        if self.torque_mode_confirm_sec <= 0:
            raise ValueError("torque_mode_confirm_sec must be > 0.")
        if self.gravity_type not in GRAVITY_TYPES:
            raise ValueError(f"gravity_type must be one of {GRAVITY_TYPES}.")
        if self.gravity_type != "unchanged" and not self.gravity_params:
            raise ValueError(f"gravity_type={self.gravity_type} needs gravity_params.")
        if len(self.gravity_payload) != 4:
            raise ValueError("gravity_payload must be [mass_kg, com_x, com_y, com_z].")
        if not 0.0 <= self.torque_safety_factor <= 1.0:
            raise ValueError("torque_safety_factor must be in [0, 1].")
        if not 0.0 <= self.torque_correction_scale <= MAX_CORRECTION_SCALE:
            raise ValueError(
                f"torque_correction_scale must be in [0, {MAX_CORRECTION_SCALE}].")
        if not 0.0 <= self.gravity_correction_scale <= MAX_CORRECTION_SCALE:
            raise ValueError(
                f"gravity_correction_scale must be in [0, {MAX_CORRECTION_SCALE}].")
        if not (math.isfinite(self.enable_mismatch_limit_nm)
                and self.enable_mismatch_limit_nm >= 0.0):
            raise ValueError("enable_mismatch_limit_nm must be >= 0 (0 = no check).")
        if not (math.isfinite(self.zero_temp_warn_c) and self.zero_temp_warn_c >= 0.0):
            raise ValueError("zero_temp_warn_c must be >= 0 (0 = no warning).")
        if self.auto_reenable_per_min < 0:
            raise ValueError("auto_reenable_per_min must be >= 0 (0 = off).")
        if not (math.isfinite(self.auto_reenable_delay_sec)
                and 0.0 <= self.auto_reenable_delay_sec <= 10.0):
            raise ValueError("auto_reenable_delay_sec must be in [0, 10].")


@dataclass
class Feedback:
    """One control tick's readings, in the SDK's own units."""
    position_deg: list[float]
    velocity_deg_s: list[float]
    effort_nm: list[float]
    gravity_estimate_nm: Optional[list[float]]
    enabled: bool
    # The torque correction for this pose (added to the command only while
    # enabled); all zeros without a correction file.
    correction_nm: list[float] = field(default_factory=list)
    # The gravity correction for this pose, likewise.
    gravity_correction_nm: list[float] = field(default_factory=list)
    # The latest diagnostics reading (a new dict object when fresh), or None.
    diagnostics: Optional[dict] = None


def wrap_deg(angle: float) -> float:
    """Wrap to (-180, 180]."""
    a = math.fmod(angle + 180.0, 360.0)
    if a <= 0.0:
        a += 360.0
    return a - 180.0


def kinova_velocity_to_deg_s(raw: float, scale: float = 1.0) -> float:
    """
    The SDK reports angular velocity as 0..180 for positive and 181..360 for
    negative values (kinova_arm.cpp's convertKinDeg). kinova_comm.cpp also
    doubles it ("velocities reported back by firmware seem to be half of
    actual value"), but on our arm the raw value already matches
    d(position)/dt, so the default scale is 1. (kinova-ros also doubles
    *before* unwrapping, which turns a small negative velocity into a large
    positive one; unwrap first, then scale.)
    """
    return (raw - 360.0 if raw > 180.0 else raw) * scale


def nearest_equivalent_deg(target: float, current: float) -> float:
    """target + 360k closest to current, so a continuous joint never unwinds."""
    return target + 360.0 * round((current - target) / 360.0)


class Gen2Controller:

    def __init__(
        self,
        sdk_factory: Callable[[], object],
        config: ControllerConfig,
        log: Logger,
        on_status: Callable[[bool], None],
        on_move_status: Callable[[str], None],
        on_feedback: Callable[[Feedback], None],
    ) -> None:
        config.validate()
        self._cfg = config
        self._correction: Optional[TorqueCorrection] = None
        if config.torque_correction_file:
            self._correction = TorqueCorrection(
                load_table_file(config.torque_correction_file, config.n_joints),
                config.torque_correction_scale, config.continuous_joints)
            log.info(f"Torque correction from {config.torque_correction_file}: "
                     f"{self._correction.describe()}")
        self._gravity_correction: Optional[GravityCorrection] = None
        if config.gravity_correction_file:
            gcorr = load_gravity_correction(config.gravity_correction_file, config.n_joints,
                                            config.gravity_correction_scale)
            if not gcorr.payload_matches(config.gravity_payload):
                raise ValueError(
                    f"{config.gravity_correction_file} was fitted for gravity payload "
                    f"{gcorr.payload}, but gravity_payload is {config.gravity_payload}. "
                    "The correction is only right with the payload it was fitted for: "
                    "set gravity_payload to match, or refit "
                    "(tools/fit_gravity_correction.py --payload).")
            self._gravity_correction = gcorr
            log.info(f"Gravity correction from {config.gravity_correction_file}: "
                     f"{gcorr.describe()}")
            if not gcorr.meta.get("recorded_payload_checked", False):
                log.warn("The gravity correction's recorded payload wasn't checked on the "
                         "arm (see its note); treat it as provisional.")
        self._sdk_factory = sdk_factory
        self._log = log
        self._on_status = on_status
        self._on_move_status = on_move_status
        self._on_feedback = on_feedback

        self._sdk = None
        # Last "SDK .so not found/loadable" message, so it's logged once per
        # distinct cause rather than on every 1 s retry.
        self._sdk_load_error: Optional[str] = None
        # Whether InitAPI has ever succeeded -- before that there's no arm
        # session to switch back to position mode.
        self._ever_connected = False
        self._sdk_lock = threading.RLock()
        self._state_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._abort_move = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self._mode = Mode.IDLE
        self._connected = False
        self._disconnected_since: Optional[float] = None
        self._desired_torques = [0.0] * config.n_joints
        self._last_cmd_time: Optional[float] = None
        self._enabled_at: Optional[float] = None
        self._cmd_stale_warned = False
        self._consecutive_sdk_errors = 0
        self._tick = 0
        # The firmware's error log and status flags (see firmware_diag.py).
        self._fw = FirmwareMonitor()
        self._last_position_deg: Optional[list[float]] = None
        self._last_diagnostics: Optional[dict] = None
        # Actuator temperatures when the torque sensors were last zeroed by this
        # bridge (None: not zeroed this session, or temperatures unknown then).
        self._zero_temps: Optional[list[float]] = None
        # Automatic re-enables after firmware drop-outs (perf_counter times) and a
        # generation counter: disable()/shutdown bump it to cancel a pending one.
        self._auto_reenables: collections.deque = collections.deque()
        self._auto_reenable_gen = 0
        # (perf_counter, pose) at the last GetTrajectoryTorqueMode read that said 1.
        self._last_torque_ok: Optional[tuple[float, list]] = None
        self._diagnostics_ok = True
        # (t, pos_deg, vel_deg_s, effort_nm) for the settle check; a little
        # more than SETTLE_SEC at the control rate.
        self._recent = collections.deque(
            maxlen=int(SETTLE_SEC * config.control_rate_hz * 1.5) + 2)
        self._last_gravity_estimate: Optional[list[float]] = None
        # Joints whose position, velocity and effort have all read exactly
        # 0.0 for SILENT_JOINT_TICKS ticks -- see _update_silent_joints.
        self._zero_ticks = [0] * config.n_joints
        self._silent_joints: set[int] = set()
        self._log_gate_times: dict[str, float] = {}

    # ── Public API ────────────────────────────────────────────────────────────

    @property
    def enabled(self) -> bool:
        with self._state_lock:
            return self._mode is Mode.TORQUE

    @property
    def connected(self) -> bool:
        return self._connected

    @property
    def sdk_loaded(self) -> bool:
        return self._sdk is not None

    def start(self) -> bool:
        """Connect and start the control thread. False if the first connect failed
        (the thread still starts and keeps retrying)."""
        ok = self._connect()
        if not ok and self.sdk_loaded:
            self._mark_disconnected("initial connect failed -- see the error above")
        elif not ok:
            self._on_status(False)
        self._thread = threading.Thread(target=self._run, daemon=True, name="gen2_control")
        self._thread.start()
        self._on_move_status("IDLE")
        return ok

    def request_stop(self) -> None:
        """Ask the control loop (and any move) to stop, without waiting or
        touching the SDK. Safe to call from any thread, e.g. an rclpy
        on_shutdown callback; shutdown() then finishes the job."""
        self._abort_move.set()
        self._stop_event.set()
        self._auto_reenable_gen += 1

    def shutdown(self) -> None:
        """Stop the loop, restore position mode, close the SDK. Never blocks
        for long: every lock acquire and thread join is bounded."""
        self.request_stop()
        if self._thread is not None:
            self._thread.join(timeout=3.0)
        with self._state_lock:
            self._mode = Mode.IDLE
        self._restore_position_mode()
        self._close_sdk()

    def set_torque_command(self, torques_nm: Sequence[float]) -> bool:
        if len(torques_nm) != self._cfg.n_joints:
            self._log_throttled(
                "warn", "torque_cmd_size",
                f"Expected {self._cfg.n_joints} torque values, got {len(torques_nm)}. "
                "Ignoring.", 2.0)
            return False
        with self._state_lock:
            self._desired_torques = [float(t) for t in torques_nm]
            self._last_cmd_time = time.perf_counter()
        return True

    def enable(self) -> tuple[bool, str]:
        with self._state_lock:
            if self._mode is Mode.TORQUE:
                return True, "Torque control already enabled."
            if self._mode is not Mode.IDLE:
                return False, f"Cannot enable while {self._mode.value}."
            if not self._connected:
                return False, "Arm not connected."
            blocking = self._silent_joints - set(self._cfg.ignore_silent_joints)
            if blocking:
                joints = sorted(j + 1 for j in blocking)
                return False, (f"Joint(s) {joints} report no data (exactly 0 position, "
                               "velocity and effort) -- not enabling torque on an arm "
                               "whose joints can't all be read.")
            # Without a live command stream the watchdog would just disable
            # again cmd_timeout_sec after enabling.
            age = (float("inf") if self._last_cmd_time is None
                   else time.perf_counter() - self._last_cmd_time)
            if age > self._cfg.cmd_timeout_sec:
                return False, ("No torque commands arriving on gen2/joint_torque_command "
                               + ("yet" if self._last_cmd_time is None
                                  else f"for {age:.1f}s")
                               + " -- start springcontroller (wait for its SAFE status) "
                               "or the zero-torque publisher first.")
            self._mode = Mode.ENABLING
        ok, msg = self._enter_torque_mode()
        with self._state_lock:
            # A disable() or disconnect while the enable sequence ran has
            # already moved the mode off ENABLING -- that wins.
            cancelled = self._mode is not Mode.ENABLING
            if ok and cancelled:
                ok, msg = False, "Enable cancelled by a disable/disconnect mid-sequence."
            if not cancelled:
                self._mode = Mode.TORQUE if ok else Mode.IDLE
            if ok:
                self._desired_torques = [0.0] * self._cfg.n_joints
                self._last_cmd_time = time.perf_counter()  # grace period starts now
                self._enabled_at = self._last_cmd_time
        if cancelled:
            self._restore_position_mode()
        self._cmd_stale_warned = False
        self._on_status(ok)
        # Separate calls: rclpy fixes a call site's severity at its first use.
        if ok:
            self._log.info(msg)
        else:
            self._log.error(msg)
        return ok, msg

    def disable(self) -> tuple[bool, str]:
        with self._state_lock:
            self._auto_reenable_gen += 1          # a deliberate disable wins
            was = self._mode
            if was is Mode.MOVING:
                return False, "A joint move is in progress -- use abort_move."
            self._mode = Mode.IDLE
        if was is Mode.TORQUE or was is Mode.ENABLING:
            self._restore_position_mode()
        self._on_status(False)
        self._log.info("Torque control DISABLED (position mode).")
        return True, "Torque control disabled."

    def request_move(self, target_rad: Sequence[float]) -> tuple[bool, str]:
        """Start a high-level joint move [rad]. Collision checking the target is
        the caller's job, same as gen3_torque_control."""
        if len(target_rad) != self._cfg.n_joints:
            return False, f"Expected {self._cfg.n_joints} joint angles, got {len(target_rad)}."
        with self._state_lock:
            if self._mode is not Mode.IDLE:
                return False, f"Cannot move while {self._mode.value}."
            if not self._connected or self._last_position_deg is None:
                return False, "No joint feedback yet."
            self._mode = Mode.MOVING
            current = list(self._last_position_deg)
        self._abort_move.clear()
        self._on_move_status("MOVING")
        threading.Thread(
            target=self._execute_move, args=([math.degrees(a) for a in target_rad], current),
            daemon=True, name="gen2_joint_move",
        ).start()
        return True, "Move started."

    def abort_move(self) -> tuple[bool, str]:
        with self._state_lock:
            moving = self._mode is Mode.MOVING
        if not moving:
            return True, "No move in progress."
        self._abort_move.set()
        ok = self._sdk_call_bounded("EraseAllTrajectories",
                                    lambda sdk: sdk.erase_all_trajectories())
        return ok, "Trajectories erased." if ok else "EraseAllTrajectories failed."

    def clear_faults(self) -> tuple[bool, str]:
        """The Gen2 SDK has no fault-clearing call; kinova-ros recovers a wedged
        arm by restarting the control API, so this does the same."""
        with self._state_lock:
            if self._mode is not Mode.IDLE:
                return False, f"Only available while idle (currently {self._mode.value})."

        def restart(sdk):
            sdk.stop_control_api()
            sdk.start_control_api()
        ok = self._sdk_call_bounded("Stop/StartControlAPI", restart)
        if ok:
            self._on_move_status("IDLE")
        return ok, "Control API restarted." if ok else "Control API restart failed."

    def zero_torque_sensors(self) -> tuple[bool, str]:
        with self._state_lock:
            if self._mode is not Mode.IDLE:
                return False, f"Only available while idle (currently {self._mode.value})."
            pos = self._last_position_deg
            recent = list(self._recent)
        if pos is None:
            return False, "No joint feedback yet."
        off = candle_pose_violations(pos, self._cfg.candle_check_joints)
        if off:
            checked = [j + 1 for j in self._cfg.candle_check_joints]
            return False, (
                f"Not in the candle pose (joints {checked} at pi rad +- "
                f"{math.radians(CANDLE_TOLERANCE_DEG):.2f} rad); joints {off} are out. "
                "Not zeroing.")
        unsettled = settle_violations(recent, time.perf_counter(),
                                      self._cfg.candle_check_joints)
        if unsettled:
            return False, ("The arm hasn't settled yet: " + "; ".join(unsettled)
                           + f". Wait until it's been still for {SETTLE_SEC:.0f} s, "
                           "then zero again. Not zeroing.")

        def zero(sdk):
            for addr in ACTUATOR_ADDRESSES[:self._cfg.n_joints]:
                sdk.set_torque_zero(addr)
        ok = self._sdk_call_bounded("SetTorqueZero", zero)
        if not ok:
            return False, "SetTorqueZero failed."
        diag = self._last_diagnostics
        if diag is not None and time.time() - diag["time"] <= ZERO_TEMP_MAX_AGE_SEC:
            self._zero_temps = [float(t) for t in diag["actuator_temp_c"]]
            return True, ("Torque sensors zeroed at actuator temps (C) "
                          f"{[round(t, 1) for t in self._zero_temps]}.")
        self._zero_temps = None
        return True, "Torque sensors zeroed (actuator temperatures unknown -- no drift warning)."

    def zero_temp_drift(self) -> Optional[tuple[int, float, float, float]]:
        """(1-based joint, temp at zero, temp now, change) for the joint whose
        temperature has moved most since zeroing, if that's more than
        zero_temp_warn_c; else None."""
        limit = self._cfg.zero_temp_warn_c
        zero, diag = self._zero_temps, self._last_diagnostics
        if limit <= 0.0 or zero is None or diag is None:
            return None
        now = diag["actuator_temp_c"]
        j = max(range(min(len(zero), len(now))), key=lambda i: abs(now[i] - zero[i]))
        d = now[j] - zero[j]
        return (j + 1, zero[j], now[j], d) if abs(d) > limit else None

    # ── Connection ────────────────────────────────────────────────────────────

    def _connect(self) -> bool:
        with self._sdk_lock:
            if self._sdk is None:
                try:
                    self._sdk = self._sdk_factory()
                except KinovaSdkLoadError as exc:
                    if str(exc) != self._sdk_load_error:
                        self._log.error(
                            f"Kinova SDK not loaded: {exc} Retrying every "
                            f"{RECONNECT_INTERVAL_SEC:.0f} s.")
                        self._sdk_load_error = str(exc)
                    return False
                if self._sdk_load_error is not None:
                    self._log.info("Kinova SDK loaded.")
                    self._sdk_load_error = None
            try:
                sdk = self._sdk
                # Same query sequence as kinova-ros's KinovaComm constructor
                # (GetAPIVersion; InitAPI; devices; SetActiveDevice;
                # GetGeneralInformations; GetClientConfigurations;
                # GetQuickStatus; then the control-API kick), which reads
                # joint 7 correctly on this arm. With the info queries
                # skipped, joint 7 read back as exactly 0 (whether they're
                # what fixes it is unconfirmed -- see _update_silent_joints).
                api_version = sdk.get_api_version()
                sdk.init_api()
                devices = sdk.get_devices()
                if not devices:
                    self._log_throttled("error", "no_devices",
                                        "No Kinova arm found on USB.", 5.0)
                    self._close_sdk()
                    return False
                want = self._cfg.serial_number.strip()
                matches = [d for d in devices if not want or d.serial == want]
                if not matches:
                    self._log.error(
                        f"No arm with serial {want!r}; found "
                        f"{[d.serial for d in devices]}.")
                    self._close_sdk()
                    return False
                sdk.set_active_device(matches[0])
                sdk.get_general_informations()
                model = sdk.get_client_model()
                status = sdk.get_quick_status()
                robot_type = ROBOT_TYPE_NAMES.get(status.RobotType, str(status.RobotType))
                self._log.info(
                    f"Kinova API {'.'.join(map(str, api_version))}; arm model {model!r}, "
                    f"robot type {robot_type}, torque sensors status "
                    f"{status.TorqueSensorsStatus}.")
                if self._cfg.n_joints == 7 and status.RobotType != SPHERICAL_7DOF_SERVICE:
                    self._log.error(
                        f"The arm reports robot type {robot_type}, not "
                        "SPHERICAL_7DOF_SERVICE -- the controller may not report or "
                        "drive all 7 joints.")
                # kinova_comm.cpp: "On a cold boot the arm may not respond to
                # commands from the API right away. This kick-starts the
                # Control API so that it's ready to go."
                sdk.start_control_api()
                sdk.stop_control_api()
                sdk.start_control_api()
                for line in self._fw.baseline(sdk, show_last=0):
                    self._log.info(line)
                if self._cfg.firmware_full_log and self._fw.error_count is not None:
                    for line in self._fw.summarize_all(self._fw.error_count,
                                                       sdk.get_system_error):
                        self._log.info(line)
                self._connected = True
                self._ever_connected = True
                self._disconnected_since = None
                self._consecutive_sdk_errors = 0
                self._log.info(f"Connected to Kinova arm {matches[0].serial}.")
                return True
            except KinovaSdkError as exc:
                if exc.func == "InitAPI" and exc.code == ERROR_NO_DEVICE_FOUND:
                    self._log_throttled(
                        "error", "connect_failed",
                        "No Kinova arm found on USB (InitAPI: ERROR_NO_DEVICE_FOUND). "
                        "Is the arm powered on, finished booting, and its USB cable "
                        "plugged into this computer? `lsusb | grep 22cd` should list it.",
                        5.0)
                else:
                    self._log_throttled("error", "connect_failed",
                                        f"Connect failed: {exc}", 5.0)
                self._close_sdk()
                return False
            except Exception as exc:
                self._log_throttled("error", "connect_failed",
                                    f"Connect failed: {type(exc).__name__}: {exc}", 5.0)
                self._close_sdk()
                return False

    def _close_sdk(self) -> None:
        if self._sdk is None:
            return
        if not self._sdk_lock.acquire(timeout=LOCK_TIMEOUT_SEC):
            return
        try:
            self._sdk.close_api()
        except Exception:
            pass
        finally:
            self._sdk_lock.release()

    def _mark_disconnected(self, reason: str) -> None:
        if not self._connected and self._disconnected_since is not None:
            return
        self._connected = False
        self._disconnected_since = time.perf_counter()
        with self._state_lock:
            was = self._mode
            if was is not Mode.MOVING:
                self._mode = Mode.IDLE
        if was is Mode.MOVING:
            self._abort_move.set()
        self._log.error(f"Arm connection lost ({reason}) -- torque control DISABLED.")
        if self._ever_connected:
            self._restore_position_mode()
        self._on_status(False)

    def _attempt_reconnect(self) -> None:
        self._close_sdk()
        if self._connect():
            self._log.info("Reconnected to the arm -- ready to re-enable.")
            return
        # A missing SDK is reported once by _connect; the "check the arm's
        # power/USB" advice below would point at the wrong thing.
        if self.sdk_loaded and self._disconnected_since is not None:
            down_for = time.perf_counter() - self._disconnected_since
            if down_for > DEAD_LINK_WARN_AFTER_SEC:
                self._log_throttled(
                    "error", "dead_link",
                    f"Still unable to reach the arm after {down_for:.0f}s. Check "
                    "its power and USB cable, and whether the controller's "
                    "E-STOP/power switch was used. Torque stays DISABLED; "
                    "re-enable manually once it's back.",
                    DEAD_LINK_WARN_INTERVAL_SEC)

    # ── Mode switching ────────────────────────────────────────────────────────

    def _enter_torque_mode(self) -> tuple[bool, str]:
        if not self._sdk_lock.acquire(timeout=LOCK_TIMEOUT_SEC):
            return False, "Could not acquire the SDK lock -- not enabling."
        try:
            sdk = self._sdk
            cfg = self._cfg
            configure(sdk, TorqueSetup(
                safety_factor=cfg.torque_safety_factor,
                payload=cfg.gravity_payload,
                control_type=TORQUE_CONTROL_TYPES[cfg.torque_control_type],
                inactivity_type=(None if cfg.torque_inactivity_type < 0
                                 else cfg.torque_inactivity_type),
                robot_protection=(None if cfg.torque_robot_protection < 0
                                  else cfg.torque_robot_protection),
                gravity_type=cfg.gravity_type,
                gravity_params=cfg.gravity_params,
            ))
            mismatch = self._enable_mismatch(sdk)
            worst = max(range(cfg.n_joints), key=lambda j: abs(mismatch[j]))
            if 0.0 < cfg.enable_mismatch_limit_nm < abs(mismatch[worst]):
                return False, enable_mismatch_message(mismatch, cfg.enable_mismatch_limit_nm)
            result = switch_and_confirm(sdk, cfg.n_joints, cfg.torque_mode_confirm_sec)
            if not result.ok:
                sdk.switch_trajectory_torque(False)
                return False, ("SwitchTrajectoryTorque(TORQUE) accepted but the arm never "
                               f"reported torque mode ({result.describe()}) -- staying in "
                               "position mode. tools/torque_switch_probe.py tests which "
                               "setup step is responsible.")
            prot = ("firmware default" if cfg.torque_robot_protection < 0
                    else cfg.torque_robot_protection)
            drift = self.zero_temp_drift()
            drift_note = f" {zero_temp_drift_message(*drift)}" if drift else ""
            return True, (f"Torque control ENABLED ({cfg.torque_control_type}, "
                          f"payload {cfg.gravity_payload[0]:.2f} kg, robot protection {prot}, "
                          f"ripple x{cfg.torque_correction_scale:g}"
                          f"{'' if self._correction else ' (none)'}, gravity correction "
                          f"x{cfg.gravity_correction_scale:g}"
                          f"{'' if self._gravity_correction else ' (none)'}, "
                          f"sensor vs gravity estimate at enable: largest "
                          f"{abs(mismatch[worst]):.2f} N*m on joint {worst + 1}; "
                          f"confirmed after {result.waited_sec:.2f}s).{drift_note}")
        except Exception as exc:
            try:
                self._sdk.switch_trajectory_torque(False)
            except Exception:
                pass
            return False, f"Enable failed: {type(exc).__name__}: {exc}"
        finally:
            self._sdk_lock.release()

    def _enable_mismatch(self, sdk) -> list[float]:
        """Mean (sensor torque - firmware gravity estimate) per joint over a few
        reads, taken after the payload is set. Joints in ignore_silent_joints
        read 0."""
        n = self._cfg.n_joints
        acc = [0.0] * n
        for _ in range(ENABLE_MISMATCH_SAMPLES):
            eff = sdk.get_angular_force()[:n]
            est = sdk.get_angular_torque_gravity_estimation()[:n]
            acc = [a + e - g for a, e, g in zip(acc, eff, est)]
        return [0.0 if j in self._cfg.ignore_silent_joints else a / ENABLE_MISMATCH_SAMPLES
                for j, a in enumerate(acc)]

    def _restore_position_mode(self) -> None:
        """Best-effort, bounded: the disable/shutdown/fault path must never hang."""
        if self._sdk is None:
            return
        if not self._sdk_lock.acquire(timeout=LOCK_TIMEOUT_SEC):
            self._log.error("Could not acquire the SDK lock to restore position mode.")
            return
        try:
            self._sdk.switch_trajectory_torque(False)
        except Exception as exc:
            self._log.warn(f"SwitchTrajectoryTorque(POSITION) failed: {exc}")
        finally:
            self._sdk_lock.release()

    def _force_disable(self, reason: str) -> None:
        """Called from the control thread when something forces torque off."""
        with self._state_lock:
            if self._mode is not Mode.TORQUE:
                return
            self._mode = Mode.IDLE
        self._log.error(f"{reason} -- torque control DISABLED.")
        self._restore_position_mode()
        self._on_status(False)

    def _schedule_auto_reenable(self, held_sec: float, drop_pose: Sequence[float]) -> None:
        """After a firmware drop-out: re-enable in auto_reenable_delay_sec on a
        timer thread (enable() takes up to torque_mode_confirm_sec, too long to
        block the control loop), unless that would exceed
        auto_reenable_per_min in the last minute."""
        n = self._cfg.auto_reenable_per_min
        if n <= 0:
            return
        if not held_sec >= AUTO_REENABLE_MIN_HELD_SEC:
            self._log.error(
                f"Not re-enabling automatically: torque dropped {held_sec:.2f}s after "
                "enable, so the firmware is rejecting this pose (see "
                "enable_mismatch_limit_nm). Move the arm and enable manually.")
            return
        now = time.perf_counter()
        with self._state_lock:
            while self._auto_reenables and now - self._auto_reenables[0] > AUTO_REENABLE_WINDOW_SEC:
                self._auto_reenables.popleft()
            if len(self._auto_reenables) >= n:
                limited = True
            else:
                limited = False
                self._auto_reenables.append(now)
                count = len(self._auto_reenables)
            gen = self._auto_reenable_gen
        if limited:
            self._log.error(
                f"Not re-enabling automatically: already re-enabled {n} time(s) in the last "
                f"{AUTO_REENABLE_WINDOW_SEC:.0f} s (auto_reenable_per_min). Enable manually "
                "once the arm is ready.")
            return
        self._log.warn(
            f"Will re-enable torque automatically once the arm is at rest, after at least "
            f"{self._cfg.auto_reenable_delay_sec:.1f} s ({count} of {n} allowed per minute).")
        threading.Thread(target=self._auto_reenable, args=(gen, list(drop_pose)),
                         daemon=True, name="gen2_auto_reenable").start()

    def _log_after_drop(self, drop_pose: list) -> None:
        """DROP_FOLLOWUP_SEC after a drop-out, log where the arm ended up --
        the drop-out message is written within 0.1 s, before any sag is over."""
        if self._stop_event.wait(DROP_FOLLOWUP_SEC):
            return
        with self._state_lock:
            pos = self._last_position_deg
        if pos is None:
            return
        joint, moved = self._moved_since(drop_pose, pos)
        self._log.warn(
            f"{DROP_FOLLOWUP_SEC:.0f} s after the drop-out: joint angles (deg) "
            f"{[round(p, 1) for p in pos]}; largest change since the last torque-mode "
            f"check: joint {joint} {moved:.1f} deg.")
        # Every error-log entry against the copy read at connect: the log is
        # full on arm -0, so new errors needn't change its count. One entry
        # per lock hold, so the control loop (maybe already re-enabled) runs on.
        if not self._cfg.firmware_full_log:
            return
        try:
            count = self._locked_sdk(lambda sdk: sdk.get_system_error_count())
            lines = self._fw.diff_all(
                count, lambda i: self._locked_sdk(lambda sdk: sdk.get_system_error(i)))
        except Exception as exc:
            lines = [f"error log unreadable after the drop-out: {exc}"]
        self._log.warn("Firmware error log after the drop-out:\n  " + "\n  ".join(lines))

    def _locked_sdk(self, fn):
        """fn(sdk) under the SDK lock, from a helper thread; raises if busy."""
        if self._sdk is None or not self._sdk_lock.acquire(timeout=LOCK_TIMEOUT_SEC):
            raise RuntimeError("SDK lock busy or no SDK")
        try:
            return fn(self._sdk)
        finally:
            self._sdk_lock.release()

    def _moved_since(self, drop_pose: Sequence[float],
                     pos: Sequence[float]) -> tuple[int, float]:
        """(1-based joint, deg) of the largest move from drop_pose to pos."""
        cont = set(self._cfg.continuous_joints)
        d = [abs(wrap_deg(p - q)) if i in cont else abs(p - q)
             for i, (p, q) in enumerate(zip(pos, drop_pose))]
        j = max(range(len(d)), key=d.__getitem__)
        return j + 1, d[j]

    def _auto_reenable(self, gen: int, drop_pose: list) -> None:
        """Wait auto_reenable_delay_sec, then for the arm to be still; re-enable
        only if it hasn't moved more than AUTO_REENABLE_MAX_MOVE_DEG since the
        drop. Gives up (and says why) otherwise."""
        def cancelled() -> bool:
            with self._state_lock:
                return (gen != self._auto_reenable_gen or self._stop_event.is_set()
                        or self._mode is not Mode.IDLE)
        start = time.perf_counter()
        if self._stop_event.wait(self._cfg.auto_reenable_delay_sec) or cancelled():
            return
        while True:
            if cancelled():
                return
            with self._state_lock:
                recent = list(self._recent)
            now = time.perf_counter()
            if recent:
                joint, moved = self._moved_since(drop_pose, recent[-1][1])
                if moved > AUTO_REENABLE_MAX_MOVE_DEG:
                    self._log.error(
                        f"Not re-enabling automatically: joint {joint} moved {moved:.1f} deg "
                        f"after the drop-out (limit {AUTO_REENABLE_MAX_MOVE_DEG:.0f}). Check the "
                        "arm and enable manually.")
                    return
                window = [r for r in recent if now - r[0] <= AUTO_REENABLE_STILL_SEC]
                long_enough = recent[0][0] <= now - AUTO_REENABLE_STILL_SEC
                if long_enough and window and all(
                        abs(v) < AUTO_REENABLE_STILL_DEG_S for r in window for v in r[2]):
                    break
            if now - start > AUTO_REENABLE_SETTLE_TIMEOUT_SEC:
                self._log.error(
                    "Not re-enabling automatically: the arm didn't come to rest within "
                    f"{AUTO_REENABLE_SETTLE_TIMEOUT_SEC:.0f} s of the drop-out. Enable manually.")
                return
            if self._stop_event.wait(0.05):
                return
        self._log.info(
            f"Arm at rest {now - start:.1f} s after the drop-out; largest move since: "
            f"joint {joint} {moved:.1f} deg. Re-enabling.")
        self.enable()                             # logs its own outcome

    # ── Control loop ──────────────────────────────────────────────────────────

    def _run(self) -> None:
        dt = 1.0 / self._cfg.control_rate_hz
        while not self._stop_event.is_set():
            if not self._connected:
                self._attempt_reconnect()
                if not self._connected:
                    self._stop_event.wait(RECONNECT_INTERVAL_SEC)
                continue
            start = time.perf_counter()
            enabling_before = self._mode is Mode.ENABLING
            self.step()
            elapsed = time.perf_counter() - start
            # A tick overlapping the enable sequence just waited on the SDK
            # lock enable was holding -- not a real overrun.
            enabling = enabling_before or self._mode is Mode.ENABLING
            if elapsed > 2 * dt and not enabling:
                self._log_throttled(
                    "warn", "overrun",
                    f"Control tick took {elapsed * 1000:.1f} ms (target "
                    f"{dt * 1000:.0f} ms).", 5.0)
            remaining = dt - elapsed
            if remaining > 0:
                time.sleep(remaining)

    def step(self) -> None:
        """One control tick. Public so tests can drive it without the thread."""
        self._tick += 1
        with self._state_lock:
            mode = self._mode
            torques = list(self._desired_torques)
            last_cmd = self._last_cmd_time
            prev_pos = self._last_position_deg

        if mode is Mode.TORQUE and self._watchdog_tripped(last_cmd):
            self._force_disable(
                f"No torque command received in {self._cfg.cmd_timeout_sec:.2f}s")
            mode = Mode.IDLE

        try:
            with self._sdk_lock:
                sdk = self._sdk
                if mode is Mode.TORQUE:
                    # Correction from the previous tick's pose (10 ms old), before
                    # clamping so the limits still bound what's sent.
                    torques = [t + c + g for t, c, g in zip(
                        torques, self._correction_for(prev_pos),
                        self._gravity_correction_for(prev_pos))]
                    clamped = [max(-lim, min(lim, t))
                               for t, lim in zip(torques, self._cfg.torque_limit_nm)]
                    sdk.send_angular_torque_command(clamped)
                pos = sdk.get_angular_position()[:self._cfg.n_joints]
                vel = sdk.get_angular_velocity()[:self._cfg.n_joints]
                eff = sdk.get_angular_force()[:self._cfg.n_joints]
                if self._tick % self._cfg.gravity_estimate_every == 0:
                    self._last_gravity_estimate = (
                        sdk.get_angular_torque_gravity_estimation()[:self._cfg.n_joints])
                firmware_mode = None
                if mode is Mode.TORQUE and self._tick % self._cfg.mode_check_every == 0:
                    firmware_mode = sdk.get_trajectory_torque_mode()
                fw_errors, fw_changes, fw_snapshot = [], [], []
                if firmware_mode is not None and firmware_mode != 1:
                    # Before _force_disable switches to position mode, so the
                    # status flags still show the state the firmware dropped in.
                    fw_snapshot = self._fw.snapshot(sdk)
                elif (mode is not Mode.TORQUE and self._cfg.firmware_check_every > 0
                      and self._tick % self._cfg.firmware_check_every == 0):
                    fw_errors, fw_changes = self._fw.poll(sdk)
                if (self._diagnostics_ok and self._cfg.diagnostics_every > 0
                        and self._tick % self._cfg.diagnostics_every == 0):
                    self._read_diagnostics(sdk)
        except (KinovaSdkError, OSError) as exc:
            self._consecutive_sdk_errors += 1
            if self._consecutive_sdk_errors >= self._cfg.sdk_error_disconnect_count:
                self._mark_disconnected(
                    f"{self._consecutive_sdk_errors} consecutive SDK errors, "
                    f"last: {exc}")
            else:
                self._log_throttled(
                    "warn", "sdk_error",
                    f"SDK error in control tick ({self._consecutive_sdk_errors}/"
                    f"{self._cfg.sdk_error_disconnect_count}): {exc}", 1.0)
            return
        self._consecutive_sdk_errors = 0

        for line in fw_errors:
            self._log.warn(f"Firmware error log: {line}")
        if fw_changes:
            self._log.info("Firmware status changed: " + ", ".join(fw_changes))

        if firmware_mode == 1:
            self._last_torque_ok = (time.perf_counter(), list(pos))
        if firmware_mode is not None and firmware_mode != 1:
            self._log.error("Firmware state when it left torque mode:\n  "
                            + "\n  ".join(fw_snapshot))
            since = (time.perf_counter() - self._enabled_at
                     if self._enabled_at is not None else float("nan"))
            diag = self._last_diagnostics
            temps = (f" Last actuator temps (C): "
                     f"{[round(t, 1) for t in diag['actuator_temp_c']]}, read "
                     f"{time.time() - diag['time']:.1f}s before." if diag else "")
            angles = f" Joint angles (deg): {[round(p, 1) for p in pos]}"
            if self._last_torque_ok is not None:
                t_ok, pose_ok = self._last_torque_ok
                angles += (f"; at the last check still in torque mode, "
                           f"{time.perf_counter() - t_ok:.2f}s before: "
                           f"{[round(p, 1) for p in pose_ok]}")
            self._force_disable(
                f"The arm left torque mode on its own {since:.2f}s after enable "
                f"(GetTrajectoryTorqueMode = {firmware_mode}).{temps}{angles}.")
            mode = Mode.IDLE
            drop_pose = (self._last_torque_ok[1] if self._last_torque_ok is not None
                         else list(pos))
            self._last_torque_ok = None
            threading.Thread(target=self._log_after_drop, args=(drop_pose,),
                             daemon=True, name="gen2_drop_followup").start()
            self._schedule_auto_reenable(since, pos)

        self._update_silent_joints(pos, vel, eff)
        with self._state_lock:
            self._recent.append((time.perf_counter(), list(pos),
                                 [kinova_velocity_to_deg_s(v, self._cfg.velocity_scale)
                                  for v in vel], list(eff)))

        with self._state_lock:
            self._last_position_deg = list(pos)
            enabled = self._mode is Mode.TORQUE
        self._on_feedback(Feedback(
            position_deg=list(pos),
            velocity_deg_s=[kinova_velocity_to_deg_s(v, self._cfg.velocity_scale) for v in vel],
            effort_nm=list(eff),
            gravity_estimate_nm=self._last_gravity_estimate,
            enabled=enabled,
            correction_nm=self._correction_for(pos),
            gravity_correction_nm=self._gravity_correction_for(pos),
            diagnostics=self._last_diagnostics,
        ))

    def _update_silent_joints(self, pos, vel, eff) -> None:
        for i, (p, v, e) in enumerate(zip(pos, vel, eff)):
            if p == 0.0 and v == 0.0 and e == 0.0:
                self._zero_ticks[i] += 1
                if self._zero_ticks[i] == SILENT_JOINT_TICKS:
                    self._silent_joints.add(i)
                    if i in self._cfg.ignore_silent_joints:
                        self._log.warn(
                            f"Joint {i + 1} reports exactly 0 position, velocity and "
                            "effort -- the arm isn't sending data for it. Ignored "
                            "(ignore_silent_joints): torque is still commanded on it "
                            "with its state unknown.")
                        continue
                    self._log.error(
                        f"Joint {i + 1} reports exactly 0 position, velocity and effort "
                        "-- the arm isn't sending data for it. Torque enable is blocked "
                        "until it does.")
                    if self.enabled:
                        self._force_disable(f"Joint {i + 1} stopped reporting")
            else:
                if i in self._silent_joints:
                    self._silent_joints.discard(i)
                    self._log.info(f"Joint {i + 1} is reporting data again.")
                self._zero_ticks[i] = 0

    def _watchdog_tripped(self, last_cmd: Optional[float]) -> bool:
        age = float("inf") if last_cmd is None else time.perf_counter() - last_cmd
        if age > self._cfg.cmd_stale_warn_sec and not self._cmd_stale_warned:
            self._log.warn(
                f"Torque command age {age * 1000:.1f}ms exceeds "
                f"{self._cfg.cmd_stale_warn_sec * 1000:.0f}ms warn threshold "
                f"(disable threshold: {self._cfg.cmd_timeout_sec * 1000:.0f}ms).")
            self._cmd_stale_warned = True
        elif age <= self._cfg.cmd_stale_warn_sec:
            self._cmd_stale_warned = False
        return age > self._cfg.cmd_timeout_sec

    # ── Joint move ────────────────────────────────────────────────────────────

    def _execute_move(self, target_deg: list[float], current_deg: list[float]) -> None:
        cont = set(self._cfg.continuous_joints)
        target = [nearest_equivalent_deg(t, c) if i in cont else t
                  for i, (t, c) in enumerate(zip(target_deg, current_deg))]

        def err(pos: list[float]) -> list[float]:
            return [abs(wrap_deg(p - t)) if i in cont else abs(p - t)
                    for i, (p, t) in enumerate(zip(pos, target))]

        status = "FAILED: unknown"
        try:
            self._log.info("Moving to joint angles (rad): "
                           f"{[round(math.radians(t), 3) for t in target]}")
            with self._sdk_lock:
                self._sdk.erase_all_trajectories()
                self._sdk.set_angular_control()
                self._sdk.send_angular_position(target, *self._cfg.move_speed_deg_s)

            deadline = time.perf_counter() + self._cfg.move_timeout_sec
            ref_pos = list(current_deg)
            ref_time = time.perf_counter()
            while True:
                if self._abort_move.wait(MOVE_POLL_SEC):
                    status = "ABORTED"
                    break
                with self._state_lock:
                    pos = list(self._last_position_deg or current_deg)
                if max(err(pos)) <= MOVE_TOLERANCE_DEG:
                    status = "SUCCEEDED"
                    break
                now = time.perf_counter()
                if any(abs(p - r) > MOVE_STALL_DEG for p, r in zip(pos, ref_pos)):
                    ref_pos, ref_time = pos, now
                elif now - ref_time > MOVE_STALL_SEC:
                    status = "ABORTED"
                    self._log.warn(
                        "Joint move stalled (no joint moved "
                        f">{math.radians(MOVE_STALL_DEG):.3f} rad in {MOVE_STALL_SEC}s); "
                        "remaining error (rad): "
                        f"{[round(math.radians(e), 3) for e in err(pos)]}")
                    break
                if now > deadline:
                    status = "TIMEOUT"
                    break
            if status != "SUCCEEDED":
                self._sdk_call_bounded("EraseAllTrajectories",
                                       lambda sdk: sdk.erase_all_trajectories())
        except Exception as exc:
            status = f"FAILED: {exc}"
        finally:
            with self._state_lock:
                if self._mode is Mode.MOVING:
                    self._mode = Mode.IDLE
            if status == "SUCCEEDED":
                self._log.info(f"Joint move finished: {status}")
            else:
                self._log.warn(f"Joint move finished: {status}")
            self._on_move_status(status)

    # ── Helpers ───────────────────────────────────────────────────────────────

    def _correction_for(self, pos_deg) -> list[float]:
        if self._correction is None:
            return [0.0] * self._cfg.n_joints
        return self._correction.offsets(pos_deg, self._cfg.n_joints)

    def _read_diagnostics(self, sdk) -> None:
        """Caller holds the SDK lock. A failure turns diagnostics off for the
        session rather than counting as a control-tick SDK error."""
        try:
            info = sdk.get_sensors_info()
            info["motor_current_a"] = sdk.get_angular_current()[:self._cfg.n_joints]
        except (KinovaSdkError, OSError, AttributeError) as exc:
            self._diagnostics_ok = False
            self._log.warn(f"Diagnostics unavailable ({exc}); not reading them again.")
            return
        info["actuator_temp_c"] = info["actuator_temp_c"][:self._cfg.n_joints]
        info["time"] = time.time()
        if self._zero_temps is not None:
            info["zero_temp_c"] = list(self._zero_temps)
        self._last_diagnostics = info
        drift = self.zero_temp_drift()
        if drift is not None:
            self._log_throttled("warn", "zero_temp_drift", zero_temp_drift_message(*drift),
                                ZERO_TEMP_WARN_INTERVAL_SEC)

    def _gravity_correction_for(self, pos_deg) -> list[float]:
        if self._gravity_correction is None:
            return [0.0] * self._cfg.n_joints
        return self._gravity_correction.offsets_for(pos_deg)

    def _sdk_call_bounded(self, name: str, fn: Callable[[object], None]) -> bool:
        if self._sdk is None or not self._connected:
            return False
        if not self._sdk_lock.acquire(timeout=LOCK_TIMEOUT_SEC):
            self._log.error(f"{name}: could not acquire the SDK lock.")
            return False
        try:
            fn(self._sdk)
            return True
        except Exception as exc:
            self._log.error(f"{name} failed: {exc}")
            return False
        finally:
            self._sdk_lock.release()

    def _log_throttled(self, level: str, key: str, message: str, interval_sec: float) -> None:
        """Thread-safe stand-in for rclpy's throttle_duration_sec= (which
        crashed gen3_torque_control when used from two threads)."""
        now = time.perf_counter()
        if now - self._log_gate_times.get(key, -1.0) >= interval_sec:
            # One call per severity: rclpy fixes a call site's severity at its
            # first use, and this helper is shared by warn and error callers.
            if level == "error":
                self._log.error(message)
            elif level == "warn":
                self._log.warn(message)
            else:
                self._log.info(message)
            self._log_gate_times[key] = now
