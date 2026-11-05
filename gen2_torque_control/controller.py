"""
controller.py
─────────────
ROS-free core of the Gen2 torque bridge: the mode state machine, the 100 Hz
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
from gen2_torque_control.torque_switch import TorqueSetup, configure, switch_and_confirm
from gen2_torque_control import trajectory as traj
from gen2_torque_control.trajectory import TrajectoryOutcome, TrajectorySpec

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
# many consecutive ticks (0.2 s at 100 Hz) isn't being reported by the SDK --
# a real encoder/torque sensor is never that exact.
SILENT_JOINT_TICKS = 20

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


class Mode(enum.Enum):
    IDLE = "IDLE"            # position mode, accepting enable/move
    ENABLING = "ENABLING"    # enable sequence in progress
    TORQUE = "TORQUE"        # torque mode, streaming commands
    MOVING = "MOVING"        # high-level joint move in progress
    TRAJECTORY = "TRAJECTORY"  # streaming velocity commands along a trajectory


class Logger(Protocol):
    def info(self, msg: str) -> None: ...
    def warn(self, msg: str) -> None: ...
    def error(self, msg: str) -> None: ...


@dataclass
class ControllerConfig:
    n_joints: int = 7
    torque_limit_nm: list[float] = field(
        default_factory=lambda: [40.0, 80.0, 40.0, 40.0, 20.0, 20.0, 20.0])
    control_rate_hz: float = 100.0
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
    # read the firmware's gravity-torque estimate.
    mode_check_every: int = 10
    gravity_estimate_every: int = 10
    # See kinova_velocity_to_deg_s. 1.0: on arm -0 the SDK's velocity already
    # matches d(position)/dt (kinova-ros's x2 made it read double, which
    # doubled springcontroller's velocity damping).
    velocity_scale: float = 1.0
    # FollowJointTrajectory tracking: each tick sends
    #   v = v_desired + traj_kp * (q_desired - q), clamped per joint,
    # as an ANGULAR_VELOCITY point. 1/s.
    traj_kp: float = 2.0
    # Per-joint velocity clamp [deg/s]: the URDF limits (0.628 rad/s on
    # joints 1-4, 0.838 on 5-6, 0.785 on 7).
    traj_max_vel_deg_s: list[float] = field(
        default_factory=lambda: [36.0, 36.0, 36.0, 36.0, 48.0, 48.0, 45.0])
    # The first point must be this close to the current pose.
    traj_start_tol_deg: float = 3.0
    # Defaults when the goal leaves a tolerance at 0 / unset.
    traj_path_tol_deg: float = 10.0
    traj_goal_tol_deg: float = 2.0
    traj_goal_time_tol_s: float = 1.0
    # "Stopped" at the goal: over the last traj_settle_window_s, every joint
    # moved less than traj_settle_range_deg. Judged from positions -- the
    # Gen2's velocity reading is too noisy for a sub-deg/s threshold.
    traj_settle_window_s: float = 0.25
    traj_settle_range_deg: float = 0.2
    # on_traj_feedback every Nth control tick (10 Hz at 100 Hz).
    traj_feedback_every: int = 10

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
        if len(self.traj_max_vel_deg_s) != self.n_joints:
            raise ValueError(f"traj_max_vel_deg_s needs {self.n_joints} entries.")
        if self.traj_kp < 0.0 or any(v <= 0.0 for v in self.traj_max_vel_deg_s):
            raise ValueError("traj_kp must be >= 0 and traj_max_vel_deg_s > 0.")


@dataclass
class Feedback:
    """One control tick's readings, in the SDK's own units."""
    position_deg: list[float]
    velocity_deg_s: list[float]
    effort_nm: list[float]
    gravity_estimate_nm: Optional[list[float]]
    enabled: bool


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
        on_traj_done: Optional[Callable[[TrajectoryOutcome], None]] = None,
        on_traj_feedback: Optional[Callable[[list, list, list], None]] = None,
    ) -> None:
        config.validate()
        self._cfg = config
        self._sdk_factory = sdk_factory
        self._log = log
        self._on_status = on_status
        self._on_move_status = on_move_status
        self._on_feedback = on_feedback
        # (desired_deg, actual_deg, error_deg) while a trajectory runs, and
        # its outcome once it ends. Both fire from the control thread.
        self._on_traj_done = on_traj_done or (lambda outcome: None)
        self._on_traj_feedback = on_traj_feedback or (lambda d, a, e: None)
        # Clock for trajectory timing; tests replace it to step time by hand.
        self._now: Callable[[], float] = time.perf_counter
        self._traj: Optional[TrajectorySpec] = None
        self._traj_t0 = 0.0
        self._traj_cancel = False
        # (t, pos_deg) since the trajectory's end, for the settle check.
        self._traj_settle: collections.deque = collections.deque()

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
        self._last_position_deg: Optional[list[float]] = None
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
        (self._log.info if ok else self._log.error)(msg)
        return ok, msg

    def disable(self) -> tuple[bool, str]:
        with self._state_lock:
            was = self._mode
            if was is Mode.MOVING:
                return False, "A joint move is in progress -- use abort_move."
            if was is Mode.TRAJECTORY:
                return False, "A trajectory is running -- cancel it (or use abort_move)."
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

    def start_trajectory(self, spec: TrajectorySpec) -> tuple[bool, str]:
        """Start tracking a joint trajectory (degrees). Only from IDLE, i.e. in
        position mode -- torque control must be disabled first. The outcome
        arrives through on_traj_done."""
        reason = traj.validate(spec, self._cfg.n_joints)
        if reason is not None:
            return False, reason
        cont = set(self._cfg.continuous_joints)
        with self._state_lock:
            if self._mode is not Mode.IDLE:
                return False, f"Cannot run a trajectory while {self._mode.value}."
            if not self._connected or self._last_position_deg is None:
                return False, "No joint feedback yet."
            current = list(self._last_position_deg)
            spec = traj.prepend_start(traj.unwrap(spec, current, sorted(cont)), current)
            start_err = [abs(wrap_deg(p - c)) if i in cont else abs(p - c)
                         for i, (p, c) in enumerate(zip(spec.positions_deg[0], current))]
            if max(start_err) > self._cfg.traj_start_tol_deg:
                worst = start_err.index(max(start_err))
                return False, (f"Trajectory starts {max(start_err):.1f} deg from the current "
                               f"pose on joint {worst + 1} (allowed "
                               f"{self._cfg.traj_start_tol_deg:.1f} deg). Leave the start "
                               "out instead: give only points with time_from_start > 0 and "
                               "it starts from wherever the arm is.")
            too_fast = self._speed_violation(spec)
            if too_fast is not None:
                return False, too_fast
            self._mode = Mode.TRAJECTORY
            self._traj_settle.clear()
            self._traj = spec
            self._traj_cancel = False
        try:
            with self._sdk_lock:
                self._sdk.erase_all_trajectories()
                self._sdk.set_angular_control()
        except Exception as exc:
            with self._state_lock:
                self._mode = Mode.IDLE
                self._traj = None
            return False, f"Could not start the trajectory: {exc}"
        with self._state_lock:
            self._traj_t0 = self._now()
        self._on_move_status("MOVING")
        self._log.info(f"Following a {len(spec.times)}-point trajectory "
                       f"({spec.duration:.2f}s).")
        return True, "Trajectory started."

    def _speed_violation(self, spec: TrajectorySpec) -> Optional[str]:
        """Why the plan is too fast for traj_max_vel_deg_s, or None. Tracking
        clamps to that limit, so a faster plan would only fall behind and
        abort mid-way -- reject it up front with the duration it needs."""
        peaks = traj.peak_speeds(spec)
        ratios = [p / lim for p, lim in zip(peaks, self._cfg.traj_max_vel_deg_s)]
        worst = max(range(len(ratios)), key=lambda i: ratios[i])
        if ratios[worst] <= 1.0 + 1e-6:
            return None
        return (f"Trajectory too fast: joint {worst + 1} would need {peaks[worst]:.1f} deg/s, "
                f"above its {self._cfg.traj_max_vel_deg_s[worst]:.1f} deg/s limit "
                f"(traj_max_vel_deg_s). It lasts {spec.duration:.2f}s; stretched evenly it "
                f"needs at least {spec.duration * ratios[worst]:.2f}s. Retime it (MoveIt: "
                "lower velocity scaling) or use gen2_send_joint_goal, which picks a safe "
                "duration.")

    def cancel_trajectory(self) -> bool:
        """Ask the control loop to stop the running trajectory; the outcome
        (ABORTED) arrives through on_traj_done on the next tick."""
        with self._state_lock:
            if self._mode is not Mode.TRAJECTORY:
                return False
            self._traj_cancel = True
        return True

    def abort_move(self) -> tuple[bool, str]:
        if self.cancel_trajectory():
            return True, "Trajectory cancelled."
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
        return ok, "Torque sensors zeroed." if ok else "SetTorqueZero failed."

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
        if was is Mode.TRAJECTORY:
            # No SDK calls: the link is gone, and Gen2 velocity mode stops
            # by itself once points stop arriving.
            self._finish_trajectory(TrajectoryOutcome(
                traj.PATH_TOLERANCE_VIOLATED, "ABORTED",
                f"Arm connection lost mid-trajectory ({reason})."))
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
            result = switch_and_confirm(sdk, cfg.n_joints, cfg.torque_mode_confirm_sec)
            if not result.ok:
                sdk.switch_trajectory_torque(False)
                return False, ("SwitchTrajectoryTorque(TORQUE) accepted but the arm never "
                               f"reported torque mode ({result.describe()}) -- staying in "
                               "position mode. tools/torque_switch_probe.py tests which "
                               "setup step is responsible.")
            return True, (f"Torque control ENABLED ({cfg.torque_control_type}, "
                          f"payload {cfg.gravity_payload[0]:.2f} kg, "
                          f"confirmed after {result.waited_sec:.2f}s).")
        except Exception as exc:
            try:
                self._sdk.switch_trajectory_torque(False)
            except Exception:
                pass
            return False, f"Enable failed: {type(exc).__name__}: {exc}"
        finally:
            self._sdk_lock.release()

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

        if mode is Mode.TORQUE and self._watchdog_tripped(last_cmd):
            self._force_disable(
                f"No torque command received in {self._cfg.cmd_timeout_sec:.2f}s")
            mode = Mode.IDLE

        try:
            with self._sdk_lock:
                sdk = self._sdk
                if mode is Mode.TORQUE:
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
                traj_outcome, traj_fb = None, None
                if mode is Mode.TRAJECTORY:
                    traj_outcome, traj_fb = self._trajectory_tick(
                        sdk, pos, [kinova_velocity_to_deg_s(v, self._cfg.velocity_scale)
                                   for v in vel])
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

        if traj_fb is not None:
            self._on_traj_feedback(*traj_fb)
        if traj_outcome is not None:
            self._finish_trajectory(traj_outcome)

        if firmware_mode is not None and firmware_mode != 1:
            since = (time.perf_counter() - self._enabled_at
                     if self._enabled_at is not None else float("nan"))
            self._force_disable(
                f"The arm left torque mode on its own {since:.2f}s after enable "
                f"(GetTrajectoryTorqueMode = {firmware_mode}). Kinova's documented "
                "causes: measured vs computed gravity torques too different (zero the "
                "torque sensors at candle; check gravity_payload), the torque "
                "safety-factor velocity threshold, or the firmware's command-"
                "inactivity timeout")
            mode = Mode.IDLE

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

    # ── Trajectory ────────────────────────────────────────────────────────────

    def _trajectory_tick(self, sdk, pos: list[float], vel_deg_s: list[float]):
        """One tracking step, called with _sdk_lock held. Sends this tick's
        velocity command, or stops the arm and returns an outcome. Returns
        (outcome or None, feedback tuple or None)."""
        cfg = self._cfg
        with self._state_lock:
            spec, t0, cancel = self._traj, self._traj_t0, self._traj_cancel
        if spec is None:
            return None, None
        n = cfg.n_joints
        if cancel:
            self._stop_velocity(sdk)
            return TrajectoryOutcome(traj.SUCCESSFUL, "ABORTED", "Trajectory cancelled."), None

        t = self._now() - t0
        q_d, qd_d = traj.sample(spec, t)
        cont = set(cfg.continuous_joints)
        err = [wrap_deg(d - p) if i in cont else d - p
               for i, (d, p) in enumerate(zip(q_d, pos))]
        path_tol = spec.path_tol_deg or [cfg.traj_path_tol_deg] * n
        goal_tol = spec.goal_tol_deg or [cfg.traj_goal_tol_deg] * n
        goal_time_tol = (cfg.traj_goal_time_tol_s if spec.goal_time_tol_s is None
                         else spec.goal_time_tol_s)

        if t <= spec.duration:
            bad = [i for i in range(n) if abs(err[i]) > path_tol[i]]
            if bad:
                self._stop_velocity(sdk)
                return TrajectoryOutcome(
                    traj.PATH_TOLERANCE_VIOLATED, "ABORTED",
                    f"Path tolerance violated at t={t:.2f}s on joint(s) "
                    f"{[i + 1 for i in bad]}: error (deg) "
                    f"{[round(err[i], 1) for i in bad]}."), None
        else:
            window = self._traj_settle
            window.append((t, list(pos)))
            while window and window[0][0] < t - cfg.traj_settle_window_s:
                window.popleft()
            spanned = t - window[0][0] >= cfg.traj_settle_window_s - 1e-9 or \
                t - spec.duration >= cfg.traj_settle_window_s
            moved = [max(p[i] for _, p in window) - min(p[i] for _, p in window)
                     for i in range(n)]
            in_tol = all(abs(err[i]) <= goal_tol[i] for i in range(n))
            stopped = spanned and all(m <= cfg.traj_settle_range_deg for m in moved)
            if in_tol and stopped:
                self._stop_velocity(sdk)
                return TrajectoryOutcome(traj.SUCCESSFUL, "SUCCEEDED",
                                         "Trajectory finished."), None
            if t > spec.duration + goal_time_tol:
                self._stop_velocity(sdk)
                reasons = []
                if not in_tol:
                    bad = [i for i in range(n) if abs(err[i]) > goal_tol[i]]
                    reasons.append(
                        f"joint(s) {[i + 1 for i in bad]} outside the goal tolerance: error "
                        f"(deg) {[round(err[i], 2) for i in bad]}, allowed "
                        f"{[round(goal_tol[i], 2) for i in bad]}")
                if not stopped:
                    moving = [i for i in range(n) if moved[i] > cfg.traj_settle_range_deg]
                    reasons.append(
                        f"joint(s) {[i + 1 for i in moving]} still moving: "
                        f"{[round(moved[i], 2) for i in moving]} deg in the last "
                        f"{cfg.traj_settle_window_s:.2f}s (allowed "
                        f"{cfg.traj_settle_range_deg:.2f})")
                return TrajectoryOutcome(
                    traj.GOAL_TOLERANCE_VIOLATED, "ABORTED",
                    f"Not settled {goal_time_tol:.2f}s after the trajectory ended: "
                    + "; ".join(reasons) + f". Final error (deg) "
                    f"{[round(e, 2) for e in err]}."), None

        cmd = [max(-lim, min(lim, v + cfg.traj_kp * e))
               for v, e, lim in zip(qd_d, err, cfg.traj_max_vel_deg_s)]
        sdk.send_angular_velocity(cmd)
        fb = None
        if self._tick % cfg.traj_feedback_every == 0:
            fb = (q_d, list(pos), err)
        return None, fb

    def _stop_velocity(self, sdk) -> None:
        """Called with _sdk_lock held. Best effort: a failure here still ends
        the trajectory, and velocity mode stops once points stop arriving."""
        try:
            sdk.send_angular_velocity([0.0] * self._cfg.n_joints)
            sdk.erase_all_trajectories()
        except Exception as exc:
            self._log.warn(f"Stopping the trajectory: {exc}")

    def _finish_trajectory(self, outcome: TrajectoryOutcome) -> None:
        with self._state_lock:
            if self._mode is Mode.TRAJECTORY:
                self._mode = Mode.IDLE
            self._traj = None
        (self._log.info if outcome.error_code == traj.SUCCESSFUL
         and outcome.move_status == "SUCCEEDED" else self._log.warn)(
            f"Trajectory finished: {outcome.move_status} -- {outcome.message}")
        self._on_move_status(outcome.move_status)
        self._on_traj_done(outcome)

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
            (self._log.info if status == "SUCCEEDED" else self._log.warn)(
                f"Joint move finished: {status}")
            self._on_move_status(status)

    # ── Helpers ───────────────────────────────────────────────────────────────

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
            getattr(self._log, level)(message)
            self._log_gate_times[key] = now
