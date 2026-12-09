#!/usr/bin/env python3
"""
Hold the arm in torque mode through Kinova's API alone (no ROS, no bridge)
and count how often the firmware drops out of torque mode on its own.

Kinova support asked whether the random drop-outs happen without our ROS 2
package. This answers it with exact timestamps, and splits the question in
two with --stream:

* none -- like Kinova's Torque Console: set the payload and safety factor,
  switch to torque mode, send no torque commands. The firmware's own
  gravity compensation holds the arm. (With no commands the firmware's
  command-inactivity setting applies; see --inactivity-type.)
* zero -- like our bridge: the same, but stream zero torques at 100 Hz with
  SendAngularTorqueCommand, reading position, velocity and torque every
  tick, as gen2_torque_node does. No ripple or gravity corrections are added.

Both poll GetTrajectoryTorqueMode every 0.1 s (the bridge's rate) and log
every change, with the joint angles, temperatures and the firmware's status
flags at the drop. If "none" drops at about the bridge's rate (0.3-0.5 per
minute at pose 6), the firmware does it on its own; if only "zero" drops,
our command stream is the trigger.

Stop gen2_torque_node, springcontroller and the Development Center / Torque
Console first: the SDK allows one USB session at a time.

Safety (the same rules as dropout_test.py):
* Re-enables after a drop only once every joint has been under
  --still-deg-s for --settle-sec, and within --pose-tol-deg of the start
  pose. Otherwise it stops.
* While in torque mode, if any joint moves faster than --max-vel-deg-s or
  strays more than --stray-deg from the start pose, it switches to position
  mode and stops.
* A drop within --reject-sec of enabling is the firmware refusing the pose
  (e.g. wrong payload), not a running drop-out; it stops after
  --max-rejects of those in a row.
* Stops after --max-reenables, at the end of --duration of torque-on time,
  or on Ctrl-C. Always back in position mode before it exits.
Stand by the arm with the E-STOP: a drop-out can sag the arm.

Usage:
    python3 api_hold_test.py --stream none --duration 600
    python3 api_hold_test.py --stream zero --duration 600
        [--payload 0.56 0 0 -0.159] [--safety-factor 1.0] [--label L]
        [--log dropouts.csv] [--inactivity-type keep|0|1] [--yes]
"""

from __future__ import annotations

import argparse
import csv
from collections import deque
import os
import sys
import time
from dataclasses import dataclass, field
from typing import Callable, Optional

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from gen2_torque_control.controller import kinova_velocity_to_deg_s  # noqa: E402
from gen2_torque_control.firmware_diag import FirmwareMonitor  # noqa: E402
from gen2_torque_control.kinova_sdk import KinovaSdkError  # noqa: E402
from gen2_torque_control.torque_switch import (  # noqa: E402
    TORQUE_MODE, TorqueSetup, configure, switch_and_confirm,
)

N_JOINTS = 7
STREAMS = ("none", "zero")
# The bridge launch's default payload: [mass_kg, com_x, com_y, com_z].
DEFAULT_PAYLOAD = [0.56, 0.0, 0.0, -0.159]
TICK_SEC = {"zero": 0.01, "none": 0.05}   # loop period per stream
MODE_POLL_SEC = 0.1                       # bridge: mode_check_every 10 ticks at 100 Hz
TEMPS_POLL_SEC = 1.0                      # bridge: diagnostics_every 100 ticks
CONFIRM_SEC = 2.0                         # bridge: torque_mode_confirm_sec
GRAVITY_POLL_SEC = 0.1                    # bridge: gravity_estimate_every 10 ticks
MISMATCH_SAMPLES = 5                      # bridge: ENABLE_MISMATCH_SAMPLES
# SDK reads the bridge makes that the plain hold doesn't (--extra):
#   gravity  -- GetAngularTorqueGravityEstimation every 0.1 s, in every mode
#   current  -- GetAngularCurrent every 1 s (with the diagnostics read)
#   mismatch -- 5 x (GetAngularForce + GetAngularTorqueGravityEstimation)
#               just before each switch to torque mode (the enable check)
EXTRAS = ("gravity", "current", "mismatch")
# Loop timing (--timing): "fixed" keeps a true 100 Hz schedule like the
# bridge's control loop; "after-work" sleeps a full tick after each pass, so
# the real rate is lower by the SDK calls' time (how every run before
# 2026-12-08 worked).
TIMINGS = ("fixed", "after-work")
MAX_SDK_ERRORS_IN_A_ROW = 5               # bridge: sdk_error_disconnect_count
# --read-every: at most every 10th pass (10 Hz at 100 Hz), so the speed and
# stray checks still run often.
MAX_READ_EVERY = 10


@dataclass
class LoopStats:
    """Achieved loop rate while in torque mode."""
    ticks: int = 0
    seconds: float = 0.0
    max_period_sec: float = 0.0
    late: int = 0              # passes that started more than half a tick late

    def add(self, period: float, tick: float) -> None:
        self.ticks += 1
        self.seconds += period
        self.max_period_sec = max(self.max_period_sec, period)
        if period > 1.5 * tick:
            self.late += 1

    def hz(self) -> Optional[float]:
        return round(self.ticks / self.seconds, 1) if self.seconds > 0 else None

    def as_dict(self) -> dict:
        return {"loop_hz": self.hz(), "max_period_ms": round(self.max_period_sec * 1e3, 1),
                "late_ticks": self.late}


HISTORY_SEC = 3.0                         # joint samples kept for lead_up_summary
LOOKBACK_SEC = (2.0, 1.0, 0.5)


def _signed_diff(a: float, b: float) -> float:
    return (a - b + 180.0) % 360.0 - 180.0


def lead_up_summary(samples, t_drop: float) -> dict:
    """What the arm did before a drop, from (t, pos_deg, vel_deg_s, torque_nm
    or None) samples: the pose at each LOOKBACK_SEC before the drop and at it,
    each joint's drift over the window, the fastest each joint moved, and the
    torque sensors at the start and end of the window."""
    if not samples:
        return {}
    last = samples[-1]
    start = samples[0]
    out = {"window_sec": round(t_drop - start[0], 2)}
    for back in LOOKBACK_SEC:
        at = min(samples, key=lambda s: abs(s[0] - (t_drop - back)))
        out[f"pose_{back:g}s_before"] = [round(p, 1) for p in at[1]]
    out["pose_at_drop"] = [round(p, 1) for p in last[1]]
    out["drift_deg"] = [round(_signed_diff(b, a), 1) for a, b in zip(start[1], last[1])]
    out["max_speed_deg_s"] = [round(max(abs(s[2][j]) for s in samples), 1)
                              for j in range(len(last[2]))]
    if start[3] is not None and last[3] is not None:
        out["torque_start_nm"] = [round(t, 2) for t in start[3]]
        out["torque_at_drop_nm"] = [round(t, 2) for t in last[3]]
    return out


DROP = "firmware"       # left torque mode while running
REJECT = "rejected"     # left torque mode within reject_sec of enabling
NO_SWITCH = "no_switch"  # never reached torque mode after the switch


def angle_diff(a: float, b: float) -> float:
    return abs((a - b + 180.0) % 360.0 - 180.0)


@dataclass
class Event:
    kind: str                 # DROP, REJECT or NO_SWITCH
    t_enabled_sec: float      # torque-on time since this enable
    at: float                 # clock time
    pose_deg: list
    temps_c: Optional[list] = None
    firmware: list = field(default_factory=list)   # FirmwareMonitor.snapshot lines
    lead_up: dict = field(default_factory=dict)     # lead_up_summary: the seconds before


@dataclass
class HoldMonitor:
    """Decision logic, free of the SDK: feed it joints, mode reads and the
    clock; tick() says what to do next ('enable', 'disable', 'stop' or None)."""
    duration_sec: float
    max_reenables: int = 20
    settle_sec: float = 2.0
    still_deg_s: float = 0.5
    pose_tol_deg: float = 2.0
    max_vel_deg_s: float = 20.0
    stray_deg: float = 15.0
    reject_sec: float = 1.0
    max_rejects: int = 3

    state: str = "ready"     # ready, enabled, settling, stopping, done
    start_pose: Optional[list] = None
    pose: Optional[list] = None
    vel: Optional[list] = None
    still_since: Optional[float] = None
    enabled_since: Optional[float] = None
    settling_since: Optional[float] = None
    torque_on_sec: float = 0.0
    enables: int = 0
    rejects_in_a_row: int = 0
    events: list = field(default_factory=list)
    sdk_errors: list = field(default_factory=list)  # run_hold: every KinovaSdkError
    stop_reason: str = ""
    temps_first: Optional[list] = None
    temps_last: Optional[list] = None

    # -- inputs ---------------------------------------------------------------
    def on_joints(self, pos_deg, vel_deg_s, now):
        self.pose, self.vel = list(pos_deg), list(vel_deg_s)
        if self.start_pose is None:
            self.start_pose = list(pos_deg)
        if max(abs(v) for v in vel_deg_s) < self.still_deg_s:
            if self.still_since is None:
                self.still_since = now
        else:
            self.still_since = None

    def on_temps(self, temps_c):
        temps = [round(t, 1) for t in temps_c]
        if self.temps_first is None:
            self.temps_first = temps
        self.temps_last = temps

    def on_enable_result(self, ok: bool, now) -> Optional[Event]:
        """After an 'enable': did the switch reach torque mode?"""
        self.enables += 1
        if ok:
            self.state = "enabled"
            self.enabled_since = now
            return None
        return self._end_stretch(NO_SWITCH, 0.0, now)

    def on_mode(self, mode: int, now) -> Optional[Event]:
        """A GetTrajectoryTorqueMode read. Returns the Event if the arm just
        left torque mode on its own (the caller then snapshots the firmware
        and switches to position mode)."""
        if self.state != "enabled" or mode == TORQUE_MODE:
            return None
        dt = now - self.enabled_since
        self.torque_on_sec += dt
        self.enabled_since = None
        return self._end_stretch(DROP if dt >= self.reject_sec else REJECT, dt, now)

    def _end_stretch(self, kind, dt, now) -> Event:
        ev = Event(kind, round(dt, 2), now, [round(p, 1) for p in (self.pose or [])],
                   self.temps_last)
        self.events.append(ev)
        self.rejects_in_a_row = 0 if kind == DROP else self.rejects_in_a_row + 1
        self.state = "settling"
        self.settling_since = now
        return ev

    def on_disabled(self):
        """Our own switch back to position mode (after 'disable') is done."""
        self.state = "done"

    # -- decisions ------------------------------------------------------------
    def _stray(self) -> float:
        if self.pose is None or self.start_pose is None:
            return 0.0
        return max(angle_diff(a, b) for a, b in zip(self.pose, self.start_pose))

    def _moved(self) -> str:
        """Which joints moved since the start, largest first, signed."""
        if self.pose is None or self.start_pose is None:
            return ""
        d = [(j, (b - a + 180.0) % 360.0 - 180.0)
             for j, (a, b) in enumerate(zip(self.start_pose, self.pose))]
        d = sorted((x for x in d if abs(x[1]) >= 0.5), key=lambda x: -abs(x[1]))
        return "; ".join(f"joint {j + 1} {v:+.1f}" for j, v in d) or "no joint over 0.5"

    def _fastest(self) -> str:
        if not self.vel:
            return ""
        j = max(range(len(self.vel)), key=lambda i: abs(self.vel[i]))
        return f"joint {j + 1} at {self.vel[j]:+.1f} deg/s"

    def _stop(self, why, now=None):
        self.stop_reason = why
        if self.state == "enabled":
            # Count the stretch that's ending -- our own disable isn't a drop.
            if self.enabled_since is not None and now is not None:
                self.torque_on_sec += now - self.enabled_since
            self.enabled_since = None
            self.state = "stopping"
            return "disable"
        self.state = "done"
        return "stop"

    def torque_on(self, now) -> float:
        extra = now - self.enabled_since if self.state == "enabled" else 0.0
        return self.torque_on_sec + extra

    def tick(self, now) -> Optional[str]:
        if self.state == "ready":
            if self.pose is None:
                return None
            if max(abs(v) for v in self.vel) >= self.still_deg_s:
                return None          # wait until the arm is still
            return "enable"
        if self.state == "enabled":
            if self.vel and max(abs(v) for v in self.vel) > self.max_vel_deg_s:
                return self._stop(f"a joint moved faster than {self.max_vel_deg_s} deg/s "
                                  f"({self._fastest()})", now)
            if self._stray() > self.stray_deg:
                return self._stop(f"the arm strayed {self._stray():.1f} deg from the start pose "
                                  f"({self._moved()})",
                                  now)
            if self.torque_on(now) >= self.duration_sec:
                return self._stop(f"{self.duration_sec:.0f} s of torque-on time reached", now)
            return None
        if self.state == "settling":
            if self.rejects_in_a_row >= self.max_rejects:
                return self._stop(
                    f"{self.rejects_in_a_row} enables in a row refused or dropped within "
                    f"{self.reject_sec} s -- the firmware is rejecting this setup (check the "
                    "payload; with --stream none, also --inactivity-type)")
            if self.enables > self.max_reenables:
                return self._stop(f"{self.max_reenables} re-enables reached")
            if self._stray() > self.pose_tol_deg:
                return self._stop(f"after a drop the arm is {self._stray():.1f} deg from the "
                                  f"start pose ({self._moved()}) -- not re-enabling")
            if (self.still_since is not None
                    and now - max(self.still_since, self.settling_since) >= self.settle_sec):
                return "enable"
            return None
        return None

    def summary(self) -> dict:
        drops = [e for e in self.events if e.kind == DROP]
        minutes = self.torque_on_sec / 60.0
        return {
            "torque_on_sec": round(self.torque_on_sec, 1),
            "drops": len(drops),
            "rejected": sum(e.kind == REJECT for e in self.events),
            "no_switch": sum(e.kind == NO_SWITCH for e in self.events),
            "drops_per_min": round(len(drops) / minutes, 2) if minutes > 0 else None,
            "mean_sec_to_drop": (round(sum(e.t_enabled_sec for e in drops) / len(drops), 1)
                                 if drops else None),
            "stop_reason": self.stop_reason,
            "sdk_errors": len(self.sdk_errors),
            "start_pose_deg": ([round(p, 1) for p in self.start_pose]
                               if self.start_pose else None),
            "temps_start_c": self.temps_first,
            "temps_end_c": self.temps_last,
        }


# ── SDK side ──────────────────────────────────────────────────────────────────

def switch_quiet(sdk, confirm_sec: float, poll_sec: float = MODE_POLL_SEC,
                 sleep: Callable[[float], None] = time.sleep,
                 clock: Callable[[], float] = time.perf_counter) -> bool:
    """The Torque Console's switch: SwitchTrajectoryTorque(TORQUE), no torque
    commands, then wait up to confirm_sec for the mode to read 1."""
    sdk.switch_trajectory_torque(True)
    start = clock()
    while True:
        if sdk.get_trajectory_torque_mode() == TORQUE_MODE:
            return True
        if clock() - start > confirm_sec:
            return False
        sleep(poll_sec)


def read_joints(sdk):
    pos = sdk.get_angular_position()[:N_JOINTS]
    vel = [kinova_velocity_to_deg_s(v) for v in sdk.get_angular_velocity()[:N_JOINTS]]
    return pos, vel


def run_hold(sdk, mon: HoldMonitor, stream: str,
             sleep: Callable[[float], None] = time.sleep,
             clock: Callable[[], float] = time.perf_counter,
             say: Callable[[str], None] = print,
             report_every_sec: float = 30.0,
             extras: frozenset = frozenset(),
             timing: str = "fixed",
             rate_hz: Optional[float] = None,
             read_every: int = 1) -> LoopStats:
    """The hold loop. The caller has connected, configured and checked the
    arm; this always leaves it in position mode. Returns the loop rate
    achieved while in torque mode."""
    if stream not in STREAMS:
        raise ValueError(f"stream must be one of {STREAMS}")
    unknown = set(extras) - set(EXTRAS)
    if unknown:
        raise ValueError(f"unknown extras {sorted(unknown)}; choose from {EXTRAS}")
    if timing not in TIMINGS:
        raise ValueError(f"timing must be one of {TIMINGS}")
    stats = LoopStats()
    zeros = [0.0] * N_JOINTS
    fw = FirmwareMonitor()
    for line in fw.baseline(sdk):
        say(f"  {line}")
    say(f"  status at start {fw.status}")
    history: deque = deque()
    tick = 1.0 / rate_hz if rate_hz else TICK_SEC[stream]
    if not 1 <= read_every <= MAX_READ_EVERY:
        raise ValueError(f"read_every must be 1..{MAX_READ_EVERY}")
    loop_i = 0
    sdk_errors_in_a_row = 0
    pos = vel = None
    next_mode = next_temps = next_report = next_grav = next_tick = clock()
    last_start = None
    try:
        while mon.state != "done":
            now = clock()
            if mon.state == "enabled" and last_start is not None:
                stats.add(now - last_start, tick)
            last_start = now if mon.state == "enabled" else None
            try:
                # Joint reads on every pass, or only every read_every-th pass
                # while in torque mode (out of it, always: settling needs them).
                do_read = mon.state != "enabled" or loop_i % read_every == 0
                loop_i += 1
                eff = None
                if stream == "zero" and mon.state == "enabled":
                    sdk.send_angular_torque_command(zeros)
                    if do_read:
                        eff = sdk.get_angular_force()[:N_JOINTS]   # the bridge reads it every tick
                if do_read or pos is None:
                    pos, vel = read_joints(sdk)
                    mon.on_joints(pos, vel, now)
                    if mon.state == "enabled":
                        history.append((now, pos, vel, eff))
                        while history and now - history[0][0] > HISTORY_SEC:
                            history.popleft()
                if "gravity" in extras and now >= next_grav:
                    # A fixed 10 Hz schedule, like the bridge's tick count (no slip).
                    next_grav = max(next_grav + GRAVITY_POLL_SEC, now)
                    sdk.get_angular_torque_gravity_estimation()
                if now >= next_temps:
                    next_temps = now + TEMPS_POLL_SEC
                    mon.on_temps(sdk.get_sensors_info()["actuator_temp_c"])
                    if "current" in extras:
                        sdk.get_angular_current()
                if mon.state == "enabled" and now >= next_mode:
                    next_mode = now + MODE_POLL_SEC
                    ev = mon.on_mode(sdk.get_trajectory_torque_mode(), now)
                    if ev is not None:
                        # Before switching, so the status flags still show the drop.
                        ev.firmware = [line.split("; every entry is compared")[0]
                                       for line in fw.snapshot(sdk)]
                        sdk.switch_trajectory_torque(False)
                        say(f"  {ev.kind.upper()} after {ev.t_enabled_sec:.2f} s "
                            f"(torque-on total {mon.torque_on_sec:.1f} s, "
                            f"{sum(e.kind == DROP for e in mon.events)} drop(s)); "
                            f"pose {ev.pose_deg}; temps {ev.temps_c}")
                        for line in ev.firmware:
                            say(f"    {line}")
                        ev.lead_up = lead_up_summary(list(history), now)
                        for k, v in ev.lead_up.items():
                            say(f"    {k}: {v}")
                action = mon.tick(now)
                if action == "enable":
                    if "mismatch" in extras:
                        for _ in range(MISMATCH_SAMPLES):
                            sdk.get_angular_force()
                            sdk.get_angular_torque_gravity_estimation()
                    ok = (switch_and_confirm(sdk, N_JOINTS, CONFIRM_SEC, sleep=sleep,
                                             clock=clock).ok
                          if stream == "zero" else
                          switch_quiet(sdk, CONFIRM_SEC, sleep=sleep, clock=clock))
                    ev = mon.on_enable_result(ok, clock())
                    if ev is not None:
                        sdk.switch_trajectory_torque(False)
                        say("  torque mode NOT reached after the switch")
                    else:
                        history.clear()
                        say(f"  torque mode ON (enable {mon.enables})")
                    next_mode = clock() + MODE_POLL_SEC
                    next_report = clock() + report_every_sec
                elif action == "disable":
                    sdk.switch_trajectory_torque(False)
                    mon.on_disabled()
                    say(f"  STOPPED: {mon.stop_reason}")
                    for k, v in lead_up_summary(list(history), now).items():
                        say(f"    {k}: {v}")
                elif action == "stop":
                    break
                sdk_errors_in_a_row = 0
            except KinovaSdkError as exc:
                # Like the bridge: tolerate a few in a row (it disconnects at
                # sdk_error_disconnect_count = 5), but log every one -- Kinova
                # asked about the API's return values.
                sdk_errors_in_a_row += 1
                mon.sdk_errors.append({"t_torque_on_sec": round(mon.torque_on(now), 2),
                                       "state": mon.state, "error": str(exc)})
                say(f"  SDK ERROR ({sdk_errors_in_a_row} in a row, {len(mon.sdk_errors)} "
                    f"total) at {mon.torque_on(now):.2f} s torque-on: {exc}")
                if sdk_errors_in_a_row >= MAX_SDK_ERRORS_IN_A_ROW:
                    mon._stop(f"{sdk_errors_in_a_row} SDK errors in a row, last: {exc}", now)
                    break
            if mon.state == "enabled" and now >= next_report:
                next_report = now + report_every_sec
                say(f"  ... {mon.torque_on(now):.0f} s torque-on, "
                    f"{sum(e.kind == DROP for e in mon.events)} drop(s), "
                    f"loop {stats.hz()} Hz")
            if timing == "fixed":
                next_tick += tick
                delay = next_tick - clock()
                if delay > 0:
                    sleep(delay)
                else:
                    next_tick = clock()       # behind: don't burst to catch up
            else:
                sleep(tick)
    except KeyboardInterrupt:
        say("\nInterrupted.")
        mon._stop("interrupted", clock())
    finally:
        sdk.switch_trajectory_torque(False)
    return stats


# Programs that open the arm's USB themselves. The SDK allows one session at
# a time; a second one gets errors such as 1015 (ERROR_NO_DEVICE_FOUND).
OTHER_ARM_USERS = ("gen2_torque_node", "DevelopmentCenter", "TorqueConsole",
                   "api_hold_test.py", "torque_switch_probe.py", "joint_sweep.py")


def other_arm_users(proc_dir: str = "/proc", me: Optional[int] = None) -> list:
    """(pid, name) of running programs that would share the arm's USB."""
    me = os.getpid() if me is None else me
    found = []
    try:
        pids = [d for d in os.listdir(proc_dir) if d.isdigit()]
    except OSError:
        return found
    for pid in pids:
        if int(pid) == me:
            continue
        try:
            with open(os.path.join(proc_dir, pid, "cmdline"), "rb") as f:
                cmd = f.read().replace(b"\0", b" ").decode(errors="replace")
        except OSError:
            continue
        for name in OTHER_ARM_USERS:
            if name in cmd:
                found.append((int(pid), name))
                break
    return found


def write_log(path: str, label: str, mon: HoldMonitor, extra: dict) -> None:
    new = not os.path.exists(path)
    with open(path, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["time", "label", "event", "t_enabled_sec", "reason", "detail"])
        stamp = time.strftime("%Y-%m-%d %H:%M:%S")
        for e in mon.events:
            w.writerow([stamp, label, "drop", e.t_enabled_sec, e.kind,
                        {"pose_deg": e.pose_deg, "temps_c": e.temps_c,
                         "firmware": e.firmware, "lead_up": e.lead_up}])
        for e in mon.sdk_errors:
            w.writerow([stamp, label, "sdk_error", e["t_torque_on_sec"], e["state"], e["error"]])
        w.writerow([stamp, label, "summary", mon.summary()["torque_on_sec"], "",
                    {**mon.summary(), **extra}])


def main() -> None:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--stream", choices=STREAMS, required=True,
                    help="none: no torque commands (like the Torque Console); "
                         "zero: zero torques at 100 Hz (like the bridge)")
    ap.add_argument("--extra", default="",
                    help="comma-separated bridge reads to add: " + ", ".join(EXTRAS)
                         + ", or all (see EXTRAS in the source)")
    ap.add_argument("--rate-hz", type=float, default=0.0,
                    help="loop rate; 0 (default): 100 Hz for zero, 20 Hz for none")
    ap.add_argument("--read-every", type=int, default=1,
                    help=f"in torque mode, read force/position/velocity only every Nth "
                         f"pass (1..{MAX_READ_EVERY}); commands still go every pass")
    ap.add_argument("--timing", choices=TIMINGS, default="fixed",
                    help="fixed (default): a true 100 Hz loop like the bridge's; "
                         "after-work: sleep a full tick after each pass, as runs before "
                         "2026-12-08 did")
    ap.add_argument("--duration", type=float, default=600.0,
                    help="torque-on time to accumulate, s (default 600)")
    ap.add_argument("--label", default="", help="default: api_<stream>")
    ap.add_argument("--log", default=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                  "..", "dropouts.csv"))
    ap.add_argument("--payload", type=float, nargs=4, default=DEFAULT_PAYLOAD,
                    metavar=("KG", "X", "Y", "Z"))
    ap.add_argument("--safety-factor", type=float, default=1.0)
    ap.add_argument("--inactivity-type", choices=("keep", "0", "1"), default="keep",
                    help="SetTorqueInactivityType before switching (0: back to position "
                         "mode when commands stop; 1: zero torque). keep: don't call it, "
                         "as the Torque Console and the bridge don't")
    ap.add_argument("--robot-protection", type=int, default=-1,
                    help="SetTorqueRobotProtection level; -1 (default): don't call it")
    ap.add_argument("--max-reenables", type=int, default=20)
    ap.add_argument("--settle-sec", type=float, default=2.0)
    ap.add_argument("--still-deg-s", type=float, default=0.5)
    ap.add_argument("--pose-tol-deg", type=float, default=2.0)
    ap.add_argument("--max-vel-deg-s", type=float, default=20.0)
    ap.add_argument("--stray-deg", type=float, default=15.0)
    ap.add_argument("--reject-sec", type=float, default=1.0)
    ap.add_argument("--max-rejects", type=int, default=3)
    ap.add_argument("--yes", action="store_true", help="don't wait for Enter before enabling")
    ap.add_argument("--lib-dir", default="")
    args = ap.parse_args()
    extras = frozenset(EXTRAS if args.extra.strip() == "all" else
                       (x.strip() for x in args.extra.split(",") if x.strip()))
    if extras - set(EXTRAS):
        sys.exit(f"--extra: unknown {sorted(extras - set(EXTRAS))}; choose from {EXTRAS}")
    label = args.label or "_".join(["api", args.stream, *sorted(extras),
                                    *(["afterwork"] if args.timing == "after-work" else []),
                                    *([f"{args.rate_hz:g}hz"] if args.rate_hz else []),
                                    *([f"read{args.read_every}"] if args.read_every > 1
                                      else [])])

    others = other_arm_users()
    if others:
        sys.exit("Something else is using the arm: "
                 + ", ".join(f"{n} (pid {p})" for p, n in others)
                 + ". Stop it first -- this test talks to the arm directly, and two "
                 "programs on one USB session give SDK errors (e.g. 1015).")
    from gen2_torque_control.kinova_sdk import (
        ROBOT_TYPE_NAMES, KinovaSdk, reexec_with_ld_library_path, resolve_lib_dir,
    )
    lib_dir = resolve_lib_dir(args.lib_dir)
    reexec_with_ld_library_path(lib_dir)
    sdk = KinovaSdk(lib_dir)
    # Same connect sequence as the bridge (controller._connect).
    sdk.get_api_version()
    sdk.init_api()
    stats = None
    mon = HoldMonitor(args.duration, args.max_reenables, args.settle_sec, args.still_deg_s,
                      args.pose_tol_deg, args.max_vel_deg_s, args.stray_deg,
                      args.reject_sec, args.max_rejects)
    try:
        devices = sdk.get_devices()
        if not devices:
            sys.exit("No Kinova arm found on USB (is gen2_torque_node or the Development "
                     "Center still running?).")
        sdk.set_active_device(devices[0])
        sdk.get_general_informations()
        print(f"Arm {devices[0].serial}, model {sdk.get_client_model()!r}, robot type "
              f"{ROBOT_TYPE_NAMES.get(sdk.get_quick_status().RobotType, '?')}")
        sdk.start_control_api()
        sdk.stop_control_api()
        sdk.start_control_api()
        if sdk.get_trajectory_torque_mode() == TORQUE_MODE:
            sys.exit("The arm is already in torque mode -- something else is controlling it.")

        pos, _ = read_joints(sdk)
        setup = TorqueSetup(
            args.safety_factor, args.payload,
            inactivity_type=None if args.inactivity_type == "keep" else int(args.inactivity_type),
            robot_protection=None if args.robot_protection < 0 else args.robot_protection)
        print(f"[{label}] stream {args.stream}; start pose (deg) {[round(p, 1) for p in pos]}; "
              f"payload {args.payload}; safety factor {args.safety_factor}; "
              f"inactivity type {args.inactivity_type}; extra reads "
              f"{sorted(extras) or 'none'}; timing {args.timing}; "
              f"rate {args.rate_hz or 'default'} Hz; reads every {args.read_every} pass(es); "
              f"window {args.duration:.0f} s torque-on.")
        if not args.yes:
            input("Hand near the arm, E-STOP ready? Press Enter to start (Ctrl-C stops "
                  "at any time)... ")
        configure(sdk, setup)
        stats = run_hold(sdk, mon, args.stream, extras=extras, timing=args.timing,
                         rate_hz=args.rate_hz or None, read_every=args.read_every)
    finally:
        try:
            sdk.switch_trajectory_torque(False)
        finally:
            sdk.close_api()

    s = mon.summary()
    loop = stats.as_dict() if stats else {}
    print(f"\n[{label}] {s['torque_on_sec']} s torque-on: {s['drops']} drop(s) "
          f"({s['drops_per_min']}/min, mean {s['mean_sec_to_drop']} s to drop), "
          f"{s['rejected']} refused at enable, {s['sdk_errors']} SDK error(s). "
          f"Stopped: {s['stop_reason']}.")
    print(f"  actuator temps (C) at start {s['temps_start_c']}, at end {s['temps_end_c']}")
    print(f"  loop in torque mode: {loop.get('loop_hz')} Hz, longest gap "
          f"{loop.get('max_period_ms')} ms, {loop.get('late_ticks')} late tick(s)")
    if args.log:
        write_log(args.log, label, mon,
                  {"stream": args.stream, "extras": sorted(extras), "payload": args.payload,
                   "safety_factor": args.safety_factor,
                   "inactivity_type": args.inactivity_type, "timing": args.timing,
                   "rate_hz": args.rate_hz or None, "read_every": args.read_every,
                   **loop})
        print(f"Appended to {os.path.abspath(args.log)}.")


if __name__ == "__main__":
    main()
