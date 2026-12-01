#!/usr/bin/env python3
"""
Count how often the firmware drops torque mode, over a fixed window of
torque-on time, re-enabling after each drop-out.

The drop-outs on arm -0 come at random-looking times (4-80 s at the same
pose, with the same settings), so one hold per setting says little; a rate
over a fixed window does. Run it once per setting you want to compare (e.g.
launch the bridge with torque_robot_protection:=0/1/2, or different
correction scales) and compare the summaries.

Launch the bridge with auto_reenable_per_min:=0 -- it refuses to run
otherwise, since the bridge's own re-enables would fight this test's.

It is its own command source: it publishes zero torques on
/gen2/joint_torque_command at 100 Hz (don't run another publisher, or
springcontroller), enables torque mode, and watches. The reason for each
drop is read from the bridge's log on /rosout: the firmware leaving torque
mode, the bridge's command watchdog, or a disable from elsewhere.

Safety:
* Only re-enables after a drop if the arm has been still (every joint under
  --still-deg-s) for --settle-sec and is within --pose-tol-deg of where the
  test started. Otherwise it stops.
* While enabled, if any joint moves faster than --max-vel-deg-s or strays
  more than --stray-deg from the start pose, it disables and stops.
* Stops after --max-reenables re-enables, at the end of --duration of
  torque-on time, or on Ctrl-C -- always disabling torque mode first.
Stand by the arm: torque mode at a pose that doesn't balance will drift.

Usage:
    python3 dropout_test.py --label prot0 [--duration 120] [--log dropouts.csv]
        [--max-reenables 20] [--settle-sec 2] [--pose-tol-deg 2]
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
import time
from dataclasses import dataclass, field
from typing import Optional

N_JOINTS = 7
CMD_TOPIC = "/gen2/joint_torque_command"
JS_TOPIC = "/gen2/joint_states_lowlevel"
STATUS_TOPIC = "/gen2_torque_control/status"
DIAG_TOPIC = "/gen2_torque_control/diagnostics"
ENABLE_SRV = "/gen2_torque_control/enable"
PRIME_SEC = 0.5           # zeros streaming before the first enable (the bridge requires it)
ENABLE_TIMEOUT_SEC = 3.0

FIRMWARE = "firmware"     # "The arm left torque mode on its own"
WATCHDOG = "watchdog"     # "No torque command received"
OTHER = "other"           # disabled by someone else, or an unlogged reason


def classify(log_text: str) -> Optional[str]:
    if "left torque mode on its own" in log_text:
        return FIRMWARE
    if "No torque command received" in log_text:
        return WATCHDOG
    return None


def angle_diff(a: float, b: float) -> float:
    return abs((a - b + 180.0) % 360.0 - 180.0)


@dataclass
class Drop:
    t_enabled_sec: float      # torque-on time since this enable
    reason: Optional[str]     # None until the bridge's log line arrives
    pose_deg: list
    at: float = 0.0           # wall time of the drop
    temps_c: Optional[list] = None   # actuator temperatures at the last reading


# The reason arrives on /rosout, the status change on its own topic: either
# can come first. Wait this long for the reason before calling it OTHER.
REASON_WAIT_SEC = 1.0


@dataclass
class Monitor:
    """Decision logic, free of ROS: feed it status/pose/log events and the
    clock; it says what to do next ('enable', 'disable', 'stop' or None)."""
    duration_sec: float
    max_reenables: int = 20
    settle_sec: float = 2.0
    still_deg_s: float = 0.5
    pose_tol_deg: float = 2.0
    max_vel_deg_s: float = 20.0
    stray_deg: float = 15.0

    state: str = "priming"          # priming, enabling, enabled, settling, stopping, done
    start_pose: Optional[list] = None
    pose: Optional[list] = None
    vel: Optional[list] = None
    enabled_since: Optional[float] = None
    torque_on_sec: float = 0.0
    still_since: Optional[float] = None
    pending_reason: Optional[str] = None
    reenables: int = 0
    drops: list = field(default_factory=list)
    stop_reason: str = ""
    t0: Optional[float] = None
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

    def on_diag(self, temps_c):
        temps = [round(t, 1) for t in temps_c]
        if self.temps_first is None:
            self.temps_first = temps
        self.temps_last = temps

    def on_log(self, text):
        reason = classify(text)
        if not reason:
            return
        if self.drops and self.drops[-1].reason is None:
            self.drops[-1].reason = reason
        else:
            self.pending_reason = reason

    def on_status(self, enabled: bool, now):
        if self.state == "enabling" and enabled:
            self.state = "enabled"
            self.enabled_since = now
            self.pending_reason = None      # anything logged before this enable is stale
        elif self.state == "enabled" and not enabled:
            dt = now - self.enabled_since
            self.torque_on_sec += dt
            self.drops.append(Drop(round(dt, 2), self.pending_reason,
                                   [round(p, 1) for p in (self.pose or [])], now,
                                   self.temps_last))
            self.pending_reason = None
            self.enabled_since = None
            self.state = "settling"
        elif self.state == "stopping" and not enabled:
            self.state = "done"

    # -- decisions ------------------------------------------------------------
    def _stray(self) -> float:
        if self.pose is None or self.start_pose is None:
            return 0.0
        return max(angle_diff(a, b) for a, b in zip(self.pose, self.start_pose))

    def _stop(self, why, enabled, now=None):
        self.stop_reason = why
        if enabled and self.enabled_since is not None and now is not None:
            # Count the stretch that's ending -- our own disable isn't a drop.
            self.torque_on_sec += now - self.enabled_since
            self.enabled_since = None
        self.state = "stopping" if enabled else "done"
        return "disable" if enabled else "stop"

    def tick(self, now) -> Optional[str]:
        if self.t0 is None:
            self.t0 = now
        if self.state == "priming":
            if self.pose is not None and now - self.t0 >= PRIME_SEC:
                self.state = "enabling"
                return "enable"
            return None
        if self.state == "enabled":
            on = self.torque_on_sec + (now - self.enabled_since)
            if self.vel and max(abs(v) for v in self.vel) > self.max_vel_deg_s:
                return self._stop(f"a joint moved faster than {self.max_vel_deg_s} deg/s", True,
                                  now)
            if self._stray() > self.stray_deg:
                return self._stop(f"the arm strayed {self._stray():.1f} deg from the start pose",
                                  True, now)
            if on >= self.duration_sec:
                return self._stop(f"{self.duration_sec:.0f} s of torque-on time reached", True,
                                  now)
            return None
        if self.state == "settling":
            last = self.drops[-1]
            if last.reason is None:
                if now - last.at < REASON_WAIT_SEC:
                    return None
                last.reason = OTHER
            if last.reason == OTHER:
                return self._stop("torque mode was disabled by something else", False)
            if self.reenables >= self.max_reenables:
                return self._stop(f"{self.max_reenables} re-enables reached", False)
            if self._stray() > self.pose_tol_deg:
                return self._stop(f"after a drop the arm is {self._stray():.1f} deg from the "
                                  "start pose -- not re-enabling", False)
            # Still for settle_sec, counted from the drop at the earliest.
            if (self.still_since is not None
                    and now - max(self.still_since, last.at) >= self.settle_sec):
                self.reenables += 1
                self.state = "enabling"
                return "enable"
            return None
        return None

    def summary(self) -> dict:
        fw = [d for d in self.drops if d.reason == FIRMWARE]
        minutes = self.torque_on_sec / 60.0
        return {
            "torque_on_sec": round(self.torque_on_sec, 1),
            "drops": len(self.drops),
            "firmware_drops": len(fw),
            "watchdog_drops": sum(d.reason == WATCHDOG for d in self.drops),
            "firmware_drops_per_min": round(len(fw) / minutes, 2) if minutes > 0 else None,
            "mean_sec_to_firmware_drop": (round(sum(d.t_enabled_sec for d in fw) / len(fw), 1)
                                          if fw else None),
            "stop_reason": self.stop_reason,
            "temps_start_c": self.temps_first,
            "temps_end_c": self.temps_last,
        }


# ── ROS side ──────────────────────────────────────────────────────────────────

def bridge_auto_reenable(node) -> int:
    """The bridge's auto_reenable_per_min, or 0 if it doesn't have one (older
    bridge) or doesn't answer."""
    import rclpy
    from rcl_interfaces.srv import GetParameters
    cli = node.create_client(GetParameters, "/gen2_torque_node/get_parameters")
    if not cli.wait_for_service(timeout_sec=2.0):
        return 0
    fut = cli.call_async(GetParameters.Request(names=["auto_reenable_per_min"]))
    rclpy.spin_until_future_complete(node, fut, timeout_sec=2.0)
    if not fut.done() or fut.result() is None or not fut.result().values:
        return 0
    return int(fut.result().values[0].integer_value)


def run(args) -> None:
    import rclpy
    from rcl_interfaces.msg import Log
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray, String
    from std_srvs.srv import SetBool

    mon = Monitor(args.duration, args.max_reenables, args.settle_sec, args.still_deg_s,
                  args.pose_tol_deg, args.max_vel_deg_s, args.stray_deg)
    rclpy.init()
    node = Node("dropout_test")
    pub = node.create_publisher(Float64MultiArray, CMD_TOPIC, 10)
    zeros = Float64MultiArray(data=[0.0] * N_JOINTS)
    node.create_timer(0.01, lambda: pub.publish(zeros))
    status = {"enabled": None}

    def on_js(msg):
        mon.on_joints([math.degrees(p) for p in msg.position[:N_JOINTS]],
                      [math.degrees(v) for v in msg.velocity[:N_JOINTS]], time.time())

    def on_status(msg):
        status["enabled"] = msg.data == "ENABLED"

    def on_log(msg):
        if "gen2_torque" in msg.name:
            mon.on_log(msg.msg)

    def on_diag(msg):
        try:
            mon.on_diag(json.loads(msg.data)["actuator_temp_c"])
        except (ValueError, KeyError):
            pass

    node.create_subscription(JointState, JS_TOPIC, on_js, 50)
    node.create_subscription(String, STATUS_TOPIC, on_status, 10)
    node.create_subscription(Log, "/rosout", on_log, 100)
    node.create_subscription(String, DIAG_TOPIC, on_diag, 10)
    client = node.create_client(SetBool, ENABLE_SRV)

    def call(enable: bool) -> str:
        if not client.wait_for_service(timeout_sec=2.0):
            return "enable service not available"
        fut = client.call_async(SetBool.Request(data=enable))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=ENABLE_TIMEOUT_SEC)
        if not fut.done() or fut.result() is None:
            return "no reply"
        return ("" if fut.result().success else fut.result().message)

    try:
        deadline = time.time() + 5.0
        while time.time() < deadline and (status["enabled"] is None or mon.pose is None):
            rclpy.spin_once(node, timeout_sec=0.1)
        if status["enabled"] is None or mon.pose is None:
            sys.exit("No status / joint states from gen2_torque_node -- is the bridge running?")
        if status["enabled"]:
            sys.exit("Torque mode is already ENABLED -- something else is commanding the arm. "
                     "Disable it first.")
        auto = bridge_auto_reenable(node)
        if auto and not args.allow_auto_reenable:
            sys.exit(f"The bridge re-enables torque itself after drop-outs "
                     f"(auto_reenable_per_min={auto}), which would fight this test's own "
                     "re-enables. Relaunch it with auto_reenable_per_min:=0.")
        print(f"[{args.label}] start pose (deg): {[round(p, 1) for p in mon.pose]}; "
              f"window {args.duration:.0f} s of torque-on time.")
        last_report = 0
        printed = 0
        while mon.state != "done":
            rclpy.spin_once(node, timeout_sec=0.01)
            now = time.time()
            if status["enabled"] is not None:
                mon.on_status(status["enabled"], now)
            if mon.drops and mon.drops[-1].reason and len(mon.drops) > printed:
                printed = len(mon.drops)
                d = mon.drops[-1]
                print(f"  drop {printed}: {d.reason} after {d.t_enabled_sec:.2f} s "
                      f"(torque-on total {mon.torque_on_sec:.1f} s); actuator temps (C) "
                      f"{d.temps_c}")
            action = mon.tick(now)
            if action == "enable":
                err = call(True)
                if err:
                    mon._stop(f"enable refused: {err}", False)
                    break
                print(f"  enabled{' (re-enable %d)' % mon.reenables if mon.reenables else ''}")
            elif action == "disable":
                call(False)
            elif action == "stop":
                break
            if mon.state == "enabled" and now - last_report > 10:
                last_report = now
                on = mon.torque_on_sec + now - mon.enabled_since
                print(f"  ... {on:.0f} s torque-on, {len(mon.drops)} drop(s)")
    except KeyboardInterrupt:
        print("\nInterrupted.")
        mon.stop_reason = mon.stop_reason or "interrupted"
        if mon.state == "enabled":
            mon.torque_on_sec += time.time() - mon.enabled_since
    finally:
        if status["enabled"]:
            call(False)
            print("  torque mode disabled.")
        s = mon.summary()
        print(f"\n[{args.label}] {s['torque_on_sec']} s torque-on: {s['firmware_drops']} firmware "
              f"drop(s) ({s['firmware_drops_per_min']}/min, mean {s['mean_sec_to_firmware_drop']} "
              f"s to drop), {s['watchdog_drops']} watchdog. Stopped: {s['stop_reason']}.")
        print(f"  actuator temps (C) at start {s['temps_start_c']}, at end {s['temps_end_c']}")
        if args.log:
            new = not os.path.exists(args.log)
            with open(args.log, "a", newline="") as f:
                w = csv.writer(f)
                if new:
                    w.writerow(["time", "label", "event", "t_enabled_sec", "reason", "detail"])
                stamp = time.strftime("%Y-%m-%d %H:%M:%S")
                for d in mon.drops:
                    w.writerow([stamp, args.label, "drop", d.t_enabled_sec, d.reason,
                                {"pose_deg": d.pose_deg, "temps_c": d.temps_c}])
                w.writerow([stamp, args.label, "summary", s["torque_on_sec"], "",
                            dict(s)])
            print(f"Appended to {args.log}.")
        node.destroy_node()
        rclpy.try_shutdown()


def main() -> None:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--label", required=True,
                    help="what's being tested, e.g. prot0 or default_hold6")
    ap.add_argument("--duration", type=float, default=120.0,
                    help="torque-on time to accumulate, s")
    ap.add_argument("--log", default="dropouts.csv")
    ap.add_argument("--max-reenables", type=int, default=20)
    ap.add_argument("--allow-auto-reenable", action="store_true",
                    help="run even if the bridge re-enables torque itself after drop-outs")
    ap.add_argument("--settle-sec", type=float, default=2.0,
                    help="arm must be still this long before a re-enable")
    ap.add_argument("--still-deg-s", type=float, default=0.5)
    ap.add_argument("--pose-tol-deg", type=float, default=2.0,
                    help="re-enable only within this of the start pose")
    ap.add_argument("--max-vel-deg-s", type=float, default=20.0,
                    help="disable and stop if any joint moves faster while enabled")
    ap.add_argument("--stray-deg", type=float, default=15.0,
                    help="disable and stop if the arm strays this far while enabled")
    run(ap.parse_args())


if __name__ == "__main__":
    main()
