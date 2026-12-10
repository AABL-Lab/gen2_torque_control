#!/usr/bin/env python3
"""
Standalone reproduction: a Kinova Gen2 (7-DOF, USB) leaves torque mode on its
own when zero torques are sent at a steady 100 Hz, but not at 50 Hz.

Uses only the Python standard library and Kinova's USB API libraries (the
command layer and comm layer .so files from the Gen2 SDK). No ROS.

What it does:
  1. Connects to the first arm on USB (InitAPI, GetDevices, SetActiveDevice,
     StartControlAPI).
  2. SetTorqueSafetyFactor and SetGravityPayload.
  3. Sends 10 zero-torque frames, then SwitchTrajectoryTorque(TORQUE), and
     waits for GetTrajectoryTorqueMode to report 1.
  4. Holds: every tick (fixed schedule at --rate-hz) SendAngularTorqueCommand
     with zeros, then GetAngularForce, GetAngularPosition and
     GetAngularVelocity; every 0.1 s GetTrajectoryTorqueMode.
  5. Stops at the first exit from torque mode, after --seconds, or on
     Ctrl-C, and always switches back to position mode.
Every call's return code is checked; any code other than NO_ERROR_KINOVA (1)
is counted per function and reported.

Safety: stand by the arm with the E-stop. It switches to position mode and
stops if any joint moves faster than --max-vel-deg-s or more than --max-stray-deg
from where it started. Start at a pose where the gravity compensation holds
the arm still, with the torque sensors zeroed and the payload correct.

Usage:
    python3 kinova_rate_repro.py --rate-hz 100 --seconds 300
    python3 kinova_rate_repro.py --rate-hz 50 --seconds 300
        [--payload KG X Y Z] [--safety-factor 1.0] [--lib-dir DIR]
"""

import argparse
import ctypes
import os
import sys
import time

NO_ERROR_KINOVA = 1
N_JOINTS = 7
COMMAND_SIZE = 70
MAX_KINOVA_DEVICE = 20
SERIAL_LENGTH = 20
POSITION, TORQUE = 0, 1
MODE_POLL_SEC = 0.1
CONFIRM_SEC = 2.0
MAX_ERRORS_IN_A_ROW = 5

# (comm layer, command layer): kinova-ros's bundled copy (API 5.2.0), or the
# SDK 1.5.1 KinovaAPI-6.1.0 package's names.
LIBRARY_NAME_PAIRS = (
    ("USBCommLayerUbuntu.so", "USBCommandLayerUbuntu.so"),
    ("Kinova.API.CommLayerUbuntu.so", "Kinova.API.USBCommandLayerUbuntu.so"),
)
DEFAULT_LIB_DIRS = ("/usr/lib", "/opt/kinova/API", ".")


class AngularInfo(ctypes.Structure):
    _fields_ = [(f"Actuator{i}", ctypes.c_float) for i in range(1, 8)]


class FingersPosition(ctypes.Structure):
    _fields_ = [(f"Finger{i}", ctypes.c_float) for i in range(1, 4)]


class AngularPosition(ctypes.Structure):
    _fields_ = [("Actuators", AngularInfo), ("Fingers", FingersPosition)]


class KinovaDevice(ctypes.Structure):
    _fields_ = [("SerialNumber", ctypes.c_char * SERIAL_LENGTH),
                ("Model", ctypes.c_char * SERIAL_LENGTH),
                ("VersionMajor", ctypes.c_int), ("VersionMinor", ctypes.c_int),
                ("VersionRelease", ctypes.c_int), ("DeviceType", ctypes.c_int),
                ("DeviceID", ctypes.c_int)]


CommandArray = ctypes.c_float * COMMAND_SIZE
PayloadArray = ctypes.c_float * 4
DeviceArray = KinovaDevice * MAX_KINOVA_DEVICE
_P = ctypes.POINTER

SIGNATURES = {
    "InitAPI": [], "CloseAPI": [], "RefresDevicesList": [],
    "GetDevices": [DeviceArray, _P(ctypes.c_int)],
    "SetActiveDevice": [KinovaDevice],
    "StartControlAPI": [],
    "SwitchTrajectoryTorque": [ctypes.c_int],
    "GetTrajectoryTorqueMode": [_P(ctypes.c_int)],
    "SendAngularTorqueCommand": [CommandArray],
    "SetTorqueSafetyFactor": [ctypes.c_float],
    "SetGravityPayload": [PayloadArray],
    "GetAngularPosition": [_P(AngularPosition)],
    "GetAngularVelocity": [_P(AngularPosition)],
    "GetAngularForce": [_P(AngularPosition)],
}


class Api:
    """The Kinova calls used here. Every return code is checked: errors are
    counted per function; MAX_ERRORS_IN_A_ROW in a row raise."""

    def __init__(self, lib):
        self.lib = lib
        self.errors = {}           # function name -> {code: count}
        self.in_a_row = 0

    def call(self, name, *args):
        code = getattr(self.lib, name)(*args)
        if code == NO_ERROR_KINOVA:
            self.in_a_row = 0
            return True
        self.errors.setdefault(name, {}).setdefault(code, 0)
        self.errors[name][code] += 1
        self.in_a_row += 1
        if self.in_a_row >= MAX_ERRORS_IN_A_ROW:
            raise RuntimeError(f"{self.in_a_row} API errors in a row, last {name} -> {code}")
        return False

    def angular(self, name):
        p = AngularPosition()
        ok = self.call(name, ctypes.byref(p))
        a = p.Actuators
        return [getattr(a, f"Actuator{i}") for i in range(1, 8)] if ok else None

    def torque_mode(self):
        m = ctypes.c_int(-1)
        return m.value if self.call("GetTrajectoryTorqueMode", ctypes.byref(m)) else None

    def send_zeros(self):
        return self.call("SendAngularTorqueCommand", CommandArray())


def load_library(lib_dir):
    """Load (comm, command) with RTLD_GLOBAL, comm first. The command layer
    dlopen()s the comm layer by bare file name, so lib_dir must also be on
    LD_LIBRARY_PATH from process start (main() re-executes itself for that)."""
    for comm, command in LIBRARY_NAME_PAIRS:
        if all(os.path.isfile(os.path.join(lib_dir, n)) for n in (comm, command)):
            ctypes.CDLL(os.path.join(lib_dir, comm), mode=ctypes.RTLD_GLOBAL)
            lib = ctypes.CDLL(os.path.join(lib_dir, command), mode=ctypes.RTLD_GLOBAL)
            for name, argtypes in SIGNATURES.items():
                fn = getattr(lib, name)
                fn.argtypes, fn.restype = argtypes, ctypes.c_int
            return lib
    return None


def find_lib_dir(explicit):
    for d in ([explicit] if explicit else []) + [os.environ.get("KINOVA_LIB_DIR", "")] + \
            list(DEFAULT_LIB_DIRS):
        if d and any(all(os.path.isfile(os.path.join(d, n)) for n in pair)
                     for pair in LIBRARY_NAME_PAIRS):
            return os.path.abspath(d)
    return None


def velocity_deg_s(raw):
    """GetAngularVelocity reports 0..180 for positive, 181..360 for negative."""
    return raw - 360.0 if raw > 180.0 else raw


def angle_diff(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


def hold(api, rate_hz, seconds, max_vel, max_stray, clock=time.perf_counter,
         sleep=time.sleep, say=print):
    """Steps 3-5. Returns a result dict. Always ends in position mode."""
    tick = 1.0 / rate_hz
    result = {"rate_hz_requested": rate_hz, "torque_mode_reached": False,
              "left_torque_mode_after_s": None, "stopped": ""}
    start_pose = api.angular("GetAngularPosition")
    try:
        for _ in range(10):
            api.send_zeros()
            sleep(tick)
        api.call("SwitchTrajectoryTorque", TORQUE)
        t_switch = clock()
        while api.torque_mode() != 1:
            api.send_zeros()
            if clock() - t_switch > CONFIRM_SEC:
                result["stopped"] = f"torque mode not reached within {CONFIRM_SEC} s"
                return result
            sleep(tick)
        result["torque_mode_reached"] = True
        t0 = next_tick = next_mode = next_report = clock()
        ticks, longest = 0, 0.0
        last = None
        say(f"torque mode ON; holding at {rate_hz:g} Hz for up to {seconds:g} s")
        while True:
            now = clock()
            if last is not None:
                longest = max(longest, now - last)
            last = now
            ticks += 1
            api.send_zeros()
            api.angular("GetAngularForce")
            pos = api.angular("GetAngularPosition")
            vel = api.angular("GetAngularVelocity")
            t = now - t0
            if now >= next_mode:
                next_mode = now + MODE_POLL_SEC
                mode = api.torque_mode()
                if mode is not None and mode != 1:
                    result["left_torque_mode_after_s"] = round(t, 2)
                    result["stopped"] = ("LEFT TORQUE MODE on its own "
                                         f"(GetTrajectoryTorqueMode = {mode})")
                    break
            if vel and max(abs(velocity_deg_s(v)) for v in vel[:N_JOINTS]) > max_vel:
                result["stopped"] = f"a joint moved faster than {max_vel} deg/s"
                break
            if pos and start_pose and max(angle_diff(a, b) for a, b in
                                          zip(pos[:N_JOINTS], start_pose[:N_JOINTS])) > max_stray:
                result["stopped"] = f"a joint moved more than {max_stray} deg from the start"
                break
            if t >= seconds:
                result["stopped"] = f"{seconds:g} s reached"
                break
            if now >= next_report:
                next_report = now + 30.0
                say(f"  {t:5.0f} s in torque mode, loop {ticks / max(t, 1e-9):.1f} Hz")
            next_tick += tick
            delay = next_tick - clock()
            if delay > 0:
                sleep(delay)
            else:
                next_tick = clock()
        elapsed = clock() - t0
        result["seconds_in_torque_mode"] = round(elapsed, 1)
        result["loop_hz_achieved"] = round(ticks / elapsed, 1) if elapsed > 0 else None
        result["longest_gap_ms"] = round(longest * 1e3, 1)
        return result
    except KeyboardInterrupt:
        result["stopped"] = "interrupted"
        return result
    finally:
        api.call("SwitchTrajectoryTorque", POSITION)
        result["api_errors"] = api.errors


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--rate-hz", type=float, default=100.0)
    ap.add_argument("--seconds", type=float, default=300.0)
    ap.add_argument("--payload", type=float, nargs=4, default=[0.56, 0.0, 0.0, -0.159],
                    metavar=("KG", "X", "Y", "Z"),
                    help="SetGravityPayload [mass kg, COM x, y, z m]; set it for your gripper")
    ap.add_argument("--safety-factor", type=float, default=1.0)
    ap.add_argument("--max-vel-deg-s", type=float, default=20.0)
    ap.add_argument("--max-stray-deg", type=float, default=10.0)
    ap.add_argument("--lib-dir", default="",
                    help="directory with the Kinova USB API .so files "
                         f"(default: $KINOVA_LIB_DIR, then {', '.join(DEFAULT_LIB_DIRS)})")
    args = ap.parse_args()

    lib_dir = find_lib_dir(args.lib_dir)
    if not lib_dir:
        sys.exit("Kinova USB API libraries not found; pass --lib-dir.")
    if lib_dir not in os.environ.get("LD_LIBRARY_PATH", "").split(os.pathsep):
        env = dict(os.environ, LD_LIBRARY_PATH=os.pathsep.join(
            p for p in (lib_dir, os.environ.get("LD_LIBRARY_PATH", "")) if p))
        os.execve(sys.executable, [sys.executable, *sys.argv], env)
    lib = load_library(lib_dir)
    api = Api(lib)

    if not api.call("InitAPI"):
        sys.exit(f"InitAPI failed: {api.errors}")
    try:
        api.call("RefresDevicesList")
        devices, res = DeviceArray(), ctypes.c_int(0)
        n = lib.GetDevices(devices, ctypes.byref(res))
        if n < 1 or res.value != NO_ERROR_KINOVA:
            sys.exit(f"No arm found (GetDevices -> {n}, result {res.value}).")
        api.call("SetActiveDevice", devices[0])
        api.call("StartControlAPI")
        print(f"Arm {devices[0].SerialNumber.decode(errors='replace')}, "
              f"API library in {lib_dir}")
        if api.torque_mode() == 1:
            sys.exit("Already in torque mode -- is another program controlling the arm?")
        pos = api.angular("GetAngularPosition")
        print(f"start pose (deg): {[round(p, 1) for p in pos[:N_JOINTS]] if pos else '?'}")
        api.call("SetTorqueSafetyFactor", ctypes.c_float(args.safety_factor))
        api.call("SetGravityPayload", PayloadArray(*args.payload))
        input(f"Rate {args.rate_hz:g} Hz, payload {args.payload}, safety factor "
              f"{args.safety_factor}. Stand by with the E-stop; Enter to start... ")
        r = hold(api, args.rate_hz, args.seconds, args.max_vel_deg_s, args.max_stray_deg)
        print("\nResult:")
        for k, v in r.items():
            print(f"  {k}: {v}")
    finally:
        api.call("CloseAPI")


if __name__ == "__main__":
    main()
