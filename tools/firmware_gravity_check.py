#!/usr/bin/env python3
"""
Compare the Gen2 firmware's gravity-torque estimate against pinocchio's.

Reads a rosbag (offline -- never joins the ROS graph) containing
gen2_torque_node's joint states and its firmware_gravity_torque topic,
recomputes gravity torque from the URDF at each recorded pose, and reports
per-joint differences. A large, pose-dependent gap on the shoulder/elbow
joints means either the payload (gravity_payload) or the firmware's stored
model is off; a gap on the wrist joints mostly reflects the gripper/adaptor
mass.

Note the two models aren't expected to match exactly: the URDF's adaptor
mass is a placeholder, and the firmware's model is Kinova's own.

Usage:
    python3 firmware_gravity_check.py BAG_DIR \
        [--urdf .../gen2_robotiq_flat.urdf] [--csv out.csv]
"""

import argparse
import bisect
import csv
import math
import os

import numpy as np
import pinocchio as pin
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState

DEFAULT_URDF = os.path.expanduser(
    "~/sandbox/src/springcontroller/springcontroller/flat_urdf_files/"
    "gen2_robotiq_flat.urdf")
LOCKED = [f"gripper_finger{i}_{j}" for i in (1, 2)
          for j in ("joint", "inner_knuckle_joint", "finger_tip_joint")]
JS_TOPIC = "/gen2/joint_states_lowlevel"
GRAV_TOPIC = "/gen2_torque_control/firmware_gravity_torque"


def read_topics(bag_dir):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[JS_TOPIC, GRAV_TOPIC]))
    js, grav = [], []
    while reader.has_next():
        topic, data, t = reader.read_next()
        msg = deserialize_message(data, JointState)
        (js if topic == JS_TOPIC else grav).append((t, msg))
    return js, grav


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag_dir")
    ap.add_argument("--urdf", default=DEFAULT_URDF)
    ap.add_argument("--csv")
    args = ap.parse_args()

    full = pin.buildModelFromUrdf(args.urdf)
    model = pin.buildReducedModel(
        full, [full.getJointId(n) for n in LOCKED if full.existJointName(n)],
        pin.neutral(full))
    data = model.createData()

    js, grav = read_topics(args.bag_dir)
    if not js or not grav:
        raise SystemExit(f"Need both {JS_TOPIC} and {GRAV_TOPIC} in the bag "
                         f"(found {len(js)} / {len(grav)} messages).")
    js_times = [t for t, _ in js]
    names = list(js[0][1].name)

    rows = []
    for t, gmsg in grav:
        k = min(bisect.bisect_left(js_times, t), len(js) - 1)
        jmsg = js[k][1]
        pos = dict(zip(jmsg.name, jmsg.position))
        q = pin.neutral(model)
        for jid in range(1, model.njoints):
            j = model.joints[jid]
            a = pos[model.names[jid]]
            if j.nq == 2:
                q[j.idx_q:j.idx_q + 2] = [math.cos(a), math.sin(a)]
            else:
                q[j.idx_q] = a
        g_pin = pin.computeGeneralizedGravity(model, data, q)
        g_fw = np.array(gmsg.effort[:model.nv])
        rows.append((t, [pos[n] for n in names], g_fw, g_pin))

    diff = np.array([fw - p for _, _, fw, p in rows])
    print(f"{len(rows)} samples")
    print(f"{'joint':20s} {'mean fw':>9s} {'mean pin':>9s} {'mean diff':>10s} {'rms diff':>9s}")
    for i, n in enumerate(names):
        fw = np.mean([r[2][i] for r in rows])
        p = np.mean([r[3][i] for r in rows])
        print(f"{n:20s} {fw:9.3f} {p:9.3f} {np.mean(diff[:, i]):10.3f} "
              f"{np.sqrt(np.mean(diff[:, i] ** 2)):9.3f}")

    if args.csv:
        with open(args.csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_ns"] + [f"q_{n}" for n in names]
                       + [f"fw_{n}" for n in names] + [f"pin_{n}" for n in names])
            for t, q, fw, p in rows:
                w.writerow([t, *q, *fw, *p])
        print(f"wrote {args.csv}")


if __name__ == "__main__":
    main()
