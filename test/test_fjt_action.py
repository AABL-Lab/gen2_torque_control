"""FollowJointTrajectory goal conversion and the node's action server, end to
end through rclpy with the fake SDK (KinovaSdk is replaced before the node
starts, so no real arm or USB SDK is ever touched)."""

import math
import os
import time

import pytest
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from trajectory_msgs.msg import JointTrajectoryPoint

from fake_sdk import FakeSdk
from gen2_torque_control import gen2_torque_control_node as node_mod
from gen2_torque_control import trajectory as traj
from gen2_torque_control.fjt_goal import goal_to_spec

NAMES = [f"j2s7s300_joint_{i + 1}" for i in range(7)]
PI = math.pi


def dur(t):
    return Duration(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)))


def make_goal(names=NAMES, points=None):
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = list(names)
    if points is None:
        points = [(0.0, [PI] * 7), (1.0, [PI, PI + 0.2] + [PI] * 5)]
    for t, pos in points:
        goal.trajectory.points.append(
            JointTrajectoryPoint(positions=list(pos), time_from_start=dur(t)))
    return goal


# ── goal_to_spec ──────────────────────────────────────────────────────────────

def test_goal_reordered_into_arm_joint_order():
    names = list(reversed(NAMES))
    goal = make_goal(names, [(0.0, [0.1 * i for i in range(7)])])
    spec, code, _ = goal_to_spec(goal, NAMES, 10.0, 2.0)
    assert code == traj.SUCCESSFUL
    assert spec.positions_deg[0] == pytest.approx(
        [math.degrees(0.1 * (6 - i)) for i in range(7)])
    assert spec.velocities_deg_s is None


@pytest.mark.parametrize("names", [NAMES[:6], NAMES[:6] + ["bogus"], NAMES[:6] + [NAMES[0]]])
def test_goal_wrong_joints(names):
    spec, code, msg = goal_to_spec(make_goal(names, [(0.0, [0.0] * len(names))]),
                                   NAMES, 10.0, 2.0)
    assert spec is None and code == traj.INVALID_JOINTS


def test_goal_tolerances():
    goal = make_goal()
    goal.path_tolerance = [JointTolerance(name=NAMES[1], position=0.05),
                           JointTolerance(name=NAMES[2], position=-1.0)]
    goal.goal_time_tolerance = dur(0.5)
    spec, code, _ = goal_to_spec(goal, NAMES, 10.0, 2.0)
    assert code == traj.SUCCESSFUL
    assert spec.path_tol_deg[0] == 10.0
    assert spec.path_tol_deg[1] == pytest.approx(math.degrees(0.05))
    assert spec.path_tol_deg[2] == float("inf")
    assert spec.goal_tol_deg == [2.0] * 7
    assert spec.goal_time_tol_s == pytest.approx(0.5)


def test_goal_non_monotonic_times():
    spec, code, msg = goal_to_spec(make_goal(points=[(1.0, [PI] * 7), (0.5, [PI] * 7)]),
                                   NAMES, 10.0, 2.0)
    assert spec is None and code == traj.INVALID_GOAL and "increasing" in msg


# ── node, end to end ──────────────────────────────────────────────────────────

class RealSdkUsed(Exception):
    pass


def assert_isolated_graph(seconds=1.5):
    """Refuse to run if anything else is visible on this ROS graph: these
    tests send real action goals, and a live gen2_torque_control node on the
    same domain would receive them (conftest.py sets a private domain)."""
    probe = rclpy.create_node("fjt_isolation_probe")
    end = time.monotonic() + seconds
    others = set()
    while time.monotonic() < end:
        rclpy.spin_once(probe, timeout_sec=0.1)
        others = {n for n in probe.get_node_names() if n != "fjt_isolation_probe"}
        if others:
            break
    probe.destroy_node()
    if others:
        rclpy.shutdown()
        pytest.fail(f"Other ROS nodes visible on domain {os.environ.get('ROS_DOMAIN_ID')}: "
                    f"{sorted(others)} -- refusing to send action goals.", pytrace=False)


@pytest.fixture
def running_node(monkeypatch):
    sdk = FakeSdk()
    sdk.integrate_dt = 0.01          # the 100 Hz loop "moves" the fake arm
    monkeypatch.setattr(node_mod, "KinovaSdk", lambda lib_dir=None: sdk)
    rclpy.init()
    assert_isolated_graph()
    node = node_mod.Gen2TorqueControlNode()
    assert isinstance(node._controller._sdk, FakeSdk)
    client_node = rclpy.create_node("fjt_test_client")
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.add_node(client_node)
    client = ActionClient(client_node, FollowJointTrajectory,
                          "gen2_arm_controller/follow_joint_trajectory")
    yield node, client, executor, sdk
    node.destroy_node()
    client_node.destroy_node()
    rclpy.shutdown()


def spin_until(executor, future, timeout):
    deadline = time.monotonic() + timeout
    while not future.done() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
    return future.done()


def send(executor, client, goal):
    assert client.wait_for_server(timeout_sec=5.0)
    gf = client.send_goal_async(goal)
    assert spin_until(executor, gf, 5.0)
    return gf.result()


def test_action_succeeds(running_node):
    node, client, executor, sdk = running_node
    handle = send(executor, client, make_goal())
    assert handle.accepted
    rf = handle.get_result_async()
    assert spin_until(executor, rf, 10.0)
    res = rf.result()
    assert res.status == 4, res.result.error_string          # SUCCEEDED
    assert res.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL
    assert sdk.position[1] == pytest.approx(math.degrees(PI + 0.2), abs=2.0)


def test_action_rejected_joints_abort(running_node):
    node, client, executor, _ = running_node
    handle = send(executor, client, make_goal(NAMES[:6], [(0.0, [PI] * 6)]))
    rf = handle.get_result_async()
    assert spin_until(executor, rf, 5.0)
    assert rf.result().status == 6                           # ABORTED
    assert rf.result().result.error_code == FollowJointTrajectory.Result.INVALID_JOINTS


def test_action_cancel(running_node):
    node, client, executor, sdk = running_node
    handle = send(executor, client, make_goal(
        points=[(0.0, [PI] * 7), (5.0, [PI, PI + 0.5] + [PI] * 5)]))
    deadline = time.monotonic() + 0.5
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
    cf = handle.cancel_goal_async()
    assert spin_until(executor, cf, 5.0)
    rf = handle.get_result_async()
    assert spin_until(executor, rf, 5.0)
    assert rf.result().status == 5                           # CANCELED
    assert sdk.last_velocity_cmd == [0.0] * 7


def test_action_refused_while_torque_enabled(running_node):
    node, client, executor, _ = running_node
    node._controller.set_torque_command([0.0] * 7)
    assert node._controller.enable()[0]
    handle = send(executor, client, make_goal())
    rf = handle.get_result_async()
    assert spin_until(executor, rf, 5.0)
    assert rf.result().status == 6
    assert "TORQUE" in rf.result().result.error_string
