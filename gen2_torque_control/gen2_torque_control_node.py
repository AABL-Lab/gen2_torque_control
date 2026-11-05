#!/usr/bin/env python3
"""
gen2_torque_control_node.py
───────────────────────────
ROS 2 joint-torque bridge for the Kinova Gen2 JACO (j2s7s300), talking to
Kinova's USB SDK directly (kinova-ros's ROS 1 driver is not used). Same
interface shape as gen3_torque_control, under a gen2_torque_control/ prefix:

  gen2/joint_torque_command               ← Float64MultiArray [N·m × 7]
  joint_states                            → JointState (pos rad / vel rad/s / eff N·m), 100 Hz
  gen2_torque_control/status              → String "ENABLED" / "DISABLED"
  gen2_torque_control/enable              ← std_srvs/SetBool
  gen2_torque_control/move_to_joint_angles ← Float64MultiArray [rad × 7]
  gen2_torque_control/move_status         → String IDLE/MOVING/SUCCEEDED/ABORTED/TIMEOUT/FAILED: …
  gen2_torque_control/abort_move          ← std_srvs/Trigger
  gen2_torque_control/clear_faults        ← std_srvs/Trigger (restarts the control API)
  gen2_torque_control/gripper_command     ← std_srvs/SetBool (not supported yet)
  gen2_torque_control/zero_torque_sensors ← std_srvs/Trigger (candle pose only)
  gen2_torque_control/firmware_gravity_torque → JointState (effort = firmware gravity estimate)
  gen2_arm_controller/follow_joint_trajectory ↔ control_msgs/FollowJointTrajectory action
      (for MoveIt's simple controller manager; position mode only -- torque
      control must be disabled. Tracked with streamed joint velocities.)

Gravity compensation is done by the arm's firmware in torque mode, not by
springcontroller -- run virtual_spring_node with add_gravity_compensation
false. Commands on gen2/joint_torque_command are added on top of it.

Joint positions are Kinova degrees → radians with no wrapping: the
j2s7s300 URDF's joint limits are in the same 0..2π convention (e.g.
joint_2 is 47°..313°), so the two line up one-to-one.

All the safety/state logic lives in controller.py; this file is ROS
plumbing only. See README.md for setup (udev rule) and the first-test
procedure.

Service calls:
  ros2 service call /gen2_torque_control/enable std_srvs/srv/SetBool "{data: true}"
  ros2 service call /gen2_torque_control/zero_torque_sensors std_srvs/srv/Trigger
  ros2 topic pub --once /gen2_torque_control/move_to_joint_angles \
      std_msgs/msg/Float64MultiArray "{data: [3.14,3.14,3.14,3.14,3.14,3.14,3.14]}"
"""

from __future__ import annotations

import math
import os
import signal
import sys
import threading

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

from gen2_torque_control import trajectory as traj
from gen2_torque_control.controller import ControllerConfig, Feedback, Gen2Controller
from gen2_torque_control.fjt_goal import goal_to_spec
from gen2_torque_control.kinova_sdk import KinovaSdk, KinovaSdkLoadError, resolve_lib_dir
from gen2_torque_control.ros_util import safe_publish

_DEFAULTS = ControllerConfig()


class Gen2TorqueControlNode(Node):

    def __init__(self) -> None:
        super().__init__("gen2_torque_control")

        # Empty: search (see kinova_sdk.candidate_lib_dirs) -- normally this
        # package's own installed copy.
        self.declare_parameter("kinova_lib_dir", "")
        self.declare_parameter("serial_number", _DEFAULTS.serial_number)
        self.declare_parameter("joint_prefix", "j2s7s300")
        self.declare_parameter("n_joints", _DEFAULTS.n_joints)
        self.declare_parameter("torque_limit_nm", _DEFAULTS.torque_limit_nm)
        self.declare_parameter("control_rate_hz", _DEFAULTS.control_rate_hz)
        self.declare_parameter("cmd_timeout_sec", _DEFAULTS.cmd_timeout_sec)
        self.declare_parameter("cmd_stale_warn_sec", _DEFAULTS.cmd_stale_warn_sec)
        self.declare_parameter("sdk_error_disconnect_count",
                               _DEFAULTS.sdk_error_disconnect_count)
        self.declare_parameter("move_timeout_sec", _DEFAULTS.move_timeout_sec)
        self.declare_parameter("move_speed_deg_s", _DEFAULTS.move_speed_deg_s)
        self.declare_parameter("torque_safety_factor", _DEFAULTS.torque_safety_factor)
        self.declare_parameter("torque_control_type", _DEFAULTS.torque_control_type)
        self.declare_parameter("torque_inactivity_type", _DEFAULTS.torque_inactivity_type)
        self.declare_parameter("torque_robot_protection", _DEFAULTS.torque_robot_protection)
        self.declare_parameter("torque_mode_confirm_sec", _DEFAULTS.torque_mode_confirm_sec)
        self.declare_parameter("gravity_type", _DEFAULTS.gravity_type)
        # Empty double arrays can't be declared from a default; use a
        # one-element placeholder and treat [0.0] as "none".
        self.declare_parameter("gravity_params", [0.0])
        self.declare_parameter("gravity_payload", _DEFAULTS.gravity_payload)
        self.declare_parameter("continuous_joints", _DEFAULTS.continuous_joints)
        self.declare_parameter("candle_check_joints", _DEFAULTS.candle_check_joints)
        # Empty int arrays can't be declared from a default; [-1] means none.
        self.declare_parameter("ignore_silent_joints", [-1])
        self.declare_parameter("velocity_scale", _DEFAULTS.velocity_scale)
        self.declare_parameter("trajectory_action_ns", "gen2_arm_controller")
        self.declare_parameter("traj_kp", _DEFAULTS.traj_kp)
        self.declare_parameter("traj_max_vel_deg_s", _DEFAULTS.traj_max_vel_deg_s)
        self.declare_parameter("traj_start_tol_deg", _DEFAULTS.traj_start_tol_deg)
        self.declare_parameter("traj_path_tol_deg", _DEFAULTS.traj_path_tol_deg)
        self.declare_parameter("traj_goal_tol_deg", _DEFAULTS.traj_goal_tol_deg)
        self.declare_parameter("traj_goal_time_tol_s", _DEFAULTS.traj_goal_time_tol_s)
        self.declare_parameter("traj_settle_window_s", _DEFAULTS.traj_settle_window_s)
        self.declare_parameter("traj_settle_range_deg", _DEFAULTS.traj_settle_range_deg)

        p = lambda name: self.get_parameter(name).value  # noqa: E731
        gravity_params = list(p("gravity_params"))
        if gravity_params == [0.0]:
            gravity_params = []
        config = ControllerConfig(
            n_joints=p("n_joints"),
            torque_limit_nm=list(p("torque_limit_nm")),
            control_rate_hz=p("control_rate_hz"),
            cmd_timeout_sec=p("cmd_timeout_sec"),
            cmd_stale_warn_sec=p("cmd_stale_warn_sec"),
            sdk_error_disconnect_count=p("sdk_error_disconnect_count"),
            move_timeout_sec=p("move_timeout_sec"),
            move_speed_deg_s=list(p("move_speed_deg_s")),
            torque_safety_factor=p("torque_safety_factor"),
            torque_control_type=p("torque_control_type"),
            torque_inactivity_type=p("torque_inactivity_type"),
            torque_robot_protection=p("torque_robot_protection"),
            torque_mode_confirm_sec=p("torque_mode_confirm_sec"),
            gravity_type=p("gravity_type"),
            gravity_params=gravity_params,
            gravity_payload=list(p("gravity_payload")),
            serial_number=p("serial_number"),
            continuous_joints=list(p("continuous_joints")),
            candle_check_joints=list(p("candle_check_joints")),
            ignore_silent_joints=[j for j in p("ignore_silent_joints") if j >= 0],
            velocity_scale=p("velocity_scale"),
            traj_kp=p("traj_kp"),
            traj_max_vel_deg_s=list(p("traj_max_vel_deg_s")),
            traj_start_tol_deg=p("traj_start_tol_deg"),
            traj_path_tol_deg=p("traj_path_tol_deg"),
            traj_goal_tol_deg=p("traj_goal_tol_deg"),
            traj_goal_time_tol_s=p("traj_goal_time_tol_s"),
            traj_settle_window_s=p("traj_settle_window_s"),
            traj_settle_range_deg=p("traj_settle_range_deg"),
        )
        self._config = config
        if config.ignore_silent_joints:
            self.get_logger().warn(
                "ignore_silent_joints: joint(s) "
                f"{[j + 1 for j in config.ignore_silent_joints]} may report no data "
                "without blocking torque enable.")
        prefix = p("joint_prefix")
        self._joint_names = [f"{prefix}_joint_{i + 1}" for i in range(config.n_joints)]
        lib_dir = p("kinova_lib_dir")
        self._warn_if_not_on_ld_library_path(lib_dir)

        self._status_pub = self.create_publisher(String, "gen2_torque_control/status", 10)
        self._js_pub = self.create_publisher(JointState, "joint_states", 10)
        self._move_status_pub = self.create_publisher(
            String, "gen2_torque_control/move_status", 10)
        self._gravity_pub = self.create_publisher(
            JointState, "gen2_torque_control/firmware_gravity_torque", 10)
        self._last_gravity_estimate = None

        self._controller = Gen2Controller(
            sdk_factory=lambda: KinovaSdk(lib_dir or None),
            config=config,
            log=self.get_logger(),
            on_status=self._publish_status,
            on_move_status=lambda s: self._publish(self._move_status_pub, String(data=s)),
            on_feedback=self._publish_feedback,
            on_traj_done=self._traj_done,
            on_traj_feedback=self._traj_feedback,
        )

        # One FollowJointTrajectory goal at a time. _traj_lock guards the
        # active goal's state, which the controller's thread fills in.
        self._traj_lock = threading.Lock()
        self._traj_active = False
        self._traj_event = threading.Event()
        self._traj_outcome = None
        self._traj_fb = None
        self._action_server = ActionServer(
            self, FollowJointTrajectory,
            f"{p('trajectory_action_ns')}/follow_joint_trajectory",
            execute_callback=self._execute_trajectory,
            goal_callback=self._goal_cb,
            cancel_callback=lambda goal_handle: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup(),
        )

        self.create_subscription(
            Float64MultiArray, "gen2/joint_torque_command",
            lambda msg: self._controller.set_torque_command(msg.data), 10)
        self.create_subscription(
            Float64MultiArray, "gen2_torque_control/move_to_joint_angles",
            self._move_cb, 10)

        self.create_service(SetBool, "gen2_torque_control/enable", self._enable_cb)
        self.create_service(Trigger, "gen2_torque_control/abort_move",
                            self._trigger(self._controller.abort_move))
        self.create_service(Trigger, "gen2_torque_control/clear_faults",
                            self._trigger(self._controller.clear_faults))
        self.create_service(Trigger, "gen2_torque_control/zero_torque_sensors",
                            self._trigger(self._controller.zero_torque_sensors))
        self.create_service(SetBool, "gen2_torque_control/gripper_command", self._gripper_cb)

        # Keeps status publishing even while disconnected (no control-loop
        # feedback ticks then), so virtual_spring_node's liveness check and
        # the UI badge still see a live DISABLED rather than silence.
        self.create_timer(0.5, self._status_heartbeat)

        # Ctrl-C invalidates the rclpy context before destroy_node() runs;
        # stop the 100 Hz loop at that moment rather than letting its next
        # publish fail. destroy_node() still does the full shutdown
        # (position mode, CloseAPI).
        self.context.on_shutdown(self._controller.request_stop)

        connected = self._controller.start()
        if connected:
            state = "."
        elif not self._controller.sdk_loaded:
            state = " -- Kinova SDK not loaded (see error above), retrying every 1 s."
        else:
            state = " -- arm not connected yet, retrying every 1 s."
        self.get_logger().info("Gen2 torque control node ready" + state)

    def _warn_if_not_on_ld_library_path(self, lib_dir: str) -> None:
        """The SDK's command layer dlopen()s its comm layer by bare file name,
        which only searches LD_LIBRARY_PATH as it was when the process
        started -- gen2_torque_control.launch.py sets it; a bare `ros2 run`
        doesn't."""
        try:
            resolved = resolve_lib_dir(lib_dir)
        except KinovaSdkLoadError:
            return  # reported by the controller
        on_path = os.environ.get("LD_LIBRARY_PATH", "").split(":")
        if os.path.realpath(resolved) not in {os.path.realpath(d) for d in on_path if d}:
            self.get_logger().warn(
                f"{resolved} is not on LD_LIBRARY_PATH; InitAPI may fail to find "
                "USBCommLayerUbuntu.so. Start via gen2_torque_control.launch.py, "
                f"or export LD_LIBRARY_PATH={resolved}:$LD_LIBRARY_PATH.")

    def destroy_node(self) -> None:
        """Callers must ignore SIGINT first (see main())."""
        self._controller.shutdown()
        self._action_server.destroy()
        super().destroy_node()

    # ── Publishing ────────────────────────────────────────────────────────────

    def _publish(self, publisher, msg) -> None:
        """Every publish goes through here -- most come from the controller's
        threads, which can still be running as rclpy shuts down."""
        safe_publish(publisher, msg, self.context.ok)

    def _publish_status(self, enabled: bool) -> None:
        self._publish(self._status_pub, String(data="ENABLED" if enabled else "DISABLED"))

    def _status_heartbeat(self) -> None:
        if not self._controller.connected:
            self._publish_status(False)

    def _publish_feedback(self, fb: Feedback) -> None:
        if not self.context.ok():
            return  # shutting down; the clock call below would fail too
        self._publish_status(fb.enabled)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self._joint_names)
        msg.position = [math.radians(p) for p in fb.position_deg]
        msg.velocity = [math.radians(v) for v in fb.velocity_deg_s]
        # kinova-ros passes measured torque through unchanged, and commands
        # unchanged too -- assumed same sign convention as the command until
        # checked on hardware (gen3 turned out to need a negation).
        msg.effort = list(fb.effort_nm)
        self._publish(self._js_pub, msg)

        estimate = fb.gravity_estimate_nm
        if estimate is not None and estimate is not self._last_gravity_estimate:
            self._last_gravity_estimate = estimate
            gmsg = JointState()
            gmsg.header.stamp = msg.header.stamp
            gmsg.name = list(self._joint_names)
            gmsg.effort = list(fb.gravity_estimate_nm)
            self._publish(self._gravity_pub, gmsg)

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _enable_cb(self, request: SetBool.Request, response: SetBool.Response):
        ok, message = (self._controller.enable() if request.data
                       else self._controller.disable())
        response.success, response.message = ok, message
        return response

    def _move_cb(self, msg: Float64MultiArray) -> None:
        ok, message = self._controller.request_move(list(msg.data))
        if not ok:
            self.get_logger().warn(f"move_to_joint_angles: {message} Ignoring.")

    def _gripper_cb(self, request: SetBool.Request, response: SetBool.Response):
        response.success = False
        response.message = ("Gripper control is not supported on the Gen2 yet "
                            "(Robotiq 2F-85 via the wrist connector).")
        return response

    # ── FollowJointTrajectory ─────────────────────────────────────────────────

    def _goal_cb(self, goal_request) -> GoalResponse:
        with self._traj_lock:
            if self._traj_active:
                self.get_logger().warn(
                    "follow_joint_trajectory: a trajectory is already running; "
                    "rejecting the new goal (cancel the running one first).")
                return GoalResponse.REJECT
            self._traj_active = True
        return GoalResponse.ACCEPT

    def _traj_done(self, outcome) -> None:
        with self._traj_lock:
            self._traj_outcome = outcome
        self._traj_event.set()

    def _traj_feedback(self, desired_deg, actual_deg, error_deg) -> None:
        with self._traj_lock:
            self._traj_fb = (desired_deg, actual_deg, error_deg)

    def _execute_trajectory(self, goal_handle):
        result = FollowJointTrajectory.Result()
        try:
            spec, code, message = goal_to_spec(
                goal_handle.request, self._joint_names,
                self._config.traj_path_tol_deg, self._config.traj_goal_tol_deg)
            if spec is None:
                return self._end_goal(goal_handle, result, "abort", code, message)
            with self._traj_lock:
                self._traj_outcome, self._traj_fb = None, None
            self._traj_event.clear()
            ok, message = self._controller.start_trajectory(spec)
            if not ok:
                return self._end_goal(goal_handle, result, "abort", traj.INVALID_GOAL, message)

            cancel_sent = False
            while not self._traj_event.wait(0.1):
                if goal_handle.is_cancel_requested and not cancel_sent:
                    cancel_sent = True
                    self._controller.cancel_trajectory()
                with self._traj_lock:
                    fb, self._traj_fb = self._traj_fb, None
                if fb is not None:
                    goal_handle.publish_feedback(self._feedback_msg(*fb))
                if not self.context.ok():
                    self._controller.cancel_trajectory()
                    return self._end_goal(goal_handle, result, "abort",
                                          traj.PATH_TOLERANCE_VIOLATED, "Shutting down.")
            with self._traj_lock:
                outcome = self._traj_outcome
            if goal_handle.is_cancel_requested:
                return self._end_goal(goal_handle, result, "canceled",
                                      traj.SUCCESSFUL, outcome.message)
            how = ("succeed" if outcome.error_code == traj.SUCCESSFUL
                   and outcome.move_status == "SUCCEEDED" else "abort")
            return self._end_goal(goal_handle, result, how,
                                  outcome.error_code, outcome.message)
        finally:
            with self._traj_lock:
                self._traj_active = False

    def _end_goal(self, goal_handle, result, how: str, code: int, message: str):
        result.error_code = code
        result.error_string = message
        getattr(goal_handle, how)()
        if how != "succeed":
            self.get_logger().warn(f"follow_joint_trajectory {how}: {message}")
        return result

    def _feedback_msg(self, desired_deg, actual_deg, error_deg):
        fb = FollowJointTrajectory.Feedback()
        fb.header.stamp = self.get_clock().now().to_msg()
        fb.joint_names = list(self._joint_names)
        fb.desired = JointTrajectoryPoint(positions=[math.radians(x) for x in desired_deg])
        fb.actual = JointTrajectoryPoint(positions=[math.radians(x) for x in actual_deg])
        fb.error = JointTrajectoryPoint(positions=[math.radians(x) for x in error_deg])
        return fb

    @staticmethod
    def _trigger(fn):
        def cb(request, response):
            response.success, response.message = fn()
            return response
        return cb


def main(args=None) -> None:
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        print("\n!!! ROS_LOCALHOST_ONLY is not '1' in this shell -- see "
              "gen3_torque_control's README for why the lab runs with it set.\n",
              file=sys.stderr)
    rclpy.init(args=args)
    node = Gen2TorqueControlNode()
    # Multi-threaded: the trajectory action's execute callback blocks until
    # the trajectory ends, and services must keep answering meanwhile.
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        # A repeat Ctrl-C during cleanup must not skip the position-mode
        # restore (same as gen3_torque_control's main()).
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
