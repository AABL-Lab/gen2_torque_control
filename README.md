# gen2_torque_control

ROS 2 joint-torque bridge for the Kinova Gen2 JACO (`j2s7s300`, USB),
so springcontroller's virtual springs can drive it the same way they drive
the Gen3 through `gen3_torque_control`.

- Talks to Kinova's prebuilt USB SDK (`USBCommandLayerUbuntu.so`) directly via
  ctypes. kinova-ros is ROS 1, so it isn't used at runtime.
  - The two x86_64 `.so` files are bundled in `lib/` (Kinova's license is in `lib/LICENSE.kinova`) and installed with the package.
  - So a deployment machine needs no ROS 1 checkout.
- SDK lookup order: the `kinova_lib_dir` param/launch arg, then `$KINOVA_SDK_LIB_DIR`, then this package's installed copy, then `~/sandbox/third_party/kinova-ros/...`.
  - The launch file also puts that directory on `LD_LIBRARY_PATH`, which the SDK needs from process start.
  - A bare `ros2 run` doesn't, and the node warns if it's missing.
- **Low-level torque mode only**: `SwitchTrajectoryTorque(TORQUE)` +
  `SendAngularTorqueCommand` at 100 Hz. Never `StartForceControl`, which is an
  admittance controller wrapped around the position controller.
- **Gravity compensation is done by the arm's firmware.** A zero command
  holds the arm. Run `virtual_spring_node` with `add_gravity_compensation:=false`.
- The gripper (Robotiq 2F-85 on a custom adaptor) is not controlled yet.
  `gripper_command` returns `success=False`.

## Interface

| Name | Type | Notes |
|---|---|---|
| `gen2/joint_torque_command` (sub) | `Float64MultiArray` [7], N·m | added on top of firmware gravity comp |
| `joint_states` → `/gen2/joint_states_lowlevel` | `JointState`, 100 Hz | `j2s7s300_joint_1..7`, rad (not wrapped), rad/s, N·m |
| `gen2_torque_control/status` | `String` | `ENABLED` / `DISABLED` |
| `gen2_torque_control/enable` | `SetBool` | |
| `gen2_torque_control/move_to_joint_angles` (sub) | `Float64MultiArray` [7], rad | only while disabled |
| `gen2_torque_control/move_status` | `String` | `IDLE` / `MOVING` / `SUCCEEDED` / `ABORTED` / `TIMEOUT` / `FAILED: …` |
| `gen2_torque_control/abort_move` | `Trigger` | |
| `gen2_torque_control/clear_faults` | `Trigger` | restarts the SDK control API (Gen2 has no fault-clear call) |
| `gen2_torque_control/zero_torque_sensors` | `Trigger` | candle pose only (every joint π ± 0.09 rad) |
| `gen2_torque_control/firmware_gravity_torque` | `JointState` (effort) | firmware's own gravity-torque estimate, 10 Hz |
| `gen2_torque_control/gripper_command` | `SetBool` | not supported yet |

### Key parameters

- `gravity_payload` `[mass_kg, com_x, com_y, com_z]`
  - Default `[0.93, 0, 0, 0]`: 2F-85 0.83 kg (its URDF) plus a 0.1 kg adaptor placeholder.
  - **Weigh the real adaptor + gripper and tune this.**
- `gravity_type`: `unchanged` (default), `optimal` or `manual`.
  - `unchanged` sets only the payload and never overwrites the robot's stored gravity model.
  - `optimal` and `manual` need `gravity_params`, and are for experiments only.
  - Don't reuse poli2's `com_parameters`.
- `torque_control_type`: `direct` (default), `impedance_angular` or `impedance_cartesian`.
  - Always set explicitly on enable, so the firmware default never applies.
- `torque_safety_factor` (0..1): a velocity threshold above which the firmware drops back to position mode itself.
  - The node notices, and publishes `DISABLED`.
- `torque_limit_nm`: `[40, 80, 40, 40, 20, 20, 20]` (URDF effort limits).
- `cmd_timeout_sec`: 0.2. Stale commands disable torque mode.
  - The firmware's own 250 ms fallback to position mode is armed as a backstop (`SetTorqueInactivityType(0)`).
- `velocity_scale`: 2.0. kinova-ros says firmware velocities read at half speed.
  - **Unverified on this arm.**

## Setup

1. USB permissions (one-time):
   ```
   sudo cp ~/sandbox/src/gen2_torque_control/udev/10-kinova-arm.rules /etc/udev/rules.d/
   sudo udevadm control --reload-rules && sudo udevadm trigger
   ```
   Then unplug/replug the arm's USB.
2. Build and re-source:
   ```
   colcon build --packages-select gen2_torque_control
   source install/setup.bash
   ```
3. Run alone:
   ```
   ros2 launch gen2_torque_control gen2_torque_control.launch.py
   ```
   Or with springcontroller:
   ```
   ros2 launch springcontroller gen2_spring.launch.py
   ```

## First hardware test (in order)

1. **Torque disabled.**
   - Check that `/gen2/joint_states_lowlevel` angles match the arm's own readout. With the arm upright they should all read about π.
   - Check that `firmware_gravity_torque` publishes.
2. **Candle pose** (every joint at π rad, arm straight up).
   - Move there with the arm's own position controller:
     ```
     ros2 topic pub --once /gen2_torque_control/move_to_joint_angles std_msgs/msg/Float64MultiArray "{data: [3.14159, 3.14159, 3.14159, 3.14159, 3.14159, 3.14159, 3.14159]}"
     ```
   - Then zero the torque sensors:
     ```
     ros2 service call /gen2_torque_control/zero_torque_sensors std_srvs/srv/Trigger
     ```
3. **Enable at candle with zero commands.**
   ```
   ros2 topic pub -r 100 /gen2/joint_torque_command std_msgs/msg/Float64MultiArray "{data: [0,0,0,0,0,0,0]}"
   ```
   Then enable. The arm should hold.
   - Move it by hand to a bent pose. It should feel light and stay put.
   - Sagging means `gravity_payload` mass is too low; rising means it's too high.
   - Gravity torque is about zero at candle, so a wrong model shows up as slow drift there rather than a lurch.
4. **Stop the publisher.** Within 0.2 s, status → `DISABLED` and the arm holds in position mode.
5. **Pull USB while enabled.** Status → `DISABLED`; after 5 s a "still unable to reach the arm" error.
6. **`move_to_joint_angles` to a nearby pose.** Check continuous joints (1, 3, 5, 7) take the short way.
7. **Sign checks.**
   - Command +1 N·m on one joint: does `effort` go positive?
   - Compare `velocity` with d(position)/dt to confirm `velocity_scale`.

## Tests

```
python3 -m pytest test/test_controller.py test/test_kinova_sdk_layout.py
```

These run against a fake SDK, with no arm and no ROS graph. The layout test
compares the ctypes struct sizes against `sizeof()` from the real headers.
