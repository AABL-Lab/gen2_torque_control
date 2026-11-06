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
- The gripper (Robotiq 2F-85 on a custom adaptor) is driven over its own
  RS-485 link (FTDI USB-RS485 cable), not the Kinova SDK -- see
  [Gripper](#gripper).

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
| `gen2_torque_control/zero_torque_sensors` | `Trigger` | candle pose only (joints 1–6 at π ± 0.09 rad; joint 7 is vertical there, so it isn't checked), and only once the arm has been still for 1 s: velocities < 0.3°/s, joints 1–6 within 0.1°, joint torques varying < 0.3 N·m. Catches zeroing while the arm still rings after a move, or while a loose base is still rocking. It doesn't catch a base that has settled at a tilt. |
| `gen2_torque_control/firmware_gravity_torque` | `JointState` (effort) | firmware's own gravity-torque estimate, 10 Hz |
| `gen2_torque_control/gripper_command` | `SetBool` | true = close, false = open; returns once the move starts. Refused until activated |
| `gen2_torque_control/gripper_activate` | `Trigger` | starts activation in the background -- **the jaws sweep fully open and closed** |
| `gen2_torque_control/gripper_status` | `String` (JSON) | every `gripper_poll_sec` (0.5 s): `connected`, `activated`, `activating`, `object`, `position` (0 open..255 closed), `fault`, `error` |

### Key parameters

- `gravity_payload` `[mass_kg, com_x, com_y, com_z]`
  - Default `[0.55, 0, 0, 0]`, tuned by feel on arm -0 with the adaptor + Robotiq 2F-85: 0 kg sags, 0.75 kg and above float back to candle, 0.5 kg felt near neutral without springs, 0.55 kg best with springs on.
  - It's less than the real end-effector mass (about 0.93 kg) because the firmware's built-in model already includes some end-effector mass.
  - A wrong payload also makes Kinova's protection freeze the arm on light presses (it seems to compare measured with expected torque). At 0.5 kg, firm, fast hand-guiding didn't trip it.
  - **Weigh the real adaptor + gripper and tune this.**
- `gravity_type`: `unchanged` (default), `optimal` or `manual`.
  - `unchanged` sets only the payload and never overwrites the robot's stored gravity model.
  - `optimal` and `manual` need `gravity_params`, and are for experiments only.
  - Don't reuse poli2's `com_parameters`.
- `torque_control_type`: `firmware_default` (default), `direct`, `impedance_angular` or `impedance_cartesian`.
  - `firmware_default` never calls `SetTorqueControlType`, matching kinova-ros's known-working torque path.
- `torque_inactivity_type`: what the firmware does if commands stop for 250 ms.
  - `-1` (default): don't set it; Jaco2's own default is zero torque, i.e. a gravity-compensated hold.
  - `0`: fall back to position mode. `1`: zero torque.
- `torque_mode_confirm_sec`: 2.0. How long enable waits for the arm to report torque mode before giving up.
- `torque_safety_factor` (0..1): a velocity threshold above which the firmware drops back to position mode itself.
  - The node notices, and publishes `DISABLED`.
- `torque_limit_nm`: `[40, 80, 40, 40, 20, 20, 20]` (URDF effort limits).
- `cmd_timeout_sec`: 0.2. Stale commands disable torque mode.
  - Enable is refused unless commands are already arriving, so start springcontroller (and wait for its `SAFE` status) or the zero-torque publisher before enabling.
- `ignore_silent_joints` (0-based; launch arg default `[-1]` = none): a joint whose position, velocity and effort read exactly 0 normally blocks torque enable and forces a disable.
  - Listing it here (`ignore_silent_joints:="[6]"` for joint 7) only logs a warning instead.
  - **Trade-off:** its torque is still commanded while its state is unknown. Meant for the arm's current generic mode, where joint 7 isn't reported.
- `velocity_scale`: 1.0.
  - kinova-ros doubles the SDK's velocity ("firmware velocities read at half speed").
  - On arm -0 the raw value already matches d(position)/dt: the doubled value read exactly 2× in recorded bags. So no doubling.
  - **Unverified on this arm.**

## Setup

1. USB permissions (one-time):
   ```
   sudo cp ~/sandbox/src/gen2_torque_control/udev/10-kinova-arm.rules /etc/udev/rules.d/
   sudo udevadm control --reload-rules && sudo udevadm trigger
   ```
   Then unplug/replug the arm's USB. For the gripper's RS-485 cable, also:
   ```
   sudo cp ~/sandbox/src/gen2_torque_control/udev/11-robotiq-2f85.rules /etc/udev/rules.d/
   sudo udevadm control --reload-rules && sudo udevadm trigger
   ```
   That creates `/dev/robotiq_2f85` (group `plugdev`). The rule is keyed to
   this cable's serial number (`FT3N9L3L`); edit it for another cable.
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
   - If enable fails with "the arm never reported torque mode", see [If enable fails](#if-enable-fails).
4. **Stop the publisher.** Within 0.2 s, status → `DISABLED` and the arm holds in position mode.
5. **Pull USB while enabled.** Status → `DISABLED`; after 5 s a "still unable to reach the arm" error.
6. **`move_to_joint_angles` to a nearby pose.** Check continuous joints (1, 3, 5, 7) take the short way.
7. **Sign checks.**
   - Command +1 N·m on one joint: does `effort` go positive?
   - Compare `velocity` with d(position)/dt to confirm `velocity_scale`.

## Gripper

The Robotiq 2F-85 talks Modbus RTU (115200 baud, slave id 9) on its own
RS-485 cable, so it works whether or not torque control is on.

- Parameters:
  - `gripper_port`: default `/dev/robotiq_2f85`; launch argument `gripper_port:=''` = no gripper.
  - `gripper_speed`, `gripper_force`: 0..255, default 128 / 64.
  - `gripper_baud`, `gripper_slave_id`, `gripper_poll_sec`.
- After every gripper power-up it must be **activated** once. Activation
  sweeps the jaws through their full travel, so keep hands and objects clear:
  ```
  ros2 service call /gen2_torque_control/gripper_activate std_srvs/srv/Trigger
  ros2 topic echo --once /gen2_torque_control/gripper_status
  ros2 service call /gen2_torque_control/gripper_command std_srvs/srv/SetBool "{data: true}"   # close
  ```
- An unplugged or unpowered gripper only logs one warning and shows
  `connected: false` in `gripper_status`; the arm side is unaffected.
- The driver (`robotiq_2f.py`) is written from Robotiq's published register
  map; nothing from the ROS 1 `robotiq_85_gripper` package is used.

## Arm configuration (robot type)

The bridge needs the controller in its 7-DOF spherical configuration. The connect log line shows it:
`robot type SPHERICAL_7DOF_SERVICE`.

- In **Generic Robot Mode** the controller doesn't report joint 7 (the bridge flags it as silent and blocks enable). It also has no JACO model for torque-mode gravity compensation.
- First try power-cycling the arm with every cable connected.
- If it still says `GENERIC_ROBOT`, use `tools/set_robot_configuration.py` (plain Python; stop the bridge first):
  ```
  python3 ~/sandbox/src/gen2_torque_control/tools/set_robot_configuration.py                       # report only
  python3 ~/sandbox/src/gen2_torque_control/tools/set_robot_configuration.py --set spherical_7dof  # write
  ```
  - Writing asks you to type `yes`, prints the `--set-id N` that restores the old value, and is stored on the arm.
  - Power-cycle the arm afterwards, then check the bridge's robot-type line and joint 7.
  - The report also shows `TorqueSensorsEnable`; torque mode needs the torque sensors on.

## Kinova Development Center

Kinova's GUI tool (firmware updates, arm type, factory reset) only supports Ubuntu 14.04/16.04. `tools/devcenter_docker/` runs it in an Ubuntu 16.04 container with the arm's USB and your display passed through; see its README.

## Firmware diagnostics (why did it leave torque mode?)

The node also logs the arm firmware's own view, via `firmware_diag.py`:

- **At connect:** how many entries the arm's error log (kept in its flash)
  holds, and the newest 3. Those predate this session.
- **Every second, in any mode** (`firmware_check_every`, in control ticks;
  0 = off):
  - each *new* error-log entry, as a warning (`Firmware error log: #N
    Actuator_Temperature ... data [...]`);
  - any change in the QuickStatus fault flags (`CurrentLimitationStatus`,
    `TorqueSensorsStatus`, `CartesianFaultState`, ...).
- **When the arm leaves torque mode on its own:** a snapshot taken *before*
  the node switches back to position mode. It contains the status flags,
  supply voltage and current, the 7 actuator temperatures, and the newest
  error-log entries (with how many are new).

All of it goes to the normal log, so `/rosout` in the rosbags captures it.
Error types are Kinova's `errorLoggerType` (actuator/finger temperature,
voltage, actuator/finger current, ...). The data words are undocumented
but printed in case they help.

## If enable fails

`tools/torque_switch_probe.py` runs the position → torque switch four ways and reports which ones the arm accepts:

| Variant | Setup before the switch |
|---|---|
| A | safety factor + payload (kinova-ros's sequence; the bridge's default) |
| B | A + `SetTorqueControlType(DIRECTTORQUE)` |
| C | A + `SetTorqueInactivityType(0)` |
| D | A + both |

1. With the bridge running: move to candle and run `zero_torque_sensors` (step 2 above).
2. Stop the bridge. The SDK allows one USB session at a time.
3. Stand by the arm, then run:
   ```
   python3 ~/sandbox/src/gen2_torque_control/tools/torque_switch_probe.py
   ```
   - It refuses to run unless the arm is at candle.
   - Each variant streams zero torques, waits up to 3 s for torque mode, then returns to position mode.
   - `--variants A,C` runs a subset.
4. The summary table shows which variants reached torque mode and how fast.

## Tests

```
python3 -m pytest test/test_controller.py test/test_kinova_sdk_layout.py test/test_lib_lookup.py test/test_torque_switch.py test/test_robotiq_2f.py
```

These run against a fake SDK, with no arm and no ROS graph. The layout test
compares the ctypes struct sizes against `sizeof()` from the real headers.
