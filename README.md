# gen2_torque_control

ROS 2 joint-torque bridge for the Kinova Gen2 JACO (`j2s7s300`, USB)

- Talks to Kinova's prebuilt USB SDK (`USBCommandLayerUbuntu.so`) directly via
  ctypes. kinova-ros is ROS 1, so it isn't used at runtime.
  - The two x86_64 `.so` files are bundled in `lib/` (Kinova's license is in `lib/LICENSE.kinova`) and installed with the package.
  - So a deployment machine needs no ROS 1 checkout.
- SDK lookup order: the `kinova_lib_dir` param/launch arg, then `$KINOVA_SDK_LIB_DIR`, then this package's installed copy, then `~/sandbox/third_party/kinova-ros/...`.
  - The launch file also puts that directory on `LD_LIBRARY_PATH`, which the SDK needs from process start.
  - A bare `ros2 run` doesn't, and the node warns if it's missing.
- **Low-level torque mode only**: `SwitchTrajectoryTorque(TORQUE)` +
  `SendAngularTorqueCommand` at 50 Hz (`control_rate_hz`; 100 Hz makes arm -0's firmware drop out of torque mode, see "API-only hold test"). This is different from `StartForceControl`, which is an
  admittance controller wrapped around the position controller, and is not implemented here.
- **Gravity compensation is done by the arm's firmware.** A zero command
  holds the arm. To use with springcontroller, run with `add_gravity_compensation:=false`.
- The gripper (Robotiq 2F-85 on a custom adaptor) is driven over its own
  RS-485 link (FTDI USB-RS485 cable), not the Kinova SDK -- see
  [Gripper](#gripper).

## Interface

| Name | Type | Notes |
|---|---|---|
| `gen2/joint_torque_command` (sub) | `Float64MultiArray` [7], N·m | added on top of firmware gravity comp |
| `joint_states` → `/gen2/joint_states_lowlevel` | `JointState`, 50 Hz (`control_rate_hz`) | `j2s7s300_joint_1..7`, rad (not wrapped), rad/s, N·m |
| `gen2_torque_control/status` | `String` | `ENABLED` / `DISABLED` |
| `gen2_torque_control/enable` | `SetBool` | |
| `gen2_torque_control/move_to_joint_angles` (sub) | `Float64MultiArray` [7], rad | only while disabled |
| `gen2_torque_control/move_status` | `String` | `IDLE` / `MOVING` / `SUCCEEDED` / `ABORTED` / `TIMEOUT` / `FAILED: …` |
| `gen2_torque_control/abort_move` | `Trigger` | |
| `gen2_torque_control/clear_faults` | `Trigger` | restarts the SDK control API (Gen2 has no fault-clear call) |
| `gen2_torque_control/zero_torque_sensors` | `Trigger` | candle pose only (joints 1–6 at π ± 0.09 rad; joint 7 is vertical there, so it isn't checked), and only once the arm has been still for 1 s: velocities < 0.3°/s, joints 1–6 within 0.1°, joint torques varying < 0.3 N·m. Catches zeroing while the arm still rings after a move, or while a loose base is still rocking. It doesn't catch a base that has settled at a tilt. |
| `gen2_torque_control/firmware_gravity_torque` | `JointState` (effort) | firmware's own gravity-torque estimate, 10 Hz |
| `gen2_torque_control/diagnostics` | `String` (JSON) | 1 Hz: actuator temperatures (°C), motor currents (A), base voltage/current, `enabled`. The latest temperatures are also quoted in the bridge's firmware drop-out message. `diagnostics_every` (default 50 ticks at 50 Hz); 0 turns it off. |
| `gen2_torque_control/gripper_command` | `SetBool` | true = close, false = open; returns once the move starts. Refused until activated |
| `gen2_torque_control/gripper_activate` | `Trigger` | starts activation in the background -- **the jaws sweep fully open and closed** |
| `gen2_torque_control/gripper_status` | `String` (JSON) | every `gripper_poll_sec` (0.5 s): `connected`, `activated`, `activating`, `object`, `position` (0 open..255 closed), `fault`, `error` |

### Key parameters

`gen2_torque_control.launch.py` (and springcontroller's `gen2_spring.launch.py start_bridge:=true`) default to arm -0's fitted setup: `gravity_payload:="[0.56, 0.0, 0.0, -0.159]"`, `torque_correction_file:=ripple_arm0.csv`, `gravity_correction_file:=gravity_correction_arm0.json`. For another arm or end effector, override all three (`''` turns a correction off). The node's own `gravity_payload` default below applies only when it's run without the launch file.


- `gravity_payload` `[mass_kg, com_x, com_y, com_z]`
  - Default `[0.55, 0, 0, 0]`, tuned by feel on arm -0 with the adaptor + Robotiq 2F-85: 0 kg sags, 0.75 kg and above float back to candle, 0.5 kg felt near neutral without springs, 0.55 kg best with springs on.
  - It's less than the real end-effector mass (about 0.93 kg) because the firmware's built-in model already includes some end-effector mass.
- `gravity_type`: `unchanged` (default), `optimal` or `manual`.
  - `unchanged` sets only the payload and never overwrites the robot's stored gravity model.
  - `optimal` and `manual` need `gravity_params`, and are for experiments only.
- `torque_control_type`: `firmware_default` (default), `direct`, `impedance_angular` or `impedance_cartesian`.
  - `firmware_default` never calls `SetTorqueControlType`, matching kinova-ros's known-working torque path.
- `torque_inactivity_type`: what the firmware does if commands stop for 250 ms.
  - `-1` (default): don't set it; Jaco2's own default is zero torque, i.e. a gravity-compensated hold.
  - `0`: fall back to position mode. `1`: zero torque.
- `torque_mode_confirm_sec`: 2.0. How long enable waits for the arm to report torque mode before giving up.
- `enable_mismatch_limit_nm`: 2.0. Enable is refused if any joint's torque sensor is further than this from the firmware's gravity estimate, averaged over 5 reads after the payload is set. `0` turns the check off.
  - The firmware itself rejects torque mode at about 2 N·m and drops back out within 0.1 s. In arm -0's bags, 38 of 98 drop-outs were this, almost all on joint 4 near its sensor-ripple troughs (about 60/150/240/330°; 326–327° most often, next to the 330° limit).
  - The refusal names the joint; move it 10–20° and enable again. Every `ENABLED` line logs the largest mismatch, to refine the limit.
- `auto_reenable_per_min`: 2. After the firmware drops torque mode on its own (see "Open issue" below), the bridge re-enables once the arm is at rest — at most this many times in any 60 s. A further drop within the minute stays disabled and says so. `0` turns it off (required for `dropout_test.py`).
  - It waits at least `auto_reenable_delay_sec` (1.0), then for every joint to stay under 0.5°/s for 1 s. It gives up if that takes more than 5 s, or if any joint has moved more than 3° since the drop; on 2026-12-01 the arm fell several inches at a drop-out, and a fixed 1 s wait found it still moving.
  - Never for a watchdog trip, an SDK error, a user disable (which also cancels a pending re-enable), or a drop within 1 s of enabling (the firmware rejecting that pose).
  - It goes through the normal enable, so every enable check still applies, and the status topic shows `DISABLED` then `ENABLED` again. springcontroller's hold springs re-anchor at each re-enable, so the hold point follows the roughly 0.5° sag of each drop.
- `zero_temp_warn_c`: 10.0. `zero_torque_sensors` records the actuator temperatures (from the diagnostics read), and the bridge warns once a minute, and in the `ENABLED` line, while any joint is more than this many °C from its temperature at zeroing. `0` turns it off.
  - On arm -0, joint 2's sensor drifts with heat: about 0.011 N·m/°C with no load, plus about the same again at 24 N·m (2026-11-24). Joint 2 holds still in torque mode with up to about ±0.3 N·m of gravity error and drifts beyond that, so a cold zero followed by a hot arm (24 → 51 °C) let it sag.
  - Zero at candle once the arm has warmed up, and again after a large temperature change. The diagnostics JSON carries `zero_temp_c` once zeroed.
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

## Setup

1. USB permissions (one-time):
   ```
   sudo cp ~/$YOURWORKSPACE/src/gen2_torque_control/udev/10-kinova-arm.rules /etc/udev/rules.d/
   sudo udevadm control --reload-rules && sudo udevadm trigger
   ```
   Then unplug/replug the arm's USB. For the gripper's RS-485 cable, also:
   ```
   sudo cp ~/$YOURWORKSPACE/src/gen2_torque_control/udev/11-robotiq-2f85.rules /etc/udev/rules.d/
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
  - `gripper_speed`, `gripper_force`: 0..255, default 128 / 0; also launch
    arguments, e.g. `ros2 launch gen2_torque_control gen2_torque_control.launch.py gripper_force:=30`.
    Read once at startup.
  - `gripper_baud`, `gripper_slave_id`, `gripper_poll_sec`.
- After every gripper power-up it must be **activated** once. Activation
  sweeps the jaws through their full travel, so keep hands and objects clear:
  ```
  ros2 service call /gen2_torque_control/gripper_activate std_srvs/srv/Trigger
  ros2 topic echo --once /gen2_torque_control/gripper_status
  ros2 service call /gen2_torque_control/gripper_command std_srvs/srv/SetBool "{data: true}"   # close
  ```
- The log shows every command actually sent (`Gripper Modbus write #N: ...`;
  status polls only read) and each change of the object state
  (`Gripper object state: detected while closing (gOBJ 2) at position 106/255, ...`).
  gOBJ, per Robotiq's manual: 0 moving, 1 stopped on contact while opening,
  2 stopped on contact while closing, 3 at the requested position, no object.
  `gripper_status` carries it as `object_code`. If the topic doesn't show up in
  `ros2 topic list`, try `ros2 daemon stop` and list again.
- `gripper_force` sets the grip force at contact, from the minimum at 0 to
  the maximum at 255. 0 is the default: it still grips firmly and holds
  quietly. At higher forces a hum while holding an object is normal: the
  gripper keeps regulating grip force (`gripper_status` shows
  `object (closing)` and a small `current`).
- Use the launch file, not `ros2 run`: only the launch file puts the Kinova
  SDK directory on `LD_LIBRARY_PATH`, and without it the arm fails to connect
  (InitAPI 2002).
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
  holds.
- **Every second while torque mode is off** (`firmware_check_every`, in control ticks;
  0 = off):
  - each *new* error-log entry, as a warning (`Firmware error log: #N
    Actuator_Temperature ... data [...]`);
  - any change in the QuickStatus fault flags (`CurrentLimitationStatus`,
    `TorqueSensorsStatus`, `CartesianFaultState`, ...).
  - Not while torque mode is on: each firmware read takes about 10 ms on
    arm -0, so a poll stretched that control tick to about 22 ms. The
    drop-out snapshot covers torque mode.
- **When the arm leaves torque mode on its own:** a snapshot taken *before*
  the node switches back to position mode. It contains the status flags,
  supply voltage and current, the 7 actuator temperatures, and the error
  log's entry count.
- **Whole-log read (`firmware_full_log`, default off):** at connect, a count
  by type and every entry that isn't Kinova's `errorLogger_END` marker; 2 s
  after each drop-out, every entry that changed since connect. It takes the
  SDK lock one entry at a time.
  - Off by default because on arm -0 it says nothing: the log is full at 250
    entries, all `errorLogger_END` (firmware 0x60205), and about 140 of them
    change within minutes whether or not the arm drops out (`lifetime` and one
    data word). The 250 reads take about 2.5 s, and right after an automatic
    re-enable they stretched a control tick to 40 ms (2026-12-01).

All of it goes to the normal log, so `/rosout` in the rosbags captures it.
Error types are Kinova's `errorLoggerType` (actuator/finger temperature,
voltage, actuator/finger current, ...). The data words are undocumented
but printed in case they help.

## If enable fails

If the refusal says the torque sensor is off from the gravity estimate, see `enable_mismatch_limit_nm` above: move the named joint and try again. The steps below are for an arm that never reaches torque mode at all.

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

## Payload frame probe

`tools/payload_frame_probe.py` finds which frame `SetGravityPayload`'s centre of mass is measured in. It sets test payloads (`[1,0,0,0]`, `[2,0,0,0]`, and 1 kg offset 0.1 m along x, y and z) and reads how the firmware's gravity estimate changes.

1. With the bridge running: zero the torque sensors at candle, then move to a bent pose with the wrist out to the side.
2. Stop the bridge (one USB session at a time). The arm stays in position mode throughout.
3. Record at that pose. This appends one line per pose and restores the payload to 0.55 kg afterwards:
   ```
   python3 ~/sandbox/src/gen2_torque_control/tools/payload_frame_probe.py record payload_probe.jsonl
   ```
4. Repeat at 4 or more poses where the tool axis points different ways. One bent pose at three joint-7 angles 90° apart, plus one with the tool tilted, works.
5. Fit (offline, needs pinocchio):
   ```
   python3 ~/sandbox/src/gen2_torque_control/tools/payload_frame_probe.py analyze payload_probe.jsonl
   ```
   - Reports the payload frame's origin and axes in `j2s7s300_link_7` (stock Kinova URDF by default).
   - Checks that the response is linear and which torque sign the firmware uses.
   - Compares the payload-0 estimate against the URDF with and without its 0.99 kg hand.
   - Checks that a negative z offset (`[1,0,0,-0.1]`) behaves like a positive one. Logs from before that test payload existed skip this check.
6. Fit the payload for the real gripper, from the same logs:
   ```
   python3 ~/sandbox/src/gen2_torque_control/tools/payload_frame_probe.py fit-payload payload_probe.jsonl --validate heldout.jsonl
   ```
   - At each pose, measured torque minus the payload-0 estimate is the torque the payload has to supply. The tool fits `[m, 0, 0, cz]` in `j2s7s300_end_effector`, which `analyze` found is the payload frame on arm -0.
   - It scores the fit against `--compare` payloads (default 0.55 kg, the bridge's current default) and against the best mass with the CoM at the frame origin.
   - `--validate` scores every candidate on poses the fit never saw. Record those poses into a separate log.
   - This only works if the torque sensors were zeroed at candle before recording.
   - On arm -0 (5 poses, 2026-11-11), the fit was `[0.56, 0, 0, -0.16]`, which puts the extra mass at `link_7`. Before making it the default, check it on held-out poses and in a torque-mode drift test.

## Joint sweep (position mode)

`tools/joint_sweep.py` steps one joint through a range of angles while the bridge runs. At each stop it averages measured torque (`joint_states_lowlevel` effort) and the firmware's estimate (`firmware_gravity_torque`). It writes a CSV and prints measured minus estimate.

- It refuses to start, and stops, if the bridge reports `ENABLED`. It never uses torque mode.
- Before moving, it checks the whole planned motion against the joint limits, against a minimum height above the base mount (`--min-height`, 0.10 m), and against clearance from the base column (`--min-base-radius`, 0.15 m). It doesn't check anything else around the arm.
- Ctrl-C aborts the current move.
- By default it sweeps joint 4 from 60° to 300° and back, in 10° steps, with joint 4's axis vertical. Use `--dry-run` to check the plan against the arm's current pose without moving.

```
python3 ~/sandbox/src/gen2_torque_control/tools/joint_sweep.py j4_sweep_flat.csv --dry-run
python3 ~/sandbox/src/gen2_torque_control/tools/joint_sweep.py j4_sweep_flat.csv
```

### Pose-list sweeps (gravity-model data)

`tools/make_pose_list.py` generates a CSV of varied random poses, with joint 1 fixed. Every pose, and the path to it, passes the same pre-flight as the sweep: height, base-column clearance, upper-arm clearance (`--min-self-clearance`, 0.15 m) and joint limits. The list:
- starts and ends at candle, to catch sensor drift
- marks every 4th pose `holdout`
- revisits two poses at the end, to check repeatability
- reports how well the poses excite the gravity model: rank and condition number of pinocchio's gravity regressor. 12 is the most gravity can show on this arm with joint 1 fixed.

`joint_sweep.py --poses FILE` then visits the poses in order:

```
python3 ~/sandbox/src/gen2_torque_control/tools/make_pose_list.py gravity_poses_s1.csv --seed 1
python3 ~/sandbox/src/gen2_torque_control/tools/joint_sweep.py gravity_s1.csv --poses gravity_poses_s1.csv --settle-sec 3 --dry-run
python3 ~/sandbox/src/gen2_torque_control/tools/joint_sweep.py gravity_s1.csv --poses gravity_poses_s1.csv --settle-sec 3
```

Zero the torque sensors at candle first: their zero shifts between days.

## Torque correction tables

Joints 1, 3 and 4 on arm -0 have a torque-sensor error that depends on the joint's own angle: a ripple that repeats every 90° and doesn't change with load (found with `joint_sweep.py`, 2026-11-11/12). It's about ±1.2 N·m on joint 4, −0.9..+0.65 N·m on joint 3 and −0.56..+0.41 N·m on joint 1. Joint 1's pattern is less regular than the others' 90° repeat. In torque mode the firmware drives the *sensor reading* to the gravity estimate plus the command. The joint therefore receives the opposite of that error as real torque. At joint 4 that's enough to swing the forearm by itself.

The bridge can add a per-joint, angle-indexed offset to the command in torque mode to cancel it:

- `torque_correction_file`: a path, or a file name in this package's `config/`. `''` (the default) means no correction.
  - `config/ripple_arm0.csv` holds arm -0's tables:
    - joint 4 covers 60–325° (swept with its axis vertical; 300–325° added 2026-11-20 after joint 4 was found creeping to ~327° in torque mode) and fades to zero within 10° outside that range;
    - joint 3 covers the full turn (swept at candle, where its axis is vertical) and wraps from 350° back to 0°;
    - joint 1 likewise covers the full turn at candle. Its ripple is smaller (−0.56..+0.41 N·m) and less regular.
  - On the `gravity_s1` pose list's held-out poses, the tables bring the error on joints 3 and 4 down to about 0.2 N·m.
- `torque_correction_scale` (0..1.5, default 1.0): multiplies every offset. Use 0.5 for a cautious first test; 0 turns it off.
- `gen2_torque_control/torque_correction` (`JointState` effort) publishes the correction for the current pose at the feedback rate, whether or not torque mode is on. The bridge adds it to the command only while enabled, before the torque limits are applied.

```
ros2 launch gen2_torque_control gen2_torque_control.launch.py \
    gravity_payload:="[0.56, 0.0, 0.0, -0.159]" \
    torque_correction_file:=ripple_arm0.csv torque_correction_scale:=0.5
```

To build a table from a sweep:
```
python3 tools/make_correction_table.py j4_sweep_flat.csv config/ripple_arm0.csv --also j4_sweep_flat_high.csv --also j3_sweep_candle.csv --also j1_sweep_candle.csv --note "..."
```
A second sweep of the same joint (here `j4_sweep_flat_high.csv`, 290–325°) extends its range. It must use the same base pose, and where two sweeps share a stop the tool prints both offsets and averages them.
Sweep where the joint carries little gravity load, so the table holds the sensor error rather than a gravity-model error. For joint 4 that's `joint_sweep.py`'s default pose. For the continuous joints (1, 3, 5, 7) it's candle, where their axes are vertical. Rebuild the package after changing `config/`, since tables are installed into the package's share directory.

## Gravity correction (no firmware changes)

The firmware's `OPTIMAL` gravity model on arm -0 is off by up to about 1 N·m on joints 2–4. Its parameters can't be read back, and writing new ones is permanent. So instead of changing it, the bridge can add a correction in torque mode:

```
c(q) = Y(q) · θ + offsets
```

- `Y(q)` is pinocchio's gravity regressor for `config/gen2_kinova_flat.urdf` (a copy of springcontroller's stock j2s7s300 URDF; only its kinematics are used).
- θ and the offsets are fitted to *measured − ripple correction − firmware estimate* over a pose-list sweep.

On the `gravity_s1` held-out poses this takes joints 2–6 from 1.10 / 0.35 / 0.51 / 0.07 / 0.14 N·m (firmware model + ripple tables) to 0.23 / 0.21 / 0.27 / 0.08 / 0.06 N·m.

Parameters, both off by default:
- `gravity_correction_file`: a path, or a file name in `config/` (`gravity_correction_arm0.json`).
- `gravity_correction_scale` (0..1.5): 0.5 for a cautious first test.
- `gen2_torque_control/gravity_correction` publishes the correction for the current pose.

**It's only right under the conditions it was fitted for:**
- The firmware's gravity model is unchanged (`gravity_type: unchanged`).
- The bridge enables with the same `gravity_payload` the file was fitted for. The bridge **refuses to start** otherwise.
- The torque sensors were zeroed at candle in the same session. The fitted per-joint offsets assume it; `--no-offsets` drops them.

To fit or refit it:
```
python3 tools/fit_gravity_correction.py config/gravity_correction_arm0.json gravity_s1.csv \
    --payload 0.56 0 0 -0.159 --recorded-payload KG 0 0 CZ [--recorded-payload-checked]
```
- `--payload` is the payload you'll enable with.
- `--recorded-payload` is the payload the firmware *actually* held while the sweep was recorded. The sweep's CSV header only says what `joint_sweep.py` was told, so the tool doesn't trust it.
- A mass on the payload frame's z axis lies within the same model, so the tool converts between the two payloads exactly.

To find the recorded payload: go to a sweep pose where the payload makes a big difference (for `gravity_s1`, pose 15), run `payload_frame_probe.py record` there, then:
```
python3 tools/infer_recorded_payload.py gravity_s1.csv payload_check.jsonl
```
It prints the payload and the refit command. Until a file has been fitted with `--recorded-payload-checked`, the bridge logs that it is provisional.

The fit is constrained at candle: right after `zero_torque_sensors` every sensor reads 0 there, so the correction at candle is set to exactly −ripple − the firmware's candle estimate (read from the sweeps' candle stops). Without it nothing pins joint 2's offset, since it carries almost no gravity at candle, and on 2026-11-24 the correction pushed joint 2 about 0.6 N·m and tipped the arm about 20° off candle. `--no-candle-constraint` turns it off.

## Drop-out rate test

The firmware sometimes leaves torque mode on its own (`The arm left torque mode on its own … GetTrajectoryTorqueMode = 0`), even with the arm still. On arm -0 at a fixed pose and fixed settings, the times varied from 4 to more than 80 s. So compare settings by **rate**, not by a single hold.

`tools/dropout_test.py` is its own command source: it streams zero torques, so don't run another publisher. It:
- enables torque mode and records each drop-out with its reason (firmware or watchdog, read from the bridge's `/rosout`),
- re-enables after each drop-out, but only once the arm has been still for 2 s and is within 2° of where it started,
- stops after `--duration` seconds of torque-on time (default 120), after `--max-reenables`, or on Ctrl-C, always disabling first,
- disables and stops if a joint moves faster than 20°/s or strays more than 15° from the start pose,
- appends every drop-out and a per-run summary to `dropouts.csv`, with the actuator temperatures at each drop-out and at the start and end of the run (from `gen2_torque_control/diagnostics`).

Launch the bridge with `auto_reenable_per_min:=0`; the test refuses to run otherwise, since the bridge's own re-enables would fight its own. Pass `--log` with an absolute path, or the CSV lands wherever you run it from.

```
ros2 launch gen2_torque_control gen2_torque_control.launch.py auto_reenable_per_min:=0 torque_robot_protection:=0
python3 tools/dropout_test.py --label prot0_hold6 --log ~/sandbox/src/gen2_torque_control/dropouts.csv
```

## API-only hold test (no ROS)

Kinova support asked whether the drop-outs happen without our ROS 2 package. `tools/api_hold_test.py` holds the arm in torque mode through Kinova's API alone, using the same switch sequence as the bridge (`torque_switch.py`). It polls `GetTrajectoryTorqueMode` every 0.1 s, so every drop gets an exact time, with no need to push the arm to check. `--stream` picks one of two modes:

- `none`: like Kinova's Torque Console. It sets the payload and safety factor, switches to torque mode, and sends no torque commands.
- `zero`: like the bridge. It streams zero torques at 100 Hz and reads position, velocity and torque every tick. No ripple or gravity corrections are added.

If `none` drops at about the bridge's rate (0.3–0.5 per minute at pose 6), the firmware drops out on its own. If only `zero` drops, our command stream is the trigger.

Stop `gen2_torque_node`, springcontroller and the Development Center or Torque Console first: the SDK allows one USB session at a time. Zero the torque sensors at candle, move to the test pose, then:

```
python3 tools/api_hold_test.py --stream none --duration 600
python3 tools/api_hold_test.py --stream zero --duration 600
```

- The payload defaults to the launch file's `[0.56, 0, 0, -0.159]`. Without a payload the firmware refuses torque mode within a fraction of a second. The Torque Console does this too, silently.
- The safety rules are the same as `dropout_test.py`. It re-enables only once the arm has been still for 2 s and is within 2° of the start pose. It switches to position mode and stops if a joint moves faster than 20°/s or strays more than 15°. It stops after 20 re-enables, at the end of `--duration`, or on Ctrl-C.
- A drop within 1 s of enabling counts as a refusal, not a drop-out. Three refusals in a row stop the test.
- With `--stream none`, the firmware's command-inactivity setting applies. If every enable drops within about 0.25 s, the firmware's setting is "back to position mode". Try `--inactivity-type 1`.
- `--extra gravity,current,mismatch` (or `all`) adds the SDK reads the bridge makes that the plain hold doesn't: `GetAngularTorqueGravityEstimation` at 10 Hz, `GetAngularCurrent` at 1 Hz, and the 5-sample enable check before each switch. On 2026-12-07 at one pose, `none` and `zero` gave 0 drops in 10 minutes each, while the bridge (bare: no corrections, no gripper) dropped at about 3 per minute. These extras are the remaining differences.
- Even with `--extra all`, 205 s gave 0 drops. But every run up to then slept a full tick *after* each pass, so the loop ran below 100 Hz by however long the SDK calls took. `--timing fixed` (now the default) keeps a true 100 Hz schedule like the bridge's. `--timing after-work` reproduces the old runs. Progress lines and the summary report the loop rate in torque mode, the longest gap and the late ticks.
- **2026-12-09, cold arm, same pose:** `--timing fixed` (99.8 Hz) dropped at 47 s; `--timing after-work` (which turned out to run at 54.3 Hz) had 0 drops in 300 s. The loop rate is the trigger, not ROS. One pass (send plus 3 reads) takes about 8.4 ms, so at 100 Hz the USB link is about 85% busy. `--rate-hz` and `--read-every N` (read joints only every Nth pass, commands still every pass) split command rate from USB load.
- **Result (2026-12-09, same pose, no ROS):** 100 Hz dropped at 47 s, and dropped at 84 s even with reads cut to every 5th pass. A steady 50 Hz gave 0 drops in 300 s, as did the uneven 54 Hz loop. **The firmware drops out with torque commands at 100 Hz, not at 50 Hz.** The lead-up of the 84 s drop shows the arm completely still for 3 s, so drift is not a precursor. The bridge's rate is the launch argument `control_rate_hz`, now 50 by default. springcontroller's stability model keeps 60/5 to 150/10 stable at 50 Hz, but 200/10 becomes unstable.
- **Confirmed through the bridge (2026-12-09):** `control_rate_hz:=50.0` with its defaults (gripper on, both corrections on) gave 0 drops in 300 s of `dropout_test.py`. At 100 Hz the same pose dropped within 20 s, and at about 3.4 per minute with the gripper and corrections off.
- At each drop it also records the lead-up from the last 3 s of joint samples: the pose 2, 1 and 0.5 s before, each joint's drift and top speed, and the torque sensors (in `zero`). It prints the firmware status at the start, to compare with the status at the drop. On 2026-12-09 the first drop with no ROS (true 100 Hz zeros, cold arm) came 47 s in, after joint 7 had drifted 13° and joint 2 about 6° with no fast motion.
- At each drop it prints, and appends to `dropouts.csv`, the joint angles, temperatures and the firmware's status flags, read before switching back to position mode. The labels are `api_none` and `api_zero`.

## Open issue: random torque drop-outs

On arm -0 the firmware leaves torque mode on its own (`GetTrajectoryTorqueMode = 0`) at random times, with the arm still and our commands arriving on time. The cause is unknown. Until it's found, the bridge re-enables automatically (`auto_reenable_per_min`, below), and each drop costs a sag of about 0.5° on joint 2 while the arm is in position mode.

Each drop-out message gives the actuator temperatures and the joint angles at detection and at the last check still in torque mode (up to 0.1 s earlier). A warning 2 s later gives where the arm ended up and its largest joint change: usually 0.5–1° on joint 2, but on 2026-12-01 the arm fell several inches.

There are two kinds of drop-out, and only one of them is open:
- **Enable refusals (understood, handled).** Torque drops within about 0.1 s of enabling because a joint's sensor is about 2 N·m or more from the firmware's gravity estimate, mostly joint 4 near its ripple trough at about 327°. With the fitted payload this is rare, and `enable_mismatch_limit_nm` refuses those enables with a message instead. The firmware's cut-off is fuzzy: one enable at 1.64 N·m on joint 2 dropped once.
- **Random drop-outs while running (open).** At pose 6 (156 153 260 229 337 164 299°) the rate is about 0.3–0.5 per minute, with intervals from a few seconds to several minutes that look random.

Ruled out (tests 2026-11-13 to 11-24; data in `dropouts.csv`, gitignored):
- **Our command stream:** no gaps (ticks ≤ 18 ms against the 250 ms timeout), and the bridge's watchdog never fires.
- **`torque_robot_protection`:** default, 0, 1 and 2 all gave 0.4–0.5 per minute over 10-minute runs.
- **Temperature:** 0.3 per minute cold (24 °C), 0.1 warm, 0.36 with joint 2 at 51 °C.
- **Distance to joint limits or speed:** in 87 minutes of bags, 60 running drops at about 0.7 per minute, with no dependence on either. Limit-related drops were the enable refusals above.
- **Our corrections:** drops happen with or without the ripple and gravity corrections. Joint 4 at 300° against 320°, with ripple corrections of −0.22 and −1.56 N·m, gave 4 and 2 drops in 2 minutes.
- **A fixed sensor-versus-model threshold while running:** before drops, large torque errors are about 4 times more common than normal, but two thirds of drops have none, and errors over 2.5 N·m happen in about 9% of normal half-second windows with no drop.

Not yet tried:
- whether the rate depends on pose (only pose 6 has been tested carefully);
- the firmware version, or Kinova support (asked 2026-12; `tools/api_hold_test.py` answers their "without your ROS package?" question);
- reading the firmware's own error log and status flags at each drop. The bridge now logs them (see "Firmware diagnostics" above), but no drop has been captured with them yet.

`~/gen2_bags_analysis/` has the bag analyses: `events.py`, `analyze.py`, `tracking_error.py` and `temp_resid.py`.

## Tests

```
python3 -m pytest test/test_controller.py test/test_kinova_sdk_layout.py test/test_lib_lookup.py test/test_torque_switch.py test/test_robotiq_2f.py
```

These run against a fake SDK, with no arm and no ROS graph. The layout test
compares the ctypes struct sizes against `sizeof()` from the real headers.
