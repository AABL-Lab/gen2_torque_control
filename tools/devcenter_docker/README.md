# Kinova Development Center in Docker (Ubuntu 16.04)

Kinova's Gen2 SDK 1.5.1 (Development Center GUI + API 6.1.0) only supports Ubuntu 14.04/16.04. This runs it in a 16.04 container with the arm's USB and your X display passed through. The main use is reflashing the arm's base firmware.

## One-time setup

1. Docker access. Either add yourself to the `docker` group, then log out and back in:
   ```
   sudo usermod -aG docker $USER
   ```
   or prefix the commands below with `DOCKER="sudo docker"`.
2. The host's Kinova udev rule must be installed (it already is): `/etc/udev/rules.d/10-kinova-arm.rules`.
3. Build the image. It reads Kinova's download from `~/Downloads/PS 0000 0009_1.5.1`:
   ```
   ./build.sh
   ```
   The SDK installer runs unattended (`control.qs`) and accepts Kinova's license on your behalf.

## Run

Stop `gen2_torque_node` and anything else using the arm first.

```
./devcenter.sh          # Development Center
./devcenter.sh bash     # a shell inside the container
```

`~/Downloads` is mounted read-only at `/firmware` inside the container, so the firmware file is at `/firmware/KR4451_6.2.11_spherical_7dof.hex`.

## Reflashing the base firmware

1. Arm powered, both USB cables connected, nothing else using it.
2. Development Center → General settings → Firmware update → **Browse** → `/firmware/KR4451_6.2.11_spherical_7dof.hex` → **Update**.
3. Don't unplug or power off the arm until it says it's done.
4. Power-cycle the arm, then check from the host:
   ```
   python3 ~/sandbox/src/gen2_torque_control/tools/set_robot_configuration.py
   ```
   Expect robot type `SPHERICAL_7DOF_SERVICE` and a real joint 7 angle.

## Notes

- USB: the whole `/dev/bus/usb` is mounted, with a cgroup rule for USB devices. The arm reboots during a flash and comes back as a new device node, which passing one `--device` would lose.
- `--network none`: the container has no network.
- The container runs as your uid. `xhost` lets only your user open the display, and that is revoked when `devcenter.sh` exits.
