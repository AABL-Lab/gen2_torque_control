#!/usr/bin/env bash
# Run Kinova's Development Center from the kinova-devcenter image, with the
# arm's USB and this X display passed through.
#   ./devcenter.sh            # Development Center GUI
#   ./devcenter.sh bash       # a shell in the container instead
#
# Stop gen2_torque_node (and anything else using the arm) first -- the SDK
# allows one USB session at a time.
set -euo pipefail

DOCKER="${DOCKER:-docker}"

# Let only this user's processes (the container runs as the same uid) open
# the X display; revoked again on exit.
xhost "+SI:localuser:$(id -un)" >/dev/null
trap 'xhost "-SI:localuser:$(id -un)" >/dev/null' EXIT

# USB: bind-mount the whole bus plus a cgroup rule for USB character devices
# (major 189) rather than --device on one node -- the arm reboots during a
# firmware update and comes back as a new device node, which a single
# --device would lose mid-flash. Device permissions come from the host's
# /etc/udev/rules.d/10-kinova-arm.rules (MODE 666).
#
# --network none: the Development Center doesn't need the network for USB
# configuration or firmware updates.
#
# LIBGL_ALWAYS_SOFTWARE / machine-id: the container has no GPU (/dev/dri)
# and no machine-id; without these Mesa first tries and fails the host's
# i915/iris drivers and D-Bus complains, before Development Center starts.
$DOCKER run --rm -it \
    --name kinova-devcenter \
    --user "$(id -u):$(id -g)" \
    --network none \
    -e DISPLAY="$DISPLAY" \
    -e QT_X11_NO_MITSHM=1 \
    -e LIBGL_ALWAYS_SOFTWARE=1 \
    -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
    -v /etc/machine-id:/etc/machine-id:ro \
    -v /dev/bus/usb:/dev/bus/usb \
    --device-cgroup-rule='c 189:* rmw' \
    -v "$HOME/Downloads:/firmware:ro" \
    kinova-devcenter:1.5.1 "$@"
