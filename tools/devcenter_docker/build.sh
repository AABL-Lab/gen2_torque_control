#!/usr/bin/env bash
# Build the kinova-devcenter image from Kinova's SDK 1.5.1 download.
#   ./build.sh [path-to-"PS 0000 0009_1.5.1"]
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
SDK_ROOT="${1:-$HOME/Downloads/PS 0000 0009_1.5.1}"
SRC="$SDK_ROOT/Ubuntu/16_04/64 bits"
DOCKER="${DOCKER:-docker}"   # DOCKER="sudo docker" ./build.sh if you're not in the docker group

for f in KinovaAPI-6.1.0-amd64.deb SDK_GEN2_1_5_1_install64; do
    [[ -f "$SRC/$f" ]] || { echo "missing $SRC/$f" >&2; exit 1; }
done

# Docker can't COPY from a path outside the build context (and this one has
# spaces), so stage the two files next to the Dockerfile.
mkdir -p "$HERE/sdk"
cp "$SRC/KinovaAPI-6.1.0-amd64.deb" "$SRC/SDK_GEN2_1_5_1_install64" "$HERE/sdk/"

$DOCKER build -t kinova-devcenter:1.5.1 "$HERE"
echo "Built kinova-devcenter:1.5.1. Run ./devcenter.sh"
