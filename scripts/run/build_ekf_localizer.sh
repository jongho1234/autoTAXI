#!/usr/bin/env bash
# Rebuild runtime-libs/libautoware_ekf_localizer.so from upstream source and the patch.
# Usage: build_ekf_localizer.sh [OUTPUT_DIR]
set -euo pipefail
ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
IMAGE="${AUTOWARE_IMAGE:-self-driving-car/autoware-carla:1.9.0-readyfix}"
COMMIT=f25f83c632c1984ec276c894c41857d4abc0dad8
EXPECTED=74d95aa6521207d7647f83d9581846dcc32c85e4ad412fd2a7b057130505d3bb
WORK="$(mktemp -d)"
trap 'rm -rf -- "$WORK"' EXIT
OUT="${1:-$WORK/out}"
mkdir -p "$OUT"
OUT="$(realpath -e -- "$OUT")"

git clone --quiet --filter=blob:none --no-checkout \
  https://github.com/autowarefoundation/autoware_core.git "$WORK/core"
git -C "$WORK/core" checkout --quiet "$COMMIT" -- localization/autoware_ekf_localizer
git -C "$WORK/core" apply "$ROOT_DIR/third_party/v4_overlays/ekf-localizer/ekf_localizer.patch"

# The source path is part of the binary, so it must stay /trial/ekf_localizer.
docker run --rm --network none --entrypoint bash \
  -v "$WORK/core/localization/autoware_ekf_localizer:/source:ro" -v "$OUT:/out" \
  -e OWNER="$(id -u):$(id -g)" "$IMAGE" -c '
    set -e
    source /opt/ros/jazzy/setup.bash
    source /opt/autoware/setup.bash
    mkdir -p /trial
    cp -r /source /trial/ekf_localizer
    cd /trial
    colcon --log-base /tmp/log build --base-paths /trial/ekf_localizer \
      --build-base /tmp/build --install-base /tmp/install \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
    install -m 644 "$(find /tmp/install -name libautoware_ekf_localizer.so -print -quit)" /out/
    chown "$OWNER" /out/libautoware_ekf_localizer.so'

actual="$(sha256sum "$OUT/libautoware_ekf_localizer.so" | cut -d" " -f1)"
echo "built:    $actual"
echo "expected: $EXPECTED"
[[ "$actual" == "$EXPECTED" ]] || { echo "Result differs from the shipped library" >&2; exit 1; }
echo "Identical to runtime-libs/libautoware_ekf_localizer.so"
