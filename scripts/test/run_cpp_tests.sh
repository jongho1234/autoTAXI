#!/usr/bin/env bash
# C++ tests: the RViz passenger panel and the modified lane change module.
# No CARLA, GPU or running session. Builds in a temporary container.
set -euo pipefail
ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
IMAGE="${AUTOWARE_IMAGE:-self-driving-car/autoware-carla:1.9.0-readyfix}"
exec docker run --rm --network none -e HOME=/tmp --entrypoint bash \
  -v "$ROOT_DIR/rviz_interactive_control:/src/rviz_interactive_control:ro" \
  -v "$ROOT_DIR/third_party/v4_overlays/bpp-lane-speed:/src/bpp-lane-speed:ro" \
  "$IMAGE" -c '
    set -eo pipefail
    source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash
    mkdir -p /tmp/ws; cd /tmp/ws
    MAKEFLAGS=-j2 colcon build --base-paths /src --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
    source install/setup.bash
    status=0
    # Lint checks are left out: one of them downloads a schema.
    colcon test --base-paths /src --event-handlers console_direct+ --return-code-on-test-failure \
      --ctest-args -LE linter || status=$?
    colcon test-result --verbose | tail -n 30
    exit $status'
