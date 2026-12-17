#!/usr/bin/env bash
# Unit tests: no CARLA, no GPU, no running session. Uses the Autoware image.
# Usage: run_unit_tests.sh [PYTEST ARGUMENTS]
set -euo pipefail
ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
IMAGE="${AUTOWARE_IMAGE:-self-driving-car/autoware-carla:1.9.0-readyfix}"
DEPS="${UNIT_TEST_DEPS:-$ROOT_DIR/.cache/unit-test-deps}"
if [[ ! -d "$DEPS/shapely" ]]; then
  mkdir -p "$DEPS"
  docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp --entrypoint bash -v "$DEPS:/deps" "$IMAGE" \
    -c 'pip install --quiet --no-deps --target /deps shapely==2.1.2'
fi
(($#)) || set -- tests/unit
# The image has no jq. Tests of the host scripts use the host's jq, or are skipped.
JQ=()
if command -v jq >/dev/null; then
  while read -r file; do JQ+=(-v "$file:$file:ro"); done < <(
    command -v jq; ldd "$(command -v jq)" | awk '/libjq|libonig/ {print $3}')
fi
exec docker run --rm --network none --user "$(id -u):$(id -g)" -e HOME=/tmp --entrypoint bash \
  -v "$ROOT_DIR:/repo:ro" -v "$DEPS:/deps:ro" "${JQ[@]}" -w /repo "$IMAGE" -c '
    source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash
    export PYTHONPATH="/deps:$PYTHONPATH" PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
    exec python3 -m pytest -p no:cacheprovider -q "$@"' _ "$@"
