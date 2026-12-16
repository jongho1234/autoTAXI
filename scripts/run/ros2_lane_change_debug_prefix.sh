#!/usr/bin/env bash
# ros2 launch --launch-prefix wrapper for opt-in BPP lane-change diagnostics.
# It changes logger verbosity only; it does not alter planner parameters/behavior.
set -euo pipefail
if (($# == 0)); then
  echo "usage: $0 executable [args...]" >&2
  exit 64
fi
exec "$@" --ros-args \
  --log-level lane_change.NORMAL:=DEBUG \
  --log-level lane_change.utils:=DEBUG
