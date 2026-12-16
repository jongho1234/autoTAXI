#!/usr/bin/env bash
# Start/stop the optional perception experiments inside a live interactive session.
set -Eeuo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
STATE_FILE="$ROOT_DIR/logs/interactive-persistent-current/state.env"
ACTION="${1:-status}"

load_session() {
  [[ -f "$STATE_FILE" ]] || {
    echo "No interactive session state. Start it with ./scripts/run/interactive_demo.sh start" >&2
    exit 1
  }
  # shellcheck disable=SC1090
  source "$STATE_FILE"
  [[ "$(docker inspect -f '{{.State.Running}}' "$INTERACTIVE_AW_CONTAINER" 2>/dev/null || true)" == true ]] || {
    echo "Autoware container is not running: $INTERACTIVE_AW_CONTAINER" >&2
    exit 1
  }
}

case "$ACTION" in
  start)
    load_session
    docker exec "$INTERACTIVE_AW_CONTAINER" mkdir -p /interactive_logs/experimental-perception
    docker exec "$INTERACTIVE_AW_CONTAINER" python3 \
      /project/scripts/run/ensure_yolov5s_model.py \
      --output /interactive_logs/experimental-perception/models/yolov5s.onnx
    if ! docker exec "$INTERACTIVE_AW_CONTAINER" env \
      PYTHONPATH=/interactive_logs/experimental-perception/python \
      python3 -c 'import onnxruntime' >/dev/null 2>&1; then
      docker exec "$INTERACTIVE_AW_CONTAINER" python3 -m pip install \
        --break-system-packages --target /interactive_logs/experimental-perception/python \
        'numpy<2' 'onnxruntime==1.30.0'
    fi
    if docker exec "$INTERACTIVE_AW_CONTAINER" pgrep -af \
      '[r]os2 launch /project/launch/experimental_perception.launch.py' >/dev/null; then
      echo "Experimental perception already running in $INTERACTIVE_AW_CONTAINER"
      exit 0
    fi
    docker exec -d "$INTERACTIVE_AW_CONTAINER" bash -lc \
      'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; export PYTHONPATH=/interactive_logs/experimental-perception/python:${PYTHONPATH:-}; exec ros2 launch /project/launch/experimental_perception.launch.py model_path:=/interactive_logs/experimental-perception/models/yolov5s.onnx > /interactive_logs/experimental-perception/launch.log 2>&1'
    for _ in {1..20}; do
      if docker exec "$INTERACTIVE_AW_CONTAINER" pgrep -af \
        '[r]os2 launch /project/launch/experimental_perception.launch.py' >/dev/null; then
        echo "Experimental perception STARTED (Autoware and CARLA processes unchanged)."
        echo "Logs: $INTERACTIVE_LOG_DIR/experimental-perception/"
        exit 0
      fi
      sleep 0.5
    done
    docker exec "$INTERACTIVE_AW_CONTAINER" tail -80 \
      /interactive_logs/experimental-perception/launch.log >&2 || true
    echo "Could not start experimental perception." >&2
    exit 1
    ;;
  stop)
    load_session
    docker exec "$INTERACTIVE_AW_CONTAINER" pkill -INT -f \
      '[r]os2 launch /project/launch/experimental_perception.launch.py' || true
    echo "Experimental perception stop requested; Autoware and CARLA were not stopped."
    ;;
  status)
    load_session
    docker exec "$INTERACTIVE_AW_CONTAINER" pgrep -af \
      'experimental_(pedestrian|traffic_light)_baseline|[r]os2 launch /project/launch/experimental_perception.launch.py' || true
    ;;
  *)
    echo "Usage: $0 {start|status|stop}" >&2
    exit 2
    ;;
esac
