#!/usr/bin/env bash
# RViz-selected Town01 start/goal mode. The verified baseline is intentionally separate.
set -Eeuo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

# Persistent Autoware/RViz is the default interactive UX.  Keep the original
# restart-based implementation below as an explicit compatibility fallback.
if [[ "${INTERACTIVE_LEGACY_RESTART:-0}" != "1" ]]; then
  export INTERACTIVE_ENTRYPOINT="./scripts/run/interactive_demo.sh"
  exec "$ROOT_DIR/scripts/run/interactive_persistent_demo.sh" "$@"
fi

LOG_ROOT="$ROOT_DIR/logs"
CURRENT_LINK="$LOG_ROOT/interactive-demo-current"
CARLA_CONTAINER_DEFAULT="carla_0915"
AUTOWARE_IMAGE="self-driving-car/autoware-carla:1.9.0-bootstrap"
MAP_ROOT="${AUTOWARE_MAP_ROOT:-$HOME/autoware_data/maps}"
ROS_DOMAIN_ID_VALUE="${INTERACTIVE_ROS_DOMAIN_ID:-37}"
XAUTHORITY_PATH="${XAUTHORITY:-$HOME/.Xauthority}"
PREVIEW_SPAWN="229.781677,2.020112,0.3,0,0,0"
CURRENT_ACTION="initialization"
LOG_DIR=""
AW_CONTAINER=""
CARLA_CONTAINER=""
INTERACTIVE_PHASE=""
case "${INTERACTIVE_SAME_GOAL_LANE_CHANGE_FALLBACK:-1}" in
  1) SAME_GOAL_LC_FALLBACK_ARGS="" ;;
  0) SAME_GOAL_LC_FALLBACK_ARGS="--disable-same-goal-lane-change-fallback" ;;
  *) echo "INTERACTIVE_SAME_GOAL_LANE_CHANGE_FALLBACK must be 0 or 1" >&2; exit 2 ;;
esac
INTERACTIVE_SPAWN_POINT=""
INTERACTIVE_START_X=""
INTERACTIVE_START_Y=""
INTERACTIVE_START_ISO=""

usage() {
  cat <<'EOF'
Usage: ./scripts/run/interactive_demo.sh {start|apply|status|drive|stop}

Preferred GUI workflow: start once, then select Start / Goal in RViz and use
the RViz "Interactive Driving" panel for Apply, Drive, and session Stop.

  start   Start Town01 preview and RViz; then select start with "2D Pose Estimate"
  apply   Validate the selected start and respawn Ego there without teleporting it
  status  Show selection, validation, CARLA, and Autoware state
  drive   Check localization/route/trajectory, then request Autoware autonomous mode
  stop    Request STOP and cleanly stop this interactive session

RViz sequence:
  1. Click "2D Pose Estimate", click a driving lane, and drag the start heading.
  2. Run this script with apply.
  3. Click "2D Goal Pose" (or "2D Rough Goal Pose") and drag the arrival heading.
  4. Check status, then run drive.

The preview Ego is only for displaying the proven stack. It is destroyed and
re-created by the bridge during apply; it is never teleported by /initialpose.
EOF
}

die() {
  echo "ERROR: $*" >&2
  [[ -n "$LOG_DIR" ]] && echo "Logs: $LOG_DIR" >&2
  exit 1
}

require_command() {
  command -v "$1" >/dev/null 2>&1 || die "Required command is missing: $1"
}

container_running() {
  [[ "$(docker inspect -f '{{.State.Running}}' "$1" 2>/dev/null || true)" == "true" ]]
}

load_state() {
  [[ -e "$CURRENT_LINK/state.env" ]] || die "No interactive state. Run: $0 start"
  # Generated locally by write_state with shell-escaped values.
  # shellcheck disable=SC1090
  source "$CURRENT_LINK/state.env"
  LOG_DIR="$INTERACTIVE_LOG_DIR"
  AW_CONTAINER="$INTERACTIVE_AW_CONTAINER"
  CARLA_CONTAINER="$INTERACTIVE_CARLA_CONTAINER"
}

write_state() {
  cat >"$LOG_DIR/state.env" <<EOF
INTERACTIVE_LOG_DIR=$(printf '%q' "$LOG_DIR")
INTERACTIVE_AW_CONTAINER=$(printf '%q' "$AW_CONTAINER")
INTERACTIVE_CARLA_CONTAINER=$(printf '%q' "$CARLA_CONTAINER")
INTERACTIVE_CARLA_STARTED=1
INTERACTIVE_ROS_DOMAIN_ID=$(printf '%q' "$ROS_DOMAIN_ID_VALUE")
INTERACTIVE_START_ISO=$(printf '%q' "$INTERACTIVE_START_ISO")
INTERACTIVE_PHASE=$(printf '%q' "$INTERACTIVE_PHASE")
INTERACTIVE_SPAWN_POINT=$(printf '%q' "$INTERACTIVE_SPAWN_POINT")
INTERACTIVE_START_X=$(printf '%q' "$INTERACTIVE_START_X")
INTERACTIVE_START_Y=$(printf '%q' "$INTERACTIVE_START_Y")
EOF
  ln -sfn "$(basename "$LOG_DIR")" "$CURRENT_LINK"
}

ros_exec() {
  docker exec "$AW_CONTAINER" bash -lc \
    "source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; $*"
}

wait_for_log() {
  local file="$1" pattern="$2" timeout="$3"
  local deadline=$((SECONDS + timeout))
  while (( SECONDS < deadline )); do
    docker exec "$AW_CONTAINER" grep -Fq "$pattern" "$file" 2>/dev/null && return 0
    container_running "$AW_CONTAINER" || return 1
    sleep 1
  done
  return 1
}

wait_for_stable_process() {
  local pattern="$1" timeout="$2" stable_needed="$3"
  local deadline=$((SECONDS + timeout))
  local pid="" previous="" stable=0
  while (( SECONDS < deadline )); do
    pid="$(docker exec "$AW_CONTAINER" pgrep -of "$pattern" 2>/dev/null || true)"
    if [[ -n "$pid" && "$pid" == "$previous" ]]; then
      ((stable += 1))
      (( stable >= stable_needed )) && return 0
    else
      previous="$pid"
      stable=0
    fi
    sleep 1
  done
  return 1
}

find_conflicting_tick_owner() {
  local container output
  while IFS= read -r container; do
    [[ -n "$container" ]] || continue
    output="$(docker top "$container" -eo args 2>/dev/null | \
      grep -E 'autoware_carla_interface(\.launch\.xml)?|town01_(normal|interactive)_mission\.launch\.xml' || true)"
    if [[ -n "$output" ]]; then
      echo "Container $container has a bridge or Autoware launch:" >&2
      echo "$output" >&2
      return 0
    fi
  done < <(docker ps --format '{{.Names}}')
  return 1
}

preflight() {
  require_command docker
  require_command jq
  require_command ss
  [[ -r "$XAUTHORITY_PATH" ]] || die "RViz needs readable Xauthority: $XAUTHORITY_PATH"
  [[ -S /tmp/.X11-unix/X1 ]] || die "X display :1 is unavailable"
  [[ -f "$MAP_ROOT/Town01/lanelet2_map.osm" ]] || die "Town01 map is missing"
  [[ -f "$ROOT_DIR/launch/town01_interactive_mission.launch.xml" ]] || die "Interactive launch missing"
  [[ -f "$ROOT_DIR/scripts/run/interactive_pose_manager.py" ]] || die "Pose manager missing"
  docker image inspect "$AUTOWARE_IMAGE" >/dev/null 2>&1 || die "Image missing: $AUTOWARE_IMAGE"
  docker container inspect "$CARLA_CONTAINER_DEFAULT" >/dev/null 2>&1 || die "CARLA container missing"
  [[ "$(docker inspect -f '{{.Config.Image}}' "$CARLA_CONTAINER_DEFAULT")" == "carlasim/carla:0.9.15" ]] || \
    die "$CARLA_CONTAINER_DEFAULT is not CARLA 0.9.15"
  container_running "$CARLA_CONTAINER_DEFAULT" && die "$CARLA_CONTAINER_DEFAULT is already running"
  find_conflicting_tick_owner && die "Refusing to start a second bridge/tick owner"
  if ss -ltn | grep -Eq '[:.]2000[[:space:]]'; then
    die "TCP port 2000 is already in use"
  fi
}

sync_logs() {
  [[ -n "$LOG_DIR" && -d "$LOG_DIR" && -n "$AW_CONTAINER" ]] || return 0
  docker inspect "$AW_CONTAINER" >/dev/null 2>&1 || return 0
  local source_file target temporary
  for source_file in \
    /tmp/interactive-preview-bridge.log \
    /tmp/interactive-active-bridge.log \
    /tmp/interactive-preview-autoware.log \
    /tmp/interactive-active-autoware.log \
    /tmp/interactive-preview-camera.log \
    /tmp/interactive-active-camera.log \
    /tmp/interactive-preview-manager.log \
    /tmp/interactive-active-manager.log; do
    target="$LOG_DIR/$(basename "$source_file")"
    temporary="$target.tmp.$$"
    if docker cp "$AW_CONTAINER:$source_file" "$temporary" >/dev/null 2>&1; then
      mv "$temporary" "$target"
    else
      rm -f "$temporary"
    fi
  done
  docker inspect "$AW_CONTAINER" >"$LOG_DIR/autoware-container-inspect.json" 2>/dev/null || true
  if [[ -n "$CARLA_CONTAINER" ]]; then
    docker logs --since "$INTERACTIVE_START_ISO" "$CARLA_CONTAINER" >"$LOG_DIR/carla.log" 2>&1 || true
  fi
}

show_failure() {
  local exit_code=$?
  set +e
  sync_logs
  echo "Interactive demo failed during: $CURRENT_ACTION" >&2
  echo "Inspect with: $0 status" >&2
  echo "Stop cleanly with: $0 stop" >&2
  exit "$exit_code"
}

start_bridge() {
  local phase="$1" spawn="$2"
  docker exec -d "$AW_CONTAINER" bash -lc \
    "source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; exec ros2 launch autoware_carla_interface autoware_carla_interface.launch.xml host:=127.0.0.1 port:=2000 map_path:=/home/aw/autoware_map/Town01 vehicle_model:=sample_vehicle use_light_weight_sensor_mapping:=True use_e2e_planning:=false spawn_point:=\"$spawn\" > /tmp/interactive-$phase-bridge.log 2>&1"
  wait_for_log "/tmp/interactive-$phase-bridge.log" "[CARLA READY] WORLD READY: PASS" 150
}

start_stack() {
  local phase="$1" start_x="$2" start_y="$3" manager_phase="$4"
  docker exec "$AW_CONTAINER" python3 /project/scripts/run/baseline_carla_check.py \
    prepare --timeout 30 --start-x "$start_x" --start-y "$start_y" | \
    tee "$LOG_DIR/$phase-world-prepare.json"
  docker exec -d "$AW_CONTAINER" bash -lc \
    "exec python3 /project/scripts/run/follow_ego_camera.py --distance 8 --height 4 --pitch -15 > /tmp/interactive-$phase-camera.log 2>&1"
  wait_for_log "/tmp/interactive-$phase-camera.log" '"result": "PASS"' 20
  ros_exec "python3 /project/scripts/run/verify_bridge_topics.py" | tee "$LOG_DIR/$phase-bridge-topics.jsonl"
  docker exec -d "$AW_CONTAINER" bash -lc \
    "source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; exec ros2 launch /project/launch/town01_interactive_mission.launch.xml > /tmp/interactive-$phase-autoware.log 2>&1"
  ros_exec "python3 /project/scripts/run/interactive_ros_check.py wait-localization --timeout 240" | \
    tee "$LOG_DIR/$phase-localization-ready.jsonl"
  wait_for_stable_process '(^|/)rviz2([[:space:]]|$)' 60 8
  if docker exec "$AW_CONTAINER" grep -Eq \
    'could not connect to display|no Qt platform plugin could be initialized' \
    "/tmp/interactive-$phase-autoware.log"; then
    return 1
  fi
  docker exec -d "$AW_CONTAINER" bash -lc \
    "source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; exec python3 /project/scripts/run/interactive_pose_manager.py --phase $manager_phase --log-dir /interactive_logs $SAME_GOAL_LC_FALLBACK_ARGS > /tmp/interactive-$phase-manager.log 2>&1"
  wait_for_log "/tmp/interactive-$phase-manager.log" '"event": "manager_started"' 20
}

stop_runtime_processes() {
  local phase="$1"
  set +e
  docker exec "$AW_CONTAINER" pkill -INT -f '^python3 /project/scripts/run/interactive_pose_manager.py' || true
  docker exec "$AW_CONTAINER" pkill -INT -f \
    '/opt/ros/jazzy/bin/ros2 launch /project/launch/town01_interactive_mission.launch.xml' || true
  docker exec "$AW_CONTAINER" pkill -INT -f '^python3 /project/scripts/run/follow_ego_camera.py' || true
  sleep 6
  docker exec "$AW_CONTAINER" pkill -INT -f \
    '/opt/ros/jazzy/bin/ros2 launch autoware_carla_interface autoware_carla_interface.launch.xml' || true
  sleep 6
  if docker exec "$AW_CONTAINER" pgrep -af \
    'interactive_pose_manager.py|town01_interactive_mission.launch.xml|autoware_carla_interface.launch.xml' >"$LOG_DIR/$phase-processes-after-stop.log" 2>&1; then
    echo "Processes still present after graceful stop:" >&2
    cat "$LOG_DIR/$phase-processes-after-stop.log" >&2
    set -e
    return 1
  fi
  set -e
}

start_demo() {
  CURRENT_ACTION="preflight conflict checks"
  preflight
  mkdir -p "$LOG_ROOT"
  local stamp
  stamp="$(date +%Y%m%d-%H%M%S)"
  LOG_DIR="$LOG_ROOT/interactive-demo-$stamp"
  AW_CONTAINER="aw_interactive_demo_$stamp"
  CARLA_CONTAINER="$CARLA_CONTAINER_DEFAULT"
  INTERACTIVE_PHASE="select-start"
  INTERACTIVE_SPAWN_POINT="$PREVIEW_SPAWN"
  INTERACTIVE_START_X="229.781677"
  INTERACTIVE_START_Y="2.020112"
  INTERACTIVE_START_ISO="$(date --iso-8601=seconds)"
  mkdir -p "$LOG_DIR"
  write_state
  trap show_failure ERR

  CURRENT_ACTION="starting CARLA 0.9.15 GUI"
  docker start "$CARLA_CONTAINER" | tee "$LOG_DIR/carla-start.log"

  CURRENT_ACTION="creating isolated Autoware runtime"
  docker run -d --name "$AW_CONTAINER" --gpus all --network host --cap-add NET_ADMIN \
    -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e ROS_DOMAIN_ID="$ROS_DOMAIN_ID_VALUE" \
    -e PYTHONUNBUFFERED=1 -e DISPLAY=:1 -e QT_X11_NO_MITSHM=1 \
    -e XAUTHORITY=/tmp/interactive.Xauthority \
    -v "$ROOT_DIR:/project:ro" \
    -v "$MAP_ROOT:/home/aw/autoware_map:ro" \
    -v "$LOG_DIR:/interactive_logs:rw" \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v "$XAUTHORITY_PATH:/tmp/interactive.Xauthority:ro" \
    "$AUTOWARE_IMAGE" sleep infinity | tee "$LOG_DIR/autoware-container-start.log"

  CURRENT_ACTION="CARLA RPC readiness"
  docker exec "$AW_CONTAINER" python3 /project/scripts/run/baseline_carla_check.py \
    readiness --samples 20 --timeout 120 | tee "$LOG_DIR/carla-readiness.jsonl"
  CURRENT_ACTION="starting preview bridge"
  start_bridge preview "$PREVIEW_SPAWN"
  CURRENT_ACTION="starting preview Autoware and safe RViz"
  start_stack preview "$INTERACTIVE_START_X" "$INTERACTIVE_START_Y" select-start

  sync_logs
  trap - ERR
  touch "$LOG_DIR/START_READY"
  echo
  echo "START PASS — safe start-selection phase"
  echo "In RViz: choose '2D Pose Estimate', click a lane, and drag the heading."
  echo "The tool publishes /interactive/start_pose, not /initialpose."
  echo "Then run: $0 status"
  echo "Then run: $0 apply"
  echo "Logs: $LOG_DIR"
}

apply_start() {
  load_state
  [[ "$INTERACTIVE_PHASE" == "select-start" ]] || die "apply is only valid after start selection"
  container_running "$AW_CONTAINER" || die "Autoware container is not running"
  [[ -f "$LOG_DIR/converted-carla-spawn.json" ]] || \
    die "No valid start selected. Use RViz '2D Pose Estimate', then check status."
  jq -e '.valid == true' "$LOG_DIR/converted-carla-spawn.json" >/dev/null || \
    die "The most recent start selection was invalid; inspect status and select again"
  local spawn start_x start_y
  spawn="$(jq -er '.converted_carla_spawn.spawn_point' "$LOG_DIR/converted-carla-spawn.json")"
  start_x="$(jq -er '.converted_carla_spawn.x' "$LOG_DIR/converted-carla-spawn.json")"
  start_y="$(jq -er '.converted_carla_spawn.y' "$LOG_DIR/converted-carla-spawn.json")"
  trap show_failure ERR
  CURRENT_ACTION="gracefully stopping preview stack and bridge"
  stop_runtime_processes preview
  CURRENT_ACTION="starting bridge at validated selected spawn"
  start_bridge active "$spawn"
  CURRENT_ACTION="starting fresh localization at selected spawn"
  start_stack active "$start_x" "$start_y" active
  INTERACTIVE_PHASE="active"
  INTERACTIVE_SPAWN_POINT="$spawn"
  INTERACTIVE_START_X="$start_x"
  INTERACTIVE_START_Y="$start_y"
  write_state
  sync_logs
  trap - ERR
  touch "$LOG_DIR/START_APPLIED"
  echo
  echo "APPLY PASS — Ego was destroyed/re-created by bridge restart (no teleport)."
  echo "In RViz: choose '2D Goal Pose' or '2D Rough Goal Pose', then drag arrival heading."
  echo "Check: $0 status"
  echo "Drive: $0 drive"
}

status_demo() {
  load_state
  set +e
  echo "Interactive log directory : $LOG_DIR"
  echo "Phase                     : $INTERACTIVE_PHASE"
  echo "CARLA container           : $CARLA_CONTAINER"
  echo "Autoware container        : $AW_CONTAINER"
  echo "ROS domain                : $INTERACTIVE_ROS_DOMAIN_ID"
  echo
  for file in selected-start-pose.json converted-carla-spawn.json selected-goal-pose.json route-response.json last-selection-error.json arrival.json; do
    if [[ -f "$LOG_DIR/$file" ]]; then
      echo "[$file]"
      jq . "$LOG_DIR/$file"
    fi
  done
  if container_running "$AW_CONTAINER"; then
    echo "[CARLA]"
    docker exec "$AW_CONTAINER" python3 /project/scripts/run/baseline_carla_check.py status --timeout 10
    echo "[ROS]"
    ros_exec "python3 /project/scripts/run/interactive_ros_check.py status --timeout 8"
    echo "[Processes]"
    docker exec "$AW_CONTAINER" pgrep -af \
      'interactive_pose_manager.py|town01_interactive_mission.launch.xml|autoware_carla_interface.launch.xml|follow_ego_camera.py|(^|/)rviz2([[:space:]]|$)' || true
  else
    echo "Interactive runtime is not running."
  fi
  sync_logs
  set -e
}

drive_demo() {
  load_state
  local drive_ticket
  drive_ticket="$(ros_exec 'python3 /project/scripts/run/mode_command.py ticket' | tail -n 1)"
  [[ "$drive_ticket" =~ ^[0-9]+$ ]] || die "Invalid shared command ticket"
  [[ "$INTERACTIVE_PHASE" == "active" ]] || die "Run apply before drive"
  container_running "$CARLA_CONTAINER" || die "CARLA is not running"
  container_running "$AW_CONTAINER" || die "Autoware is not running"
  [[ -f "$LOG_DIR/route-response.json" ]] || die "No Goal route response. Select a Goal in RViz."
  jq -e '.success == true' "$LOG_DIR/route-response.json" >/dev/null || \
    die "The Route API rejected the selected Goal; inspect status"
  trap show_failure ERR
  CURRENT_ACTION="checking localization, route SET, trajectory, and autonomous availability"
  ros_exec "python3 /project/scripts/run/interactive_ros_check.py wait-drive-ready --timeout 120" | \
    tee "$LOG_DIR/drive-ready.jsonl"
  CURRENT_ACTION="requesting Autoware autonomous mode"
  ros_exec "python3 /project/scripts/run/mode_command.py drive --ticket $drive_ticket" | \
    tee "$LOG_DIR/autonomous-request.log"
  grep -q 'success=True' "$LOG_DIR/autonomous-request.log"
  CURRENT_ACTION="confirming autonomous control"
  ros_exec "python3 /project/scripts/run/interactive_ros_check.py wait-autonomous --timeout 30" | \
    tee "$LOG_DIR/autonomous-confirmed.jsonl"
  sync_logs
  trap - ERR
  touch "$LOG_DIR/DRIVE_STARTED"
  echo
  echo "DRIVE STARTED — motion commands come from Autoware Planning/Control only."
  echo "The manager logs route, trajectory, mode, and odometry; on ARRIVED it requests STOP."
  echo "Watch: $0 status"
  echo "Finish: $0 stop"
}

stop_demo() {
  load_state
  set +e
  if container_running "$AW_CONTAINER"; then
    if ! ros_exec "python3 /project/scripts/run/mode_command.py stop" \
      >"$LOG_DIR/stop-request.log" 2>&1; then
      echo "STOP unconfirmed; pending requests retained. Runtime left available for diagnosis." >&2
      set -e
      return 1
    fi
    stop_runtime_processes final || true
    sync_logs
    docker stop -t 10 "$AW_CONTAINER" | tee "$LOG_DIR/autoware-container-stop.log"
  fi
  if [[ "${INTERACTIVE_CARLA_STARTED:-1}" == "1" ]] && container_running "$CARLA_CONTAINER"; then
    docker stop -t 15 "$CARLA_CONTAINER" | tee "$LOG_DIR/carla-stop.log"
  fi
  sync_logs
  touch "$LOG_DIR/STOPPED"
  echo "STOP COMPLETE — containers and logs were preserved."
  echo "Logs: $LOG_DIR"
  set -e
}

main() {
  case "${1:-}" in
    start) start_demo ;;
    apply) apply_start ;;
    status) status_demo ;;
    drive) drive_demo ;;
    stop) stop_demo ;;
    -h|--help|help) usage ;;
    *) usage; exit 2 ;;
  esac
}

main "$@"
