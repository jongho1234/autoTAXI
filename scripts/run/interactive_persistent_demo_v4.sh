#!/usr/bin/env bash
# Opt-in persistent Autoware/RViz interactive session. Official baseline is separate.
set -Eeuo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
RUNTIME_SCRIPT_PATH="$(realpath -e -- "${BASH_SOURCE[0]}")"
source "$ROOT_DIR/scripts/run/interactive_session_runtime.sh"
PASSENGER_SIMPLE_ARGS=""
if [[ "${INTERACTIVE_PASSENGER_SIMPLE:-1}" == 1 ]] && python3 -c 'import yaml,sys; sys.exit(0 if yaml.safe_load(open(sys.argv[1]))["virtual_passenger_service"]["enabled"] else 1)' "$ROOT_DIR/config/passenger_virtual_service.yaml"; then
  PASSENGER_SIMPLE_ARGS="--passenger-simple"
fi

LOG_ROOT="$ROOT_DIR/logs"
CURRENT_LINK="$LOG_ROOT/interactive-persistent-current"
CARLA_CONTAINER_DEFAULT="${INTERACTIVE_CARLA_CONTAINER_OVERRIDE:-carla_0915}"
CARLA_NETWORK_MODE=host
if [[ "${INTERACTIVE_ISOLATED_NETWORK:-0}" == 1 ]]; then
  [[ "$CARLA_CONTAINER_DEFAULT" != carla_0915 ]] || {
    echo "An isolated session requires its own CARLA container name" >&2
    exit 1
  }
  CARLA_NETWORK_MODE=bridge
fi
CARLA_STOP_TIMEOUT_SEC=60
# Interactive demonstrations retain the GUI. Bulk validation defaults to the
# camera-free profile validated in Phase22.8; explicit mode always wins.
CARLA_WORKLOAD="${CARLA_WORKLOAD:-interactive}"
case "$CARLA_WORKLOAD" in
  interactive) CARLA_DEFAULT_RENDER_MODE=gui ;;
  validation) CARLA_DEFAULT_RENDER_MODE=no-rendering ;;
  *) echo "CARLA_WORKLOAD must be interactive or validation" >&2; exit 2 ;;
esac
export CARLA_RENDER_MODE="${CARLA_RENDER_MODE:-$CARLA_DEFAULT_RENDER_MODE}"
CARLA_RES_X="${CARLA_RES_X:-640}"
CARLA_RES_Y="${CARLA_RES_Y:-360}"
# UE4.26's Vulkan RHI thread has crashed in FPackedUniformBuffers::Init on
# this host. Keep GUI rendering, but submit RHI work on the render thread.
# This does not change the simulator tick or vehicle/control settings.
CARLA_RHI_THREAD="${CARLA_RHI_THREAD:-0}"
# Serialize deferred/parallel RHI commands too: -norhithread alone still
# crashed in FPackedUniformBuffers during parallel mesh draw on this host.
CARLA_PARALLEL_RENDER="${CARLA_PARALLEL_RENDER:-0}"
# Bound interactive renderer load, especially during asynchronous map loading.
# World fixed_delta_seconds and the bridge's synchronous tick remain unchanged.
CARLA_MAX_FPS="${CARLA_MAX_FPS:-20}"
AUTOWARE_IMAGE="self-driving-car/autoware-carla:1.9.0-bootstrap"
MAP_ROOT="${AUTOWARE_MAP_ROOT:-$HOME/autoware_data/maps}"
INTERACTIVE_MAP_NAME="${INTERACTIVE_MAP:-Town03}"
INTERACTIVE_SIGNAL_MODE_FROM_ENV="${INTERACTIVE_SIGNAL_MODE+x}"
INTERACTIVE_SIGNAL_MODE="${INTERACTIVE_SIGNAL_MODE:-off}"
TOWN03_MAP_VARIANT_FROM_ENV="${TOWN03_MAP_VARIANT+x}"
TOWN03_MAP_VARIANT="${TOWN03_MAP_VARIANT:-corrected_v4}"
REQUESTED_EGO_MODEL="${EGO_VEHICLE_MODEL:-}"
REQUESTED_CROWN_TORQUE_SCALE="${INTERACTIVE_CROWN_TORQUE_SCALE:-}"
INTERACTIVE_CROWN_TORQUE_SCALE="${REQUESTED_CROWN_TORQUE_SCALE:-1.5}"
REQUESTED_LOCALIZATION_MODE="${INTERACTIVE_LOCALIZATION_MODE:-}"
INTERACTIVE_LOCALIZATION_MODE="${REQUESTED_LOCALIZATION_MODE:-$([[ "$INTERACTIVE_MAP_NAME" == Town03 && "$TOWN03_MAP_VARIANT" == corrected_v4 ]] && echo carla_ground_truth || echo ndt)}"
REQUESTED_LIDAR_DETECTION_MODEL="${INTERACTIVE_LIDAR_DETECTION_MODEL:-centerpoint}"
INTERACTIVE_LIDAR_DETECTION_MODEL="${INTERACTIVE_LIDAR_DETECTION_MODEL:-clustering}"
INTERACTIVE_LIDAR_DETECTION_MODEL_NAME="${INTERACTIVE_LIDAR_DETECTION_MODEL_NAME:-}"
# The validated Town03 profile perceives with LiDAR only: CenterPoint for vehicles,
# and any other point cloud on the path as an obstacle. Simulator objects are opt-in.
TOWN03_SAFE_PERCEPTION=0
if [[ "$INTERACTIVE_MAP_NAME" == Town03 && "$TOWN03_MAP_VARIANT" == corrected_v4 && \
      "$INTERACTIVE_LOCALIZATION_MODE" == carla_ground_truth && \
      "${INTERACTIVE_FRONT_VEHICLE_RESPONSE:-0}" == 0 && \
      "$REQUESTED_LIDAR_DETECTION_MODEL" == centerpoint && \
      "${INTERACTIVE_FRONT_VEHICLE_CANDIDATE:-centerpoint_tiny}" == centerpoint_tiny ]]; then
  TOWN03_SAFE_PERCEPTION=1
fi
# Without these three the GNSS message's generic 1 rad^2 yaw variance makes the
# EKF lateral ellipse exceed 0.25 m above ~10 m/s. Autoware then drops out of
# autonomous mode into an MRM emergency stop, recovers, accelerates and repeats.
if [[ "$INTERACTIVE_MAP_NAME" == Town03 && "$TOWN03_MAP_VARIANT" == corrected_v4 && \
      "$INTERACTIVE_LOCALIZATION_MODE" == carla_ground_truth ]]; then
  TOWN03_CALIBRATED_GT_YAW="${TOWN03_CALIBRATED_GT_YAW:-1}"
  TOWN03_CROWN_STEER_RADIANS="${TOWN03_CROWN_STEER_RADIANS:-1}"
  # Set TOWN03_EKF_LOCALIZER_LIBRARY= (empty) to use the stock EKF library.
  TOWN03_EKF_LOCALIZER_LIBRARY="${TOWN03_EKF_LOCALIZER_LIBRARY-$ROOT_DIR/runtime-libs/libautoware_ekf_localizer.so}"
fi
INTERACTIVE_FRONT_VEHICLE_CANDIDATE="${INTERACTIVE_FRONT_VEHICLE_CANDIDATE:-$([[ "$TOWN03_SAFE_PERCEPTION" == 1 ]] && echo centerpoint_tiny || echo off)}"
INTERACTIVE_CARLA_LIDAR_CANDIDATE_FROM_ENV="${INTERACTIVE_CARLA_LIDAR_CANDIDATE+x}"
INTERACTIVE_CARLA_LIDAR_CANDIDATE="${INTERACTIVE_CARLA_LIDAR_CANDIDATE:-$([[ "$TOWN03_SAFE_PERCEPTION" == 1 ]] && echo long_range_900k || echo off)}"
INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS_FROM_ENV="${INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS+x}"
INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS="${INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS:-0}"
case "$INTERACTIVE_LIDAR_DETECTION_MODEL" in
  clustering) ;;
  centerpoint)
    [[ "$INTERACTIVE_FRONT_VEHICLE_CANDIDATE" == centerpoint_tiny ]] || \
      { echo "CenterPoint requires explicit INTERACTIVE_FRONT_VEHICLE_CANDIDATE=centerpoint_tiny opt-in" >&2; exit 2; }
    ;;
  *) echo "INTERACTIVE_LIDAR_DETECTION_MODEL must be clustering or centerpoint" >&2; exit 2 ;;
esac
case "$INTERACTIVE_FRONT_VEHICLE_CANDIDATE" in
  off) ;;
  centerpoint_tiny)
    [[ "$INTERACTIVE_MAP_NAME" == Town03 && "$TOWN03_MAP_VARIANT" == corrected_v4 ]] || \
      { echo "CenterPoint Tiny candidate is prepared only for Town03 corrected_v4" >&2; exit 2; }
    [[ "${INTERACTIVE_FRONT_VEHICLE_RESPONSE:-0}" == 0 ]] || \
      { echo "Candidate perception may be selected only while front-vehicle behavior remains OFF" >&2; exit 2; }
    INTERACTIVE_LIDAR_DETECTION_MODEL="centerpoint"
    INTERACTIVE_LIDAR_DETECTION_MODEL_NAME="centerpoint_tiny"
    ;;
  *) echo "INTERACTIVE_FRONT_VEHICLE_CANDIDATE must be off or centerpoint_tiny" >&2; exit 2 ;;
esac
case "$INTERACTIVE_CARLA_LIDAR_CANDIDATE" in
  off) ;;
  long_range_900k)
    [[ "$INTERACTIVE_MAP_NAME" == Town03 && "$TOWN03_MAP_VARIANT" == corrected_v4 ]] || \
      { echo "long_range_900k LiDAR candidate is prepared only for Town03 corrected_v4" >&2; exit 2; }
    [[ "$INTERACTIVE_FRONT_VEHICLE_CANDIDATE" == centerpoint_tiny ]] || \
      { echo "long_range_900k requires explicit INTERACTIVE_FRONT_VEHICLE_CANDIDATE=centerpoint_tiny" >&2; exit 2; }
    [[ "${INTERACTIVE_FRONT_VEHICLE_RESPONSE:-0}" == 0 ]] || \
      { echo "long_range_900k candidate requires front_vehicle_response OFF" >&2; exit 2; }
    ;;
  *) echo "INTERACTIVE_CARLA_LIDAR_CANDIDATE must be off or long_range_900k" >&2; exit 2 ;;
esac
case "${INTERACTIVE_SAME_GOAL_LANE_CHANGE_FALLBACK:-1}" in
  1) SAME_GOAL_LC_FALLBACK_ARGS="" ;;
  0) SAME_GOAL_LC_FALLBACK_ARGS="--disable-same-goal-lane-change-fallback" ;;
  *) echo "INTERACTIVE_SAME_GOAL_LANE_CHANGE_FALLBACK must be 0 or 1" >&2; exit 2 ;;
esac
case "${INTERACTIVE_FRONT_VEHICLE_RESPONSE:-0}" in
  0) FRONT_VEHICLE_RESPONSE_ARGS="" ;;
  1) FRONT_VEHICLE_RESPONSE_ARGS="--front-vehicle-response-config /project/config/front_vehicle_response.yaml" ;;
  *) echo "INTERACTIVE_FRONT_VEHICLE_RESPONSE must be 0 or 1" >&2; exit 2 ;;
esac
CARLA_MAP_NAME=""
CARLA_MAP_SUFFIX=""
MAP_DIR=""
ROS_DOMAIN_ID_VALUE="${INTERACTIVE_ROS_DOMAIN_ID:-37}"
XAUTHORITY_PATH="${XAUTHORITY:-$HOME/.Xauthority}"
INTERACTIVE_DISPLAY="${DISPLAY:-:0}"
PREVIEW_SPAWN="229.781677,2.020112,0.3,0,0,0"
CURRENT_ACTION="initialization"
LOG_DIR=""
AW_CONTAINER=""
CARLA_CONTAINER=""
INTERACTIVE_PHASE=""
INTERACTIVE_ITERATION=0
INTERACTIVE_START_SELECTION_ID=""
INTERACTIVE_SPAWN_POINT=""
INTERACTIVE_START_X=""
INTERACTIVE_START_Y=""
INTERACTIVE_START_ISO=""
INTERACTIVE_CARLA_STARTED=1
DRIVE_TRACE_RUN_ID=""
DRIVE_ACTION_ACTIVE=0
USER_COMMAND="${INTERACTIVE_ENTRYPOINT:-$0}"
INTERACTIVE_SESSION_ENTRYPOINT=""

usage() {
  cat <<'EOF'
Usage: ./scripts/run/interactive_demo.sh {start|apply|status|drive|wait|spawn_pedestrian|remove_pedestrians|remove_actors|stop}

  start   Start CARLA, Autoware and RViz once; select Start in RViz
  apply   (or use RViz panel) STOP, clear route, restart only bridge/Ego, reinitialize localization
  status  Show persistent processes, iteration and driving state
  drive   (or use RViz panel) engage Autoware and wait for ARRIVED plus physical STOP
  wait    Re-check ARRIVED/STOP (normally drive already waits)
  spawn_pedestrian  Spawn one static CARLA perception-test walker while stopped
  remove_pedestrians Remove the test walker spawned by this tool
  remove_actors      Remove test pedestrians and vehicles spawned from RViz
  stop    (or use RViz panel) STOP and end the whole persistent session

CARLA_WORKLOAD=validation defaults to no-rendering for bulk shoulder checks.
CARLA_RENDER_MODE=gui (interactive default): Low quality window, RGB/LiDAR/GNSS/IMU.
CARLA_RENDER_MODE=no-rendering: windowless, graphics disabled, LiDAR/GNSS/IMU only.
CARLA_RENDER_MODE=offscreen: windowless Low quality rendering, RGB retained.
Stop the current session before changing modes.
CARLA_RHI_THREAD=0 (default) avoids the UE4 Vulkan RHI-thread startup crash.
CARLA_RHI_THREAD=1 explicitly restores the engine's threaded RHI default.
CARLA_PARALLEL_RENDER=0 (default) bypasses parallel/deferred RHI command lists.
CARLA_PARALLEL_RENDER=1 restores the previous parallel renderer behaviour.
CARLA_MAX_FPS=30 caps GUI/off-screen frame rate without changing simulation ticks.

After start, 2D Pose Estimate automatically applies Start. Use the RViz panel for Drive and Stop.
The panel can also add/remove one static CARLA pedestrian test actor while stopped.
Repeat Goal selection -> Drive, or Start selection -> automatic apply -> Goal -> Drive,
without closing Autoware or RViz.
EOF
}

die() {
  echo "ERROR: $*" >&2
  [[ -n "$LOG_DIR" ]] && echo "Logs: $LOG_DIR" >&2
  exit 1
}

require_command() { command -v "$1" >/dev/null 2>&1 || die "Required command is missing: $1"; }
container_running() { [[ "$(docker inspect -f '{{.State.Running}}' "$1" 2>/dev/null || true)" == "true" ]]; }

resize_carla_window() {
  [[ "$CARLA_RENDER_MODE" == gui ]] || return 0
  command -v wmctrl >/dev/null 2>&1 || return 0
  DISPLAY="$INTERACTIVE_DISPLAY" XAUTHORITY="$XAUTHORITY_PATH" \
    wmctrl -r CarlaUE4 -e "0,550,300,$CARLA_RES_X,$CARLA_RES_Y" || \
    echo "WARN: Could not resize the CARLA window to ${CARLA_RES_X}x${CARLA_RES_Y}" >&2
}

ensure_carla_launch_config() {
  [[ "$CARLA_RES_X" =~ ^[1-9][0-9]*$ && "$CARLA_RES_Y" =~ ^[1-9][0-9]*$ ]] || \
    die "CARLA_RES_X and CARLA_RES_Y must be positive integers"
  [[ "$CARLA_RHI_THREAD" =~ ^[01]$ ]] || die "CARLA_RHI_THREAD must be 0 or 1"
  [[ "$CARLA_PARALLEL_RENDER" =~ ^[01]$ ]] || die "CARLA_PARALLEL_RENDER must be 0 or 1"
  [[ "$CARLA_MAX_FPS" =~ ^[1-9][0-9]*$ ]] || die "CARLA_MAX_FPS must be a positive integer"
  local actual desired backup actual_display actual_authority actual_network actual_auth_env actual_init
  local render_args=(-windowed "-ResX=$CARLA_RES_X" "-ResY=$CARLA_RES_Y")
  case "$CARLA_RENDER_MODE" in
    gui) ;;
    no-rendering|offscreen) render_args=(-RenderOffScreen "-ResX=$CARLA_RES_X" "-ResY=$CARLA_RES_Y") ;;
    *) die "CARLA_RENDER_MODE must be gui, no-rendering or offscreen" ;;
  esac
  local runtime_args=(-vulkan -nosound -quality-level=Low "${render_args[@]}")
  [[ "$CARLA_RHI_THREAD" == 0 ]] && runtime_args+=(-norhithread)
  local render_commands=()
  if [[ "$CARLA_RENDER_MODE" != no-rendering ]]; then
    render_commands+=("t.MaxFPS $CARLA_MAX_FPS")
  fi
  if [[ "$CARLA_PARALLEL_RENDER" == 0 ]]; then
    render_commands+=("r.RHICmdBypass 1" "r.RHICmdUseParallelAlgorithms 0")
  fi
  if (( ${#render_commands[@]} )); then
    local joined_commands
    joined_commands="$(IFS=,; printf '%s' "${render_commands[*]}")"
    runtime_args+=("-ExecCmds=$joined_commands")
  fi
  actual="$(docker inspect -f '{{json .Config.Cmd}}' "$CARLA_CONTAINER_DEFAULT")"
  desired="$(jq -cn --args '$ARGS.positional' -- /bin/bash ./CarlaUE4.sh "${runtime_args[@]}")"
  actual_display="$(docker inspect -f '{{json .Config.Env}}' "$CARLA_CONTAINER_DEFAULT" | jq -r '.[] | select(startswith("DISPLAY=")) | ltrimstr("DISPLAY=")')"
  actual_authority="$(docker inspect -f '{{json .Mounts}}' "$CARLA_CONTAINER_DEFAULT" | jq -r --arg source "$XAUTHORITY_PATH" 'any(.[]; .Source == $source and .Destination == "/tmp/interactive.Xauthority" and .RW == false)')"
  actual_network="$(docker inspect -f '{{.HostConfig.NetworkMode}}' "$CARLA_CONTAINER_DEFAULT")"
  actual_init="$(docker inspect -f '{{.HostConfig.Init}}' "$CARLA_CONTAINER_DEFAULT")"
  actual_auth_env="$(docker inspect -f '{{json .Config.Env}}' "$CARLA_CONTAINER_DEFAULT" | jq -r '.[] | select(startswith("XAUTHORITY=")) | ltrimstr("XAUTHORITY=")')"
  if [[ "$actual" == "$desired" && "$actual_display" == "$INTERACTIVE_DISPLAY" &&
        "$actual_authority" == true && "$actual_network" == "$CARLA_NETWORK_MODE" &&
        "$actual_auth_env" == /tmp/interactive.Xauthority && "$actual_init" == true ]]; then
    return 0
  fi
  container_running "$CARLA_CONTAINER_DEFAULT" && \
    die "Running CARLA uses different launch/display/auth settings; stop it safely before changing the session"
  backup="${CARLA_CONTAINER_DEFAULT}_saved_$(date +%Y%m%d_%H%M%S)"
  echo "Preserving stopped container as $backup; creating $CARLA_RENDER_MODE / Low runtime"
  docker rename "$CARLA_CONTAINER_DEFAULT" "$backup"
  docker create --name "$CARLA_CONTAINER_DEFAULT" --init --gpus all --privileged --network "$CARLA_NETWORK_MODE" \
    -e "DISPLAY=$INTERACTIVE_DISPLAY" -e SDL_VIDEODRIVER=x11 \
    -e XAUTHORITY=/tmp/interactive.Xauthority \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v "$XAUTHORITY_PATH:/tmp/interactive.Xauthority:ro" \
    carlasim/carla:0.9.15 /bin/bash ./CarlaUE4.sh "${runtime_args[@]}" >/dev/null
}

quarantine_broken_town03_tm_cache() {
  [[ "$INTERACTIVE_MAP_NAME" == Town03 ]] || return 0
  local known_bad="f221da6f5b4a6ca765ba9866f590780e21349862bdb0e1b06f4d48f05948ae07"
  docker exec "$CARLA_CONTAINER" bash -lc '
    set -e
    known_bad="$1"
    for file in \
      /home/carla/CarlaUE4/Content/Carla/Maps/TM/Town03_Opt.bin \
      /home/carla/carlaCache/0.9.15/Carla/Maps/TM/Town03_Opt.bin
    do
      [ -f "$file" ] || continue
      actual="$(sha256sum "$file" | cut -d" " -f1)"
      [ "$actual" = "$known_bad" ] || continue
      mv "$file" "$file.known-broken-$known_bad"
    done
  ' _ "$known_bad"
}

town03_profile_value() {
  python3 -c 'import sys, yaml; print(yaml.safe_load(open(sys.argv[1], encoding="utf-8"))[sys.argv[2]])' \
    "$ROOT_DIR/config/maps/town03.yaml" "$1"
}

configure_map() {
  case "$INTERACTIVE_MAP_NAME" in
    Town01) CARLA_MAP_NAME="Town01"; CARLA_MAP_SUFFIX="/Town01" ;;
    Town10HD) CARLA_MAP_NAME="Town10HD_Opt"; CARLA_MAP_SUFFIX="Town10HD_Opt" ;;
    Town03)
      CARLA_MAP_NAME="$(town03_profile_value carla_map)"
      [[ "$CARLA_MAP_NAME" == "Town03_Opt" ]] || die "Unsupported Town03 CARLA variant: $CARLA_MAP_NAME"
      CARLA_MAP_SUFFIX="/$CARLA_MAP_NAME"
      ;;
    *) die "Unsupported interactive map: $INTERACTIVE_MAP_NAME (choose Town01, Town03, or Town10HD)" ;;
  esac
}

load_state() {
  [[ -e "$CURRENT_LINK/state.env" ]] || die "No persistent interactive state. Run: $0 start"
  # shellcheck disable=SC1090
  INTERACTIVE_LOCALIZATION_MODE=ndt
  INTERACTIVE_CROWN_TORQUE_SCALE=1.0
  INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS=0
  source "$CURRENT_LINK/state.env"
  export CARLA_RENDER_MODE="${INTERACTIVE_RENDER_MODE:-gui}"
  LOG_DIR="$INTERACTIVE_LOG_DIR"
  AW_CONTAINER="$INTERACTIVE_AW_CONTAINER"
  CARLA_CONTAINER="$INTERACTIVE_CARLA_CONTAINER"
  INTERACTIVE_MAP_NAME="${INTERACTIVE_MAP_NAME:-Town01}"
  INTERACTIVE_SIGNAL_MODE="${INTERACTIVE_SIGNAL_MODE:-off}"
  INTERACTIVE_CARLA_LIDAR_CANDIDATE="${INTERACTIVE_CARLA_LIDAR_CANDIDATE:-off}"
  configure_map
}

write_state() {
  cat >"$LOG_DIR/state.env" <<EOF
INTERACTIVE_RENDER_MODE=$(printf '%q' "$CARLA_RENDER_MODE")
INTERACTIVE_SESSION_DISPLAY=$(printf '%q' "$INTERACTIVE_DISPLAY")
INTERACTIVE_LOG_DIR=$(printf '%q' "$LOG_DIR")
INTERACTIVE_SESSION_ENTRYPOINT=$(printf '%q' "$INTERACTIVE_SESSION_ENTRYPOINT")
INTERACTIVE_AW_CONTAINER=$(printf '%q' "$AW_CONTAINER")
INTERACTIVE_LOCALIZATION_MODE=$(printf '%q' "$INTERACTIVE_LOCALIZATION_MODE")
INTERACTIVE_CROWN_TORQUE_SCALE=$(printf '%q' "$INTERACTIVE_CROWN_TORQUE_SCALE")
INTERACTIVE_CARLA_CONTAINER=$(printf '%q' "$CARLA_CONTAINER")
INTERACTIVE_CARLA_STARTED=$(printf '%q' "$INTERACTIVE_CARLA_STARTED")
INTERACTIVE_ROS_DOMAIN_ID=$(printf '%q' "$ROS_DOMAIN_ID_VALUE")
INTERACTIVE_START_ISO=$(printf '%q' "$INTERACTIVE_START_ISO")
INTERACTIVE_PHASE=$(printf '%q' "$INTERACTIVE_PHASE")
INTERACTIVE_ITERATION=$(printf '%q' "$INTERACTIVE_ITERATION")
INTERACTIVE_START_SELECTION_ID=$(printf '%q' "$INTERACTIVE_START_SELECTION_ID")
INTERACTIVE_SPAWN_POINT=$(printf '%q' "$INTERACTIVE_SPAWN_POINT")
INTERACTIVE_START_X=$(printf '%q' "$INTERACTIVE_START_X")
INTERACTIVE_START_Y=$(printf '%q' "$INTERACTIVE_START_Y")
INTERACTIVE_MAP_NAME=$(printf '%q' "$INTERACTIVE_MAP_NAME")
INTERACTIVE_SIGNAL_MODE=$(printf '%q' "$INTERACTIVE_SIGNAL_MODE")
INTERACTIVE_CARLA_LIDAR_CANDIDATE=$(printf '%q' "$INTERACTIVE_CARLA_LIDAR_CANDIDATE")
INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS=$(printf '%q' "$INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS")
EOF
  ln -sfn "$(basename "$LOG_DIR")" "$CURRENT_LINK"
}

write_iteration_state() {
  local phase="$1" temporary="$LOG_DIR/iteration-state.json.tmp.$$"
  jq -n --arg phase "$phase" --argjson iteration "$INTERACTIVE_ITERATION" \
    --arg updated_at "$(date --iso-8601=seconds)" \
    '{phase:$phase, iteration:$iteration, updated_at:$updated_at}' >"$temporary"
  mv "$temporary" "$LOG_DIR/iteration-state.json"
}

ros_exec() {
  docker exec "$AW_CONTAINER" bash -lc \
    "source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; $*"
}

record_runtime_code_versions() {
  interactive_record_runtime_code_versions "$ROOT_DIR" "$INTERACTIVE_SESSION_ENTRYPOINT" \
    "$RUNTIME_SCRIPT_PATH" "$LOG_DIR/runtime-code-versions.sha256" || \
    die "Could not record the selected session entrypoint/runtime code manifest"
}

verify_runtime_code_versions() {
  interactive_verify_runtime_code_versions "$ROOT_DIR" "${INTERACTIVE_SESSION_ENTRYPOINT:-}" \
    "$RUNTIME_SCRIPT_PATH" "$LOG_DIR/runtime-code-versions.sha256" || \
    die "Runtime code changed or dispatcher entrypoint mismatched; preserve HOLD and start a fresh session"
}

start_gui_braking_guard() {
  local attempt_id="$1" ego_id lead_id ready_file ready_host guard_log index arm_file
  [[ "${GUI_BRAKING_GUARD_ENABLE:-0}" == 1 ]] || return 0
  arm_file="$LOG_DIR/gui-braking-guard-next-attempt"
  [[ -f "$arm_file" ]] || return 0
  ego_id="${GUI_BRAKING_GUARD_EGO_ID:-0}"
  lead_id="${GUI_BRAKING_GUARD_LEAD_ID:-0}"
  [[ "$ego_id" =~ ^[0-9]+$ && "$lead_id" =~ ^[0-9]+$ ]] || \
    die "GUI braking guard requires numeric Ego/lead actor IDs; Drive withheld"
  ready_file="/interactive_logs/$attempt_id-braking-guard-ready.json"
  ready_host="$LOG_DIR/$attempt_id-braking-guard-ready.json"
  guard_log="$LOG_DIR/$attempt_id-braking-guard.log"
  rm -f -- "$ready_host"
  ros_exec "python3 /project/scripts/run/gui_braking_distance_guard.py --run --attempt-id $attempt_id --ego-id $ego_id --lead-id $lead_id --ready-file $ready_file --log-file /interactive_logs/$attempt_id-braking-guard.jsonl" \
    >"$guard_log" 2>&1 &
  FOLLOW_GUARD_PID=$!
  for index in {1..120}; do
    if [[ -s "$ready_host" ]]; then
      jq -e --arg attempt "$attempt_id" \
        '.ready == true and .attempt_id == $attempt and .front_vehicle_response == "OFF"' \
        "$ready_host" >/dev/null || die "GUI braking guard readiness record mismatch; Drive withheld"
      rm -f -- "$arm_file"
      return 0
    fi
    if ! kill -0 "$FOLLOW_GUARD_PID" 2>/dev/null; then
      wait "$FOLLOW_GUARD_PID" || true
      die "GUI braking guard did not become ready; Drive withheld; see $guard_log"
    fi
    sleep 0.1
  done
  die "GUI braking guard readiness timed out; Drive withheld; see $guard_log"
}

wait_gui_braking_guard() {
  local index
  [[ -n "${FOLLOW_GUARD_PID:-}" ]] || return 0
  for index in {1..100}; do
    if ! kill -0 "$FOLLOW_GUARD_PID" 2>/dev/null; then
      wait "$FOLLOW_GUARD_PID" || return $?
      FOLLOW_GUARD_PID=""
      return 0
    fi
    sleep 0.1
  done
  echo "GUI braking guard is still running as host PID $FOLLOW_GUARD_PID; attempt cleanup is unconfirmed" >&2
  return 1
}

trap 'handle_drive_trace_signal INT' INT
trap 'handle_drive_trace_signal TERM' TERM

wait_for_log() {
  local file="$1" pattern="$2" timeout="$3" deadline
  deadline=$((SECONDS + timeout))
  while (( SECONDS < deadline )); do
    docker exec "$AW_CONTAINER" grep -Fq "$pattern" "$file" 2>/dev/null && return 0
    container_running "$AW_CONTAINER" || return 1
    sleep 1
  done
  return 1
}

wait_for_stable_process() {
  local pattern="$1" timeout="$2" stable_needed="$3"
  local deadline pid="" previous="" stable=0
  deadline=$((SECONDS + timeout))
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
  local network owner
  while IFS= read -r container; do
    [[ -n "$container" ]] || continue
    if [[ "$CARLA_NETWORK_MODE" == host ]]; then
      network="$(docker inspect -f '{{.HostConfig.NetworkMode}}' "$container" 2>/dev/null || true)"
      if [[ "$network" == container:* ]]; then
        owner="$(docker inspect -f '{{.HostConfig.NetworkMode}}' "${network#container:}" 2>/dev/null || true)"
        [[ "$owner" != bridge ]] || continue
      fi
    fi
    if [[ "$CARLA_NETWORK_MODE" == bridge ]] &&
        [[ "$(docker inspect -f '{{.HostConfig.NetworkMode}}' "$container")" != \
           "container:$(docker inspect -f '{{.Id}}' "$CARLA_CONTAINER_DEFAULT")" ]]; then
      continue
    fi
    output="$(docker top "$container" -eo args 2>/dev/null | \
      grep -E 'autoware_carla_interface(\.launch\.xml)?|persistent_carla_interface.py|town01_(normal|interactive)_mission\.launch\.xml' || true)"
    if [[ -n "$output" ]]; then
      echo "Container $container has a bridge or Autoware launch:" >&2
      echo "$output" >&2
      return 0
    fi
  done < <(docker ps --format '{{.Names}}')
  return 1
}

preflight() {
  require_command docker; require_command jq; require_command ss
  require_command xdpyinfo; require_command timeout
  [[ -r "$XAUTHORITY_PATH" ]] || die "RViz needs readable Xauthority: $XAUTHORITY_PATH"
  [[ "$INTERACTIVE_DISPLAY" =~ ^(:|unix:)([0-9]+)(\.[0-9]+)?$ ]] || die "Local X11 DISPLAY required, got $INTERACTIVE_DISPLAY"
  [[ -S "/tmp/.X11-unix/X${BASH_REMATCH[2]}" ]] || die "X display $INTERACTIVE_DISPLAY socket is unavailable"
  # Wayland may expose sockets before its on-demand Xwayland server is ready.
  # Authenticate an actual host X11 connection before the UE4 GUI is launched.
  timeout 8 env DISPLAY="$INTERACTIVE_DISPLAY" XAUTHORITY="$XAUTHORITY_PATH" xdpyinfo >/dev/null 2>&1 || \
    die "Cannot authenticate to X display $INTERACTIVE_DISPLAY; CARLA was not started"
  configure_map
  [[ "$TOWN03_MAP_VARIANT" == original || "$TOWN03_MAP_VARIANT" == corrected_v4 ]] || \
    die "TOWN03_MAP_VARIANT must be original or corrected_v4"
  if [[ "$INTERACTIVE_MAP_NAME" == Town03 && "$TOWN03_MAP_VARIANT" == corrected_v4 ]]; then
    [[ "$INTERACTIVE_SIGNAL_MODE" == carla ]] || die "corrected_v4 requires the audited CARLA signal map"
  fi
  case "$INTERACTIVE_SIGNAL_MODE" in
    off) ;;
    carla)
      [[ "$INTERACTIVE_MAP_NAME" == Town03 ]] || die "CARLA signal mode is prepared only for Town03"
      [[ -f "$ROOT_DIR/maps/Town03_signal_ground_truth/lanelet2_map.osm" && \
         -f "$ROOT_DIR/maps/Town03_signal_ground_truth/lanelet2_map.manifest.json" ]] || \
        die "Town03 signal map and manifest are missing"
      ;;
    *) die "INTERACTIVE_SIGNAL_MODE must be off or carla" ;;
  esac
  MAP_DIR="$MAP_ROOT/$INTERACTIVE_MAP_NAME"
  [[ -f "$MAP_DIR/lanelet2_map.osm" && -f "$MAP_DIR/pointcloud_map.pcd" && -f "$MAP_DIR/map_projector_info.yaml" ]] || \
    die "Map assets are incomplete under $MAP_DIR"
  if [[ "$INTERACTIVE_SIGNAL_MODE" == carla ]]; then
    local manifest="$ROOT_DIR/maps/Town03_signal_ground_truth/lanelet2_map.manifest.json"
    [[ "$(sha256sum "$MAP_DIR/lanelet2_map.osm" | cut -d' ' -f1)" == "$(jq -r .source_sha256 "$manifest")" ]] || \
      die "Town03 source map changed; regenerate and review the signal map"
    [[ "$(sha256sum "$ROOT_DIR/maps/Town03_signal_ground_truth/lanelet2_map.osm" | cut -d' ' -f1)" == "$(jq -r .output_sha256 "$manifest")" ]] || \
      die "Town03 signal map hash differs from its manifest"
  fi
  [[ -f "$ROOT_DIR/launch/town01_persistent_bridge.launch.py" ]] || die "Persistent bridge launch missing"
  docker image inspect "$AUTOWARE_IMAGE" >/dev/null 2>&1 || die "Image missing: $AUTOWARE_IMAGE"
  docker container inspect "$CARLA_CONTAINER_DEFAULT" >/dev/null 2>&1 || die "CARLA container missing"
  [[ "$(docker inspect -f '{{.Config.Image}}' "$CARLA_CONTAINER_DEFAULT")" == "carlasim/carla:0.9.15" ]] || \
    die "$CARLA_CONTAINER_DEFAULT is not CARLA 0.9.15"
  ensure_carla_launch_config
  if container_running "$CARLA_CONTAINER_DEFAULT"; then
    local carla_image carla_status
    carla_image="$(docker inspect -f '{{.Config.Image}}' "$CARLA_CONTAINER_DEFAULT")"
    carla_status="$(docker inspect -f '{{.State.Status}} {{.State.Paused}}' "$CARLA_CONTAINER_DEFAULT")"
    [[ "$carla_image" == "carlasim/carla:0.9.15" ]] || die "$CARLA_CONTAINER_DEFAULT has unexpected image: $carla_image"
    [[ "$carla_status" == "running false" ]] || die "$CARLA_CONTAINER_DEFAULT is not in a healthy running state: $carla_status"
    INTERACTIVE_CARLA_STARTED=0
  else
    INTERACTIVE_CARLA_STARTED=1
    if [[ "$CARLA_NETWORK_MODE" == host ]] && ss -ltn | grep -Eq '[:.]2000[[:space:]]'; then
      die "TCP port 2000 is in use, but $CARLA_CONTAINER_DEFAULT is not running"
    fi
  fi
  if find_conflicting_tick_owner; then
    die "Refusing to start a second bridge/tick owner"
  fi
  return 0
}

ensure_rviz_panel_plugin() {
  local build_log="$LOG_DIR/rviz-control-panel-build.log"
  local source_hash
  source_hash="$(sha256sum "$ROOT_DIR/rviz_interactive_control/CMakeLists.txt" \
    "$ROOT_DIR/rviz_interactive_control/package.xml" "$ROOT_DIR/rviz_interactive_control/rviz_plugin.xml" \
    "$ROOT_DIR/rviz_interactive_control/src/interactive_control_panel.cpp" \
    "$ROOT_DIR/rviz_interactive_control/src/passenger_control.hpp" \
    "$ROOT_DIR/rviz_interactive_control/src/passenger_control.cpp" \
    "$ROOT_DIR/rviz_interactive_control/src/passenger_pose_tool.cpp" | sha256sum | cut -d' ' -f1)"
  # Geometry union for native GUI weather resume; use the image's numpy.
  if ! docker exec "$AW_CONTAINER" env PYTHONPATH=/interactive_logs/gui-weather-deps python3 -c 'import shapely' >/dev/null 2>&1; then
    docker exec "$AW_CONTAINER" python3 -m pip install --no-deps \
      --target /interactive_logs/gui-weather-deps 'shapely==2.1.2' \
      >"$LOG_DIR/gui-weather-dependencies.log" 2>&1
  fi
  if ! docker exec "$AW_CONTAINER" test -f /tmp/interactive-rviz-overlay/install/rviz_interactive_control/lib/librviz_interactive_control.so ||
    [[ "$(docker exec "$AW_CONTAINER" cat /tmp/interactive-rviz-overlay/source.sha 2>/dev/null || true)" != "$source_hash" ]] ||
    ! docker exec "$AW_CONTAINER" bash -c 'cd /tmp/interactive-rviz-overlay && sha256sum -c artifacts.sha256 >/dev/null 2>&1'; then
    docker exec "$AW_CONTAINER" bash -lc \
      'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; colcon --log-base /tmp/interactive-rviz-overlay/log build --base-paths /project/rviz_interactive_control --build-base /tmp/interactive-rviz-build --install-base /tmp/interactive-rviz-overlay/install' \
      | tee "$build_log"
    docker exec "$AW_CONTAINER" bash -lc 'printf "%s" "$1" > /tmp/interactive-rviz-overlay/source.sha' _ "$source_hash"
    docker exec "$AW_CONTAINER" bash -c 'cd /tmp/interactive-rviz-overlay && find install -type f -print0 | sort -z | xargs -0 sha256sum > artifacts.sha256'
  else
    echo "RViz validated build cache HIT"
  fi
  docker exec "$AW_CONTAINER" python3 /project/scripts/run/prepare_interactive_rviz_config.py \
    --source /opt/autoware/autoware_launch/share/autoware_launch/rviz/autoware.rviz \
    --output /interactive_logs/interactive.rviz
}

start_dijkstra_panel_data() {
  [[ "$INTERACTIVE_MAP_NAME" == Town03 ]] || return 0
  local map_path="/home/aw/autoware_map/$INTERACTIVE_MAP_NAME/lanelet2_map.osm"
  local expected_hash actual_hash
  docker exec "$AW_CONTAINER" test -s "$map_path" || die "Town03 map is missing for Dijkstra panel data"
  expected_hash="$(docker exec "$AW_CONTAINER" sha256sum "$map_path" | awk '{print $1}')"
  if docker exec "$AW_CONTAINER" pgrep -f \
    '^python3 /project/src/dynamic_routing/dynamic_route_node.py' >/dev/null 2>&1; then
    actual_hash="$(docker exec "$AW_CONTAINER" python3 -c \
      'import json; print(json.load(open("/interactive_logs/dynamic-routing/ready.json")).get("search_map_sha256", ""))' \
      2>/dev/null || true)"
    [[ "$actual_hash" == "$expected_hash" ]] || \
      die "Dynamic Routing data node is already running with a different/unverified map"
  else
    mkdir -p "$LOG_DIR/dynamic-routing"
    docker exec -d "$AW_CONTAINER" bash -lc \
      "source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; export PYTHONPATH=/project/src:/interactive_logs/gui-weather-deps:\${PYTHONPATH:-}; exec python3 /project/src/dynamic_routing/dynamic_route_node.py --map-path $map_path --log-dir /interactive_logs/dynamic-routing > /tmp/interactive-dynamic-routing.log 2>&1"
  fi
  local ready=0
  for _ in {1..60}; do
    if docker exec "$AW_CONTAINER" test -s /interactive_logs/dynamic-routing/ready.json && \
      docker exec "$AW_CONTAINER" test -s /interactive_logs/dynamic-routing/display_network.json; then
      ready=1
      break
    fi
    sleep 1
  done
  [[ "$ready" == 1 ]] || {
    docker exec "$AW_CONTAINER" tail -40 /tmp/interactive-dynamic-routing.log >&2 || true
    die "Dijkstra panel data did not become ready"
  }
  actual_hash="$(docker exec "$AW_CONTAINER" python3 -c \
    'import json; print(json.load(open("/interactive_logs/dynamic-routing/ready.json")).get("search_map_sha256", ""))')"
  [[ "$actual_hash" == "$expected_hash" ]] || die "Dijkstra panel data map hash does not match active Town03"
  docker exec "$AW_CONTAINER" python3 -c \
    'import json; d=json.load(open("/interactive_logs/dynamic-routing/display_network.json")); print("Dijkstra panel network ready:", len(d.get("nodes", {})), "nodes,", len(d.get("edges", {})), "roads")' \
    | tee "$LOG_DIR/dynamic-routing/panel-network-ready.log"
}

# Receipt only: no Route/Drive/NPC command, no automatic replay of old calls.
start_passenger_weather_monitor() {
  [[ -n "$PASSENGER_SIMPLE_ARGS" || "${INTERACTIVE_PASSENGER_PICKUP_APPROACH:-0}" == 1 ]] || return 0
  if ! docker exec "$AW_CONTAINER" pgrep -f '^python3 /project/scripts/run/weather_odd_monitor.py' >/dev/null 2>&1; then
    docker exec -d "$AW_CONTAINER" bash -lc \
      'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; exec python3 /project/scripts/run/weather_odd_monitor.py > /tmp/interactive-weather-monitor.log 2>&1'
  fi
  wait_for_log /tmp/interactive-weather-monitor.log 'weather_only' 20 || die "Passenger weather monitor failed"
}

start_passenger_request_receiver() {
  if [[ -n "$PASSENGER_SIMPLE_ARGS" ]]; then
    ros_exec 'python3 /project/scripts/run/mode_command.py stop --log-dir /interactive_logs' >"$LOG_DIR/passenger-startup-hold.log" 2>&1
    docker exec "$AW_CONTAINER" bash -lc \
      'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; python3 /project/src/passenger/native/build_map_geometry.py' >"$LOG_DIR/passenger-native-helper-build.log" 2>&1
    wait_for_log /tmp/interactive-persistent-manager.log 'passenger_simple_ready' 20 || die "Passenger normal Goal connection not loaded"
    return 0
  fi
  if docker exec "$AW_CONTAINER" pgrep -f '^python3 /project/scripts/run/passenger_virtual_ros_adapter.py' >/dev/null 2>&1; then return 0; fi
  if [[ "${INTERACTIVE_PASSENGER_PICKUP_APPROACH:-0}" == 1 ]]; then
    ros_exec 'python3 /project/scripts/run/mode_command.py stop --log-dir /interactive_logs' >"$LOG_DIR/passenger-startup-hold.log" 2>&1
    docker exec "$AW_CONTAINER" bash -lc \
      'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; export PYTHONPATH=/project/src:${PYTHONPATH:-}; python3 /project/src/passenger/native/build_map_geometry.py' >"$LOG_DIR/passenger-native-helper-build.log" 2>&1
    docker exec -d "$AW_CONTAINER" bash -lc \
      'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; export PYTHONPATH=/interactive_logs/gui-weather-deps:${PYTHONPATH:-}; exec python3 /project/scripts/run/passenger_virtual_ros_adapter.py --execute --pickup-approach --log-dir /interactive_logs --output /interactive_logs/passenger-execution.jsonl > /tmp/interactive-passenger-receiver.log 2>&1'
    wait_for_log /tmp/interactive-passenger-receiver.log 'passenger_pickup_execution_ready' 120 || die "Passenger pickup executor failed"
  else
    docker exec -d "$AW_CONTAINER" bash -lc \
      'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; exec python3 /project/scripts/run/passenger_virtual_ros_adapter.py --serve-requests --log-dir /interactive_logs --output /interactive_logs/passenger-requests.jsonl > /tmp/interactive-passenger-receiver.log 2>&1'
    wait_for_log /tmp/interactive-passenger-receiver.log 'passenger_request_receiver_ready' 20 || die "Passenger request receiver failed"
  fi
}

start_pedestrian_tool_listener() {
  if docker exec "$AW_CONTAINER" pgrep -f '^python3 /project/scripts/run/interactive_pedestrian_tool.py' >/dev/null 2>&1; then
    return 0
  fi
  docker exec -d "$AW_CONTAINER" bash -lc \
    'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; exec python3 /project/scripts/run/interactive_pedestrian_tool.py --log-dir /interactive_logs > /tmp/interactive-pedestrian-tool.log 2>&1'
  wait_for_log /tmp/interactive-pedestrian-tool.log '"event": "scenario_actor_tool_ready"' 20 || \
    die "RViz scenario actor tool bridge did not start; see /tmp/interactive-pedestrian-tool.log"
}

start_traffic_manager() {
  if docker exec "$AW_CONTAINER" pgrep -f \
    '^python3 /project/scripts/run/carla_traffic_manager.py' >/dev/null 2>&1; then
    return 0
  fi
  docker exec "$AW_CONTAINER" bash -lc ': > /tmp/interactive-traffic-manager.log'
  docker exec -d "$AW_CONTAINER" bash -lc \
    'exec python3 /project/scripts/run/carla_traffic_manager.py --port 8000 --command-file /interactive_logs/traffic-manager-commands.jsonl > /tmp/interactive-traffic-manager.log 2>&1'
  wait_for_log /tmp/interactive-traffic-manager.log '"event": "traffic_manager_ready"' 20 || \
    die "CARLA Traffic Manager failed to start before the bridge; see /tmp/interactive-traffic-manager.log"
}

start_ui_dispatcher() {
  if [[ "$INTERACTIVE_MAP_NAME" == Town03 ]]; then
    "$ROOT_DIR/scripts/run/start_interactive_scenarios.sh" "$AW_CONTAINER"
  fi
  local pid_file="$LOG_DIR/ui-command-server.pid" pid="" pattern entrypoint
  entrypoint="$(interactive_resolve_session_entrypoint "$ROOT_DIR" "${INTERACTIVE_SESSION_ENTRYPOINT:-}")" || \
    die "Saved session entrypoint is missing or unsupported"
  [[ "$entrypoint" == "$INTERACTIVE_SESSION_ENTRYPOINT" ]] || \
    die "Saved session entrypoint is not canonical"
  pattern="^bash $ROOT_DIR/scripts/run/interactive_ui_command_server.sh $entrypoint $LOG_DIR $AW_CONTAINER$"
  pid="$(pgrep -f "$pattern" | head -n 1 || true)"
  if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
    echo "$pid" >"$pid_file"
    return 0
  fi
  nohup setsid --fork --wait bash "$ROOT_DIR/scripts/run/interactive_ui_command_server.sh" \
    "$entrypoint" "$LOG_DIR" "$AW_CONTAINER" \
    >"$LOG_DIR/ui-command-server.log" 2>&1 </dev/null &
  for _ in {1..30}; do
    pid="$(pgrep -f "$pattern" | head -n 1 || true)"
    if [[ -s "$LOG_DIR/ui-command.status" && -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
      echo "$pid" >"$pid_file"
      return 0
    fi
    sleep 0.1
  done
  die "RViz command dispatcher did not stay running; see $LOG_DIR/ui-command-server.log"
}

recover_start_ready() {
  [[ -f "$LOG_DIR/START_READY" ]] && return 0
  local planner=/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner
  local pair node key expected actual
  echo "Checking the interrupted startup before marking it ready..."
  ros_exec 'python3 /project/scripts/run/verify_bridge_topics.py --fast' \
    | tee "$LOG_DIR/start-recovery-bridge-topics.jsonl" || die "Bridge streams failed recovery checks"
  ros_exec 'python3 /project/scripts/run/interactive_ros_check.py wait-localization --timeout 30' \
    | tee "$LOG_DIR/start-recovery-localization.jsonl" || die "Localization failed recovery checks"
  if [[ "$INTERACTIVE_MAP_NAME" == Town03 ]]; then
    # Complete the interrupted non-safety settings only in a stopped session.
    # Keep drivable-area checks enabled; never relax them in recovery.
    ros_exec 'python3 /project/scripts/run/interactive_ros_check.py status' \
      >"$LOG_DIR/start-recovery-status.jsonl" || die "Cannot check operation mode"
    jq -se '([.[] | select(.topic == "mode") | .mode][-1] == 1) and ([.[] | select(.topic == "odom") | .speed_mps][-1] | abs < 0.1)' \
      "$LOG_DIR/start-recovery-status.jsonl" >/dev/null || die "Startup recovery requires STOP and a stationary Ego"
    actual="$(ros_exec "ros2 param get $planner side_shift.drivable_area_check_mode" | sed -n 's/^.* value is: //p')"
    [[ "$actual" == 1 || "$actual" == 2 ]] || die "Startup recovery requires an enabled Side Shift drivable-area check"
    while IFS='|' read -r node key expected; do
      actual="$(ros_exec "ros2 param get $node $key" | sed -n 's/^.* value is: //p')"
      if [[ "$actual" != "$expected" ]]; then
        ros_exec "ros2 param set $node $key $expected" | tee -a "$LOG_DIR/start-recovery-parameters.log" | grep -Fq 'Set parameter successful' || \
          die "Cannot restore startup parameter $node $key"
        actual="$(ros_exec "ros2 param get $node $key" | sed -n 's/^.* value is: //p')"
      fi
      [[ "$actual" == "$expected" ]] || \
        die "Interrupted startup left $node $key as '$actual' (expected '$expected'); cannot mark ready"
    done <<EOF
$planner|goal_planner.goal_search.parking_policy|right_side
$planner|goal_planner.pull_over.minimum_request_length|60.0
$planner|side_shift.min_shifting_speed|1.0
$planner|side_shift.shifting_lateral_jerk|0.5
$planner|side_shift.min_distance_to_start_shifting|1.0
/system/mrm_comfortable_stop_operator|min_acceleration|-2.0
/system/mrm_comfortable_stop_operator|min_jerk|-1.0
EOF
  fi
  printf 'startup recovery checks passed\n' >"$LOG_DIR/START_READY.tmp" || die "Cannot record startup readiness"
  mv "$LOG_DIR/START_READY.tmp" "$LOG_DIR/START_READY" || die "Cannot finalize startup readiness"
}

reuse_current_session() {
  local requested_runtime_mode="$CARLA_RENDER_MODE"
  [[ -e "$CURRENT_LINK/state.env" ]] || return 1
  # shellcheck disable=SC1090
  INTERACTIVE_LOCALIZATION_MODE=ndt
  INTERACTIVE_CROWN_TORQUE_SCALE=1.0
  source "$CURRENT_LINK/state.env"
  export CARLA_RENDER_MODE="${INTERACTIVE_RENDER_MODE:-gui}"
  LOG_DIR="$INTERACTIVE_LOG_DIR"
  AW_CONTAINER="$INTERACTIVE_AW_CONTAINER"
  CARLA_CONTAINER="$INTERACTIVE_CARLA_CONTAINER"
  INTERACTIVE_MAP_NAME="${INTERACTIVE_MAP_NAME:-Town01}"
  INTERACTIVE_SIGNAL_MODE="${INTERACTIVE_SIGNAL_MODE:-off}"
  configure_map
  INTERACTIVE_CARLA_STARTED="${INTERACTIVE_CARLA_STARTED:-1}"
  container_running "$AW_CONTAINER" || return 1
  [[ -z "$REQUESTED_CROWN_TORQUE_SCALE" || "$REQUESTED_CROWN_TORQUE_SCALE" == "$INTERACTIVE_CROWN_TORQUE_SCALE" ]] || \
    die "Changing Crown torque scale requires a new V4 session"
  [[ -z "$REQUESTED_LOCALIZATION_MODE" || "$REQUESTED_LOCALIZATION_MODE" == "$INTERACTIVE_LOCALIZATION_MODE" ]] || \
    die "Active session uses $INTERACTIVE_LOCALIZATION_MODE localization; changing modes requires a new session"
  [[ "$CARLA_RENDER_MODE" == "$requested_runtime_mode" ]] || die "Stop the active $CARLA_RENDER_MODE session before changing to $requested_runtime_mode"
  container_running "$CARLA_CONTAINER" || die "Managed Autoware is running but its CARLA container is stopped"
  [[ "$INTERACTIVE_MAP_NAME" == "${INTERACTIVE_MAP:-Town03}" ]] || \
    die "A $INTERACTIVE_MAP_NAME session is running; stop it before starting ${INTERACTIVE_MAP:-Town03}"

  if [[ "$INTERACTIVE_MAP_NAME" == Town03 && -n "$TOWN03_MAP_VARIANT_FROM_ENV" ]]; then
    local active_map active_hash wanted_hash
    active_map="$(docker exec "$AW_CONTAINER" bash -lc 'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; ros2 param get /map/lanelet2_map_loader lanelet2_map_path' | sed -n 's/^String value is: //p')"
    [[ -n "$active_map" ]] || die "Cannot identify the currently loaded map; preserving the session"
    active_hash="$(docker exec "$AW_CONTAINER" sha256sum "$active_map" | cut -d' ' -f1)"
    case "$TOWN03_MAP_VARIANT" in
      original) wanted_hash="$(docker exec "$AW_CONTAINER" sha256sum /home/aw/autoware_map/Town03/lanelet2_map.osm | cut -d' ' -f1)" ;;
      corrected_v4) wanted_hash=119179adb3d2c14b039d6c51b4be51246298674c8ad9f505ca6306d2ed3d29d0 ;;
      *) die "TOWN03_MAP_VARIANT must be original or corrected_v4" ;;
    esac
    [[ "$active_hash" == "$wanted_hash" ]] || die "Running Town03 map differs from requested variant; preserve or safely restart the session"
  fi

  local image aw_image launch_pid bridge_pid rviz_pid manager_pid camera_pid phase rain_parking_args=""
  [[ "$INTERACTIVE_MAP_NAME" == Town03 ]] && \
    rain_parking_args="--rain-parking-geometry /project/config/maps/town03_parking_lanes.json"
  image="$(docker inspect -f '{{.Config.Image}}' "$CARLA_CONTAINER")"
  [[ "$image" == "carlasim/carla:0.9.15" ]] || die "Managed CARLA has unexpected image: $image"
  aw_image="$(docker inspect -f '{{.Config.Image}}' "$AW_CONTAINER")"
  [[ "$aw_image" == "$AUTOWARE_IMAGE" ]] || die "Managed Autoware has unexpected image: $aw_image"
  docker exec "$AW_CONTAINER" python3 -c \
    "import carla,json; c=carla.Client('127.0.0.1',2000); c.set_timeout(5.0); w=c.get_world(); m=w.get_map().name; s=w.get_snapshot(); print(json.dumps({'event':'carla_rpc_check','map':m,'frame':s.frame,'result':'PASS'}),flush=True); assert m.endswith('$CARLA_MAP_SUFFIX'), f'unexpected CARLA map: {m}'" \
    | tee "$LOG_DIR/start-reuse-carla-readiness.jsonl" || \
    die "Managed CARLA RPC is unavailable; preserving current containers"
  launch_pid="$(docker exec "$AW_CONTAINER" pgrep -of 'town01_interactive_mission.launch.xml' || true)"
  # ros2 launch can remain alive after its tick-owner child has crashed.
  bridge_pid="$(docker exec "$AW_CONTAINER" pgrep -of '^python3 /project/scripts/run/persistent_carla_interface.py([[:space:]]|$)' || true)"
  rviz_pid="$(docker exec "$AW_CONTAINER" pgrep -x rviz2 || true)"
  manager_pid="$(docker exec "$AW_CONTAINER" pgrep -of '^python3 /project/scripts/run/interactive_pose_manager.py' || true)"
  camera_pid="$(docker exec "$AW_CONTAINER" pgrep -of '^python3 /project/scripts/run/follow_ego_camera.py' || true)"
  [[ -n "$launch_pid" ]] || die "Managed Autoware launch is missing; refusing to start a duplicate full stack"
  start_ui_dispatcher
  if ! docker exec "$AW_CONTAINER" bash -lc \
    'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; ros2 node list | grep -Fxq /planning/mission_planning/mission_planner'; then
    die "Autoware mission planner is not running; stop this broken session and start it again before setting a Goal"
  fi
  if [[ "$INTERACTIVE_MAP_NAME" == Town03 ]]; then
    local loaded_goal_connector_radius
    loaded_goal_connector_radius="$(ros_exec 'ros2 param get /planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner refine_goal_search_radius_range' | sed -n 's/^.* value is: //p')"
    [[ "$loaded_goal_connector_radius" == '0.0' ]] || \
      die "Running Town03 BPP has the old constructor goal connector ($loaded_goal_connector_radius); containers preserved. Use normal stop/start to load the corrected configuration"
  fi
  if [[ -z "$bridge_pid" ]]; then
    phase="$(jq -r '.phase // empty' "$LOG_DIR/iteration-state.json" 2>/dev/null || true)"
    if [[ "$phase" == "REPOSITIONING" ]]; then
      echo "Interactive session is already repositioning; no processes were started."
      return 0
    fi
    ros_exec 'python3 -c "import sys; sys.path.insert(0, \"/project/scripts/run\"); from simulation_pause_barrier import record_unconfirmed_pause; record_unconfirmed_pause(\"/interactive_logs\", \"CARLA bridge tick-owner process is missing\")"' \
      >"$LOG_DIR/start-reuse-stop-unconfirmed.log" 2>&1 || true
    die "Managed bridge is not running; refusing to create a second tick owner"
  fi
  if [[ -z "$manager_pid" ]]; then
    docker exec -d "$AW_CONTAINER" bash -lc \
      "source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; exec python3 /project/scripts/run/interactive_pose_manager.py --phase persistent --log-dir /interactive_logs --map-path /home/aw/autoware_map/$INTERACTIVE_MAP_NAME/lanelet2_map.osm --carla-map-suffix $CARLA_MAP_SUFFIX $rain_parking_args $SAME_GOAL_LC_FALLBACK_ARGS $FRONT_VEHICLE_RESPONSE_ARGS $PASSENGER_SIMPLE_ARGS > /tmp/interactive-persistent-manager.log 2>&1"
    wait_for_log /tmp/interactive-persistent-manager.log '"event": "manager_started"' 20 || \
      die "Could not start the missing interactive pose manager"
  fi
  docker exec "$AW_CONTAINER" pgrep -f \
    '^python3 /project/scripts/run/carla_traffic_manager.py' >/dev/null 2>&1 || \
    die "Traffic Manager is missing from a synchronous session; restart the session"
  start_pedestrian_tool_listener
  [[ "$INTERACTIVE_SIGNAL_MODE" != carla ]] || start_signal_publisher
  if [[ -z "$camera_pid" ]]; then
    start_camera_follower || die "Could not start CARLA spectator follow helper"
  fi
  if [[ -z "$rviz_pid" ]]; then
    ensure_rviz_panel_plugin
    docker exec -d "$AW_CONTAINER" bash -lc \
      'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; source /tmp/interactive-rviz-overlay/install/setup.bash; exec rviz2 -d /interactive_logs/interactive.rviz --ros-args -p use_sim_time:=True --params-file /opt/autoware/sample_vehicle_description/share/sample_vehicle_description/config/vehicle_info.param.yaml -r /initialpose:=/interactive/start_pose -r /planning/mission_planning/goal:=/interactive/goal_pose -r /rviz/routing/rough_goal:=/interactive/goal_pose -r /api/operation_mode/change_to_autonomous:=/interactive/disabled_rviz_mode/change_to_autonomous -r /api/operation_mode/change_to_stop:=/interactive/disabled_rviz_mode/change_to_stop -r /api/operation_mode/change_to_local:=/interactive/disabled_rviz_mode/change_to_local -r /api/operation_mode/change_to_remote:=/interactive/disabled_rviz_mode/change_to_remote -r /api/operation_mode/enable_autoware_control:=/interactive/disabled_rviz_mode/enable_autoware_control -r /api/operation_mode/disable_autoware_control:=/interactive/disabled_rviz_mode/disable_autoware_control > /tmp/interactive-persistent-rviz.log 2>&1'
    wait_for_stable_process '(^|/)rviz2([[:space:]]|$)' 60 5 || \
      die "Could not restore RViz; see /tmp/interactive-persistent-rviz.log in $AW_CONTAINER"
    rviz_pid="$(docker exec "$AW_CONTAINER" pgrep -x rviz2 || true)"
  fi
  recover_start_ready
  if [[ -n "$REQUESTED_EGO_MODEL" ]]; then
    [[ "$INTERACTIVE_LOCALIZATION_MODE" != carla_ground_truth || "$REQUESTED_EGO_MODEL" == vehicle.ford.crown ]] || \
      die "CARLA ground-truth localization currently requires the measured Ford Crown rear axle offset"
    [[ "$REQUESTED_EGO_MODEL" =~ ^vehicle\.[a-z0-9_.]+$ ]] || die "Invalid EGO_VEHICLE_MODEL"
    local vehicle_variant
    vehicle_variant="$(cat "$LOG_DIR/vehicle-config-variant" 2>/dev/null || printf standard)"
    if [[ "$REQUESTED_EGO_MODEL" == vehicle.ford.crown && "$vehicle_variant" != ford_crown ]] || \
       [[ "$REQUESTED_EGO_MODEL" != vehicle.ford.crown && "$vehicle_variant" == ford_crown ]]; then
      die "Changing between Ford Crown and another vehicle requires a new session for matching vehicle geometry and sensor TF"
    fi
    ros_exec 'python3 /project/scripts/run/interactive_ros_check.py status' >"$LOG_DIR/vehicle-selection-status.jsonl" || die "Cannot check vehicle selection safety"
    jq -se '([.[] | select(.topic == "mode") | .mode][-1] == 1) and ([.[] | select(.topic == "route") | .state][-1] == 1) and ([.[] | select(.topic == "odom") | .speed_mps][-1] | abs < 0.1)' "$LOG_DIR/vehicle-selection-status.jsonl" >/dev/null || die "Vehicle selection requires STOP, an unset route and a stationary Ego"
    docker exec "$AW_CONTAINER" python3 -c 'import carla,sys; c=carla.Client("localhost",2000);c.set_timeout(5); w=c.get_world(); assert w.get_weather().precipitation < 1; b=w.get_blueprint_library().filter(sys.argv[1]); assert len(b)==1 and b[0].id==sys.argv[1]; print("vehicle selection validated:", b[0].id)' "$REQUESTED_EGO_MODEL" || die "Blueprint missing or weather is not clear"
    printf '%s\n' "$REQUESTED_EGO_MODEL" >"$LOG_DIR/ego-vehicle-model.tmp" || die "Cannot stage vehicle selection"
    mv "$LOG_DIR/ego-vehicle-model.tmp" "$LOG_DIR/ego-vehicle-model" || die "Cannot stage vehicle selection"
    echo "Vehicle selected for the next stopped Start apply: $REQUESTED_EGO_MODEL"
  fi
  echo "START REUSED — CARLA kept: $CARLA_CONTAINER ($(docker inspect -f '{{.Id}}' "$CARLA_CONTAINER"))"
  echo "Autoware kept: $AW_CONTAINER (launch PID $launch_pid); RViz PID $rviz_pid; bridge PID $bridge_pid"
  echo "Use the Interactive Driving panel in RViz."
}

apply_requested_lidar_candidate_after_reuse_check() {
  local reused="$1" requested="$2" explicitly_requested="$3"
  if [[ "$reused" == 1 ]]; then
    if [[ -n "$explicitly_requested" && "$INTERACTIVE_CARLA_LIDAR_CANDIDATE" != "$requested" ]]; then
      die "Active session uses LiDAR candidate '$INTERACTIVE_CARLA_LIDAR_CANDIDATE'; stop it before selecting '$requested'"
    fi
    return 0
  fi
  # reuse_current_session sources the old state.env even when its container is
  # stale. Restore the caller's requested profile before preparing a new run.
  INTERACTIVE_CARLA_LIDAR_CANDIDATE="$requested"
}

sync_logs() {
  [[ -n "$LOG_DIR" && -d "$LOG_DIR" && -n "$AW_CONTAINER" ]] || return 0
  docker inspect "$AW_CONTAINER" >/dev/null 2>&1 || return 0
  local source_file target temporary
  local -a sources=(/tmp/interactive-persistent-autoware.log /tmp/interactive-persistent-camera.log /tmp/interactive-persistent-manager.log /tmp/interactive-pedestrian-tool.log /tmp/interactive-traffic-manager.log)
  local -a bridge_logs=()
  if container_running "$AW_CONTAINER"; then
    mapfile -t bridge_logs < <(docker exec "$AW_CONTAINER" find /tmp -maxdepth 1 -type f -name 'interactive-persistent-bridge-*.log' 2>/dev/null || true)
    sources+=("${bridge_logs[@]}")
  else
    if [[ "$INTERACTIVE_LOCALIZATION_MODE" == carla_ground_truth ]]; then
      sources+=("/tmp/interactive-persistent-bridge-0.log")
    else
      sources+=("/tmp/interactive-persistent-bridge-$INTERACTIVE_ITERATION.log")
    fi
  fi
  for source_file in "${sources[@]}"; do
    target="$LOG_DIR/$(basename "$source_file")"
    temporary="$target.tmp.$$"
    # docker cp may fail with nested read-only map/config bind mounts.
    if container_running "$AW_CONTAINER" && docker exec "$AW_CONTAINER" cat "$source_file" >"$temporary" 2>/dev/null; then
      mv "$temporary" "$target"
    elif docker cp "$AW_CONTAINER:$source_file" "$temporary" >/dev/null 2>&1; then
      mv "$temporary" "$target"
    else
      rm -f "$temporary"
    fi
  done
  docker inspect "$AW_CONTAINER" >"$LOG_DIR/autoware-container-inspect.json" 2>/dev/null || true
  docker logs --since "$INTERACTIVE_START_ISO" "$CARLA_CONTAINER" >"$LOG_DIR/carla.log" 2>&1 || true
}

show_failure() {
  local exit_code=$?
  set +e
  drive_trace_event failure_handler_started "$CURRENT_ACTION"
  if [[ -n "$AW_CONTAINER" ]] && container_running "$AW_CONTAINER"; then
    if [[ "${DRIVE_ACTION_ACTIVE:-0}" == 1 ]]; then
      drive_trace_event safety_stop_request_started
      ros_exec 'python3 /project/scripts/run/mode_command.py stop' \
        >>"$LOG_DIR/gui-drive-failure-stop.log" 2>&1 || true
      drive_trace_event safety_stop_request_returned "$?"
    fi
    docker exec "$AW_CONTAINER" pkill -INT -f \
      '^python3 /project/scripts/run/interactive_collision_guard.py' >/dev/null 2>&1 || true
    sleep 1
  fi
  stop_drive_trace
  sync_logs
  echo "Persistent interactive demo failed during: $CURRENT_ACTION" >&2
  echo "Inspect with: $0 status" >&2
  echo "Stop cleanly with: $0 stop" >&2
  exit "$exit_code"
}

start_bridge() {
  local iteration="$1" spawn="$2" log max_throttle=0.4 accel_map_arg="" ego_model axle_arg=""
  ego_model="$(cat "$LOG_DIR/ego-vehicle-model" 2>/dev/null || printf '%s' "${REQUESTED_EGO_MODEL:-vehicle.toyota.prius}")"
  [[ "$ego_model" =~ ^vehicle\.[a-z0-9_.]+$ ]] || die "Invalid staged vehicle blueprint"
  [[ "$ego_model" != vehicle.ford.crown ]] || axle_arg="ego_rear_axle_offset:=1.14294"
  if [[ "$INTERACTIVE_MAP_NAME" == Town03 ]]; then
    max_throttle="$(town03_profile_value max_throttle)"
    accel_map_arg="accel_map:=/project/config/maps/town03_prius_accel_map.csv"
    if [[ "$ego_model" == vehicle.ford.crown ]]; then
      accel_map_arg="accel_map:=/project/config/vehicles/ford_crown/accel_hill_map.csv"
      max_throttle=0.7
    fi
  fi
  log="/tmp/interactive-persistent-bridge-$iteration.log"
  docker exec -d "$AW_CONTAINER" bash -lc \
    "source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; exec ros2 launch /project/launch/town01_persistent_bridge.launch.py spawn_point:=\"$spawn\" carla_map:=$CARLA_MAP_NAME sensor_mapping_file:=/interactive_logs/sensor_mapping.yaml ego_vehicle_model:=$ego_model $axle_arg max_throttle:=$max_throttle $accel_map_arg > $log 2>&1"
  wait_for_log "$log" "[CARLA READY] WORLD READY: PASS" 150
  wait_for_log "$log" "[PERSISTENT CLOCK]" 10
  if [[ "$ego_model" == vehicle.ford.crown && "$INTERACTIVE_CROWN_TORQUE_SCALE" == 1.5 ]]; then
    # Reuse the stopped-Ego check, original-curve backup and readback.
    CURRENT_ACTION="applying default Crown torque after spawn standstill"
    docker exec "$AW_CONTAINER" python3 /project/scripts/run/carla_ego_torque.py apply --wait-for-settle \
      2> >(tee "$LOG_DIR/iteration-$iteration-ego-torque.stderr.log" >&2) \
      | tee "$LOG_DIR/iteration-$iteration-ego-torque.json"
  fi
}

stop_bridge() {
  local bridge_pattern='[t]own01_persistent_bridge.launch.py|[p]ersistent_carla_interface.py'
  local converter_pattern='^/opt/autoware/autoware_raw_vehicle_cmd_converter/lib/autoware_raw_vehicle_cmd_converter/autoware_raw_vehicle_cmd_converter_node([[:space:]]|$)'
  local log="$LOG_DIR/iteration-$INTERACTIVE_ITERATION-bridge-after-stop.log"
  docker exec "$AW_CONTAINER" pkill -INT -f \
    '/opt/ros/jazzy/bin/ros2 launch /project/launch/town01_persistent_bridge.launch.py' || true
  docker exec "$AW_CONTAINER" bash -c '
    wait_gone() {
      local deadline=$((SECONDS + $2)) status
      while :; do
        pgrep -af -- "$1"
        status=$?
        case "$status" in
          1) return 0 ;;
          0) (( SECONDS < deadline )) || return 1 ;;
          *) return "$status" ;;
        esac
        sleep 0.2
      done
    }
    wait_gone "$1" 7 || exit $?
    # A separately restarted converter is not a child of the bridge launch.
    pkill -INT -f -- "$2"
    status=$?
    (( status <= 1 )) || exit "$status"
    wait_gone "$2" 2
  ' bridge-shutdown "$bridge_pattern" "$converter_pattern" >"$log" 2>&1 || \
    die "Bridge process shutdown could not be confirmed; see $log"
}

stop_camera_follower() {
  docker exec "$AW_CONTAINER" pkill -INT -f \
    '^python3 /project/scripts/run/follow_ego_camera.py' >/dev/null 2>&1 || true
  sleep 1
}

start_camera_follower() {
  [[ "$CARLA_RENDER_MODE" == gui ]] || return 0
  docker exec "$AW_CONTAINER" bash -lc ': > /tmp/interactive-persistent-camera.log'
  docker exec -d "$AW_CONTAINER" bash -lc \
    'exec python3 /project/scripts/run/follow_ego_camera.py --distance 8 --height 4 --pitch -15 > /tmp/interactive-persistent-camera.log 2>&1'
  wait_for_log /tmp/interactive-persistent-camera.log '"result": "PASS"' 20
}

record_process_snapshot() {
  local label="$1" processes container_id
  container_id="$(docker inspect -f '{{.Id}}' "$AW_CONTAINER")"
  processes="$(docker exec "$AW_CONTAINER" ps -eo pid,lstart,args | grep -E \
    'town01_interactive_mission.launch.xml|town01_persistent_bridge.launch.py|persistent_carla_interface.py|/rviz2/rviz2|pose_initializer|control_container' | grep -v grep || true)"
  jq -cn --arg label "$label" --argjson iteration "$INTERACTIVE_ITERATION" \
    --arg container_id "$container_id" --arg processes "$processes" \
    '{label:$label,iteration:$iteration,container_id:$container_id,processes:($processes|split("\n"))}' \
    >>"$LOG_DIR/persistence-processes.jsonl"
}

record_gpu_snapshot() {
  command -v nvidia-smi >/dev/null 2>&1 || return 0
  nvidia-smi >"$LOG_DIR/nvidia-smi-after-start.txt" 2>&1 || true
  nvidia-smi --query-gpu=timestamp,utilization.gpu,memory.used,memory.total,power.draw \
    --format=csv,noheader >"$LOG_DIR/gpu-after-start.csv" 2>&1 || true
}

start_collision_guard() {
  local generation="$1" attempt_id="$2" log="/interactive_logs/$2-collision.jsonl"
  docker exec "$AW_CONTAINER" pkill -INT -f \
    '^python3 /project/scripts/run/interactive_collision_guard.py' >/dev/null 2>&1 || true
  docker exec -d "$AW_CONTAINER" bash -lc \
    "exec python3 /project/scripts/run/interactive_collision_guard.py --iteration $INTERACTIVE_ITERATION --goal-generation $generation > $log 2>&1"
  wait_for_log "$log" '"event": "collision_guard_ready"' 15
}

start_signal_publisher() {
  [[ "$INTERACTIVE_SIGNAL_MODE" == carla ]] || return 0
  if docker exec "$AW_CONTAINER" pgrep -f \
    '^python3 /project/scripts/run/publish_carla_signals.py' >/dev/null 2>&1; then
    return 0
  fi
  local manifest=/project/maps/Town03_signal_ground_truth/lanelet2_map.manifest.json
  if [[ -f "$LOG_DIR/maps/Town03/lanelet2_map.manifest.json" ]]; then
    manifest=/interactive_logs/maps/Town03/lanelet2_map.manifest.json
  fi
  docker exec -d "$AW_CONTAINER" bash -lc \
    "source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; exec python3 /project/scripts/run/publish_carla_signals.py $manifest /home/aw/autoware_map/Town03/lanelet2_map.osm --cycle ${TOWN03_SIGNAL_CYCLE_S:-20} > /interactive_logs/carla-signals.jsonl 2>&1"
  wait_for_log /interactive_logs/carla-signals.jsonl '"event": "signal"' 20 || \
    die "Town03 CARLA signal publisher failed; see $LOG_DIR/carla-signals.jsonl"
}

stop_collision_guard() {
  local generation="$1" attempt_id="$2" log="$LOG_DIR/$2-collision.jsonl" deadline
  docker exec "$AW_CONTAINER" pkill -INT -f \
    '^python3 /project/scripts/run/interactive_collision_guard.py' >/dev/null 2>&1 || true
  deadline=$((SECONDS + 15))
  while (( SECONDS < deadline )); do
    grep -Fq '"event": "collision_guard_result"' "$log" 2>/dev/null && break
    sleep 1
  done
  grep -Eq '"event": "collision_guard_result".*"collision_count": 0.*"result": "PASS"' "$log"
}

build_v4_source_overlay() {
  local name=$1 cache=$2 image="$AUTOWARE_IMAGE"
  mkdir -p "$cache"
  docker run --rm --network none --entrypoint bash --user "$(id -u):$(id -g)" \
    -e HOME=/tmp -v "$ROOT_DIR/third_party/v4_overlays/$name:/overlay-source:ro" \
    -v "$cache:/tmp/v4-$name:rw" "$image" -c '
      set -eo pipefail
      source /opt/ros/jazzy/setup.bash
      source /opt/autoware/setup.bash
      cd "/tmp/v4-$1"
      exec 9>.build.lock
      flock -x 9
      MAKEFLAGS=-j2 colcon --log-base build-logs build --base-paths /overlay-source \
        --merge-install --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
    ' _ "$name"
}

start_demo() {
  local requested_render_mode="$CARLA_RENDER_MODE"
  local requested_ground_truth_objects="$INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS"
  local requested_lidar_candidate="$INTERACTIVE_CARLA_LIDAR_CANDIDATE"
  local lidar_candidate_was_explicit="$INTERACTIVE_CARLA_LIDAR_CANDIDATE_FROM_ENV"
  local requested_entrypoint
  requested_entrypoint="$(interactive_resolve_session_entrypoint "$ROOT_DIR" "${INTERACTIVE_ENTRYPOINT:-$0}")" || \
    die "Unsupported session entrypoint"
  local requested_map="${INTERACTIVE_MAP:-Town03}"
  local requested_signal_mode="${INTERACTIVE_SIGNAL_MODE:-off}"
  if [[ -z "$INTERACTIVE_SIGNAL_MODE_FROM_ENV" && "$requested_map" == Town03 ]]; then
    requested_signal_mode="$(town03_profile_value signal_mode)"
  fi
  case "${REQUESTED_CROWN_TORQUE_SCALE:-1.5}" in
    1.0|1.5) ;;
    *) die "INTERACTIVE_CROWN_TORQUE_SCALE must be 1.0 or 1.5" ;;
  esac
  CURRENT_ACTION="checking for a reusable interactive session"
  if reuse_current_session; then
    [[ -z "$INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS_FROM_ENV" || \
       "$INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS" == "$requested_ground_truth_objects" ]] || \
      die "Stop the active session before changing its vehicle object source"
    apply_requested_lidar_candidate_after_reuse_check 1 "$requested_lidar_candidate" "$lidar_candidate_was_explicit"
    [[ "$CARLA_RENDER_MODE" == "$requested_render_mode" ]] || die "Stop the active session before changing render mode"
    [[ -z "$INTERACTIVE_SIGNAL_MODE_FROM_ENV" || "$INTERACTIVE_SIGNAL_MODE" == "$requested_signal_mode" ]] || \
      die "Running session uses signal mode $INTERACTIVE_SIGNAL_MODE; stop it before changing to $requested_signal_mode"
    return 0
  fi
  apply_requested_lidar_candidate_after_reuse_check 0 "$requested_lidar_candidate" "$lidar_candidate_was_explicit"
  INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS="$requested_ground_truth_objects"
  # reuse_current_session loads the saved session's map while checking whether
  # that session is still alive.  If it is stale, honor this invocation's map
  # choice instead of silently starting the previous map again.
  export CARLA_RENDER_MODE="$requested_render_mode"
  INTERACTIVE_MAP_NAME="$requested_map"
  INTERACTIVE_SIGNAL_MODE="$requested_signal_mode"
  configure_map
  if [[ "$INTERACTIVE_MAP_NAME" == Town03 && -z "$REQUESTED_EGO_MODEL" ]]; then
    REQUESTED_EGO_MODEL="$(town03_profile_value ego_vehicle_model)"
  fi
  INTERACTIVE_CROWN_TORQUE_SCALE="${REQUESTED_CROWN_TORQUE_SCALE:-1.5}"
  INTERACTIVE_LOCALIZATION_MODE="${REQUESTED_LOCALIZATION_MODE:-$([[ "$INTERACTIVE_MAP_NAME" == Town03 && "$TOWN03_MAP_VARIANT" == corrected_v4 ]] && echo carla_ground_truth || echo ndt)}"
  case "$INTERACTIVE_LOCALIZATION_MODE" in
    ndt) ;;
    carla_ground_truth)
      [[ "$REQUESTED_EGO_MODEL" == vehicle.ford.crown ]] || \
        die "CARLA ground-truth localization currently requires the measured Ford Crown rear axle offset"
      ;;
    *) die "INTERACTIVE_LOCALIZATION_MODE must be ndt or carla_ground_truth" ;;
  esac
  case "$INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS" in
    0) ;;
    1)
      [[ "$INTERACTIVE_MAP_NAME" == Town03 && "$TOWN03_MAP_VARIANT" == corrected_v4 && \
         "$INTERACTIVE_LOCALIZATION_MODE" == carla_ground_truth && \
         "$INTERACTIVE_FRONT_VEHICLE_CANDIDATE" == centerpoint_tiny ]] || \
        die "Ground truth vehicle objects require Town03 corrected_v4 with CenterPoint Tiny and CARLA localization"
      ;;
    *) die "INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS must be 0 or 1" ;;
  esac
  CURRENT_ACTION="preflight conflict checks"; preflight
  INTERACTIVE_SESSION_ENTRYPOINT="$requested_entrypoint"
  mkdir -p "$LOG_ROOT"
  local stamp="$(date +%Y%m%d-%H%M%S)"
  LOG_DIR="$LOG_ROOT/interactive-persistent-$stamp"
  AW_CONTAINER="aw_interactive_persistent_$stamp"
  CARLA_CONTAINER="$CARLA_CONTAINER_DEFAULT"
  INTERACTIVE_PHASE="SELECT_START"; INTERACTIVE_ITERATION=0
  if [[ "$INTERACTIVE_MAP_NAME" == "Town10HD" ]]; then
    # CARLA spawn point 6 was checked against Town10HD's Lanelet2 road geometry.
    PREVIEW_SPAWN="-110.964,59.689,0.600,0,0,90.64"
    INTERACTIVE_START_X="-110.964"; INTERACTIVE_START_Y="59.689"
  elif [[ "$INTERACTIVE_MAP_NAME" == "Town03" ]]; then
    PREVIEW_SPAWN="$(town03_profile_value preview_spawn)"
    IFS=, read -r INTERACTIVE_START_X INTERACTIVE_START_Y _ <<<"$PREVIEW_SPAWN"
  else
    PREVIEW_SPAWN="229.781677,2.020112,0.3,0,0,0"
    INTERACTIVE_START_X="229.781677"; INTERACTIVE_START_Y="2.020112"
  fi
  INTERACTIVE_SPAWN_POINT="$PREVIEW_SPAWN"
  INTERACTIVE_START_ISO="$(date --iso-8601=seconds)"
  mkdir -p "$LOG_DIR"
  record_runtime_code_versions
  write_state; write_iteration_state SELECT_START
  local planning_config="$ROOT_DIR/config/interactive_planning_common.param.yaml"
  local signal_map_mount=()
  local control_config_mount=()
  local candidate_model_mount=()
  local candidate_bpp_source=""
  local candidate_data_path=""
  local sensor_mapping_source="/opt/autoware/autoware_carla_interface/share/autoware_carla_interface/config/sensor_mapping_light_weight.yaml"
  local vehicle_config_mount=()
  local rain_parking_args=""
  local route_lane_change_left="false" route_lane_change_right="false"
  local full_lane_avoidance="false"
  if [[ "$INTERACTIVE_CARLA_LIDAR_CANDIDATE" == long_range_900k ]]; then
    sensor_mapping_source="/project/config/candidates/town03_front_vehicle_long_range_lidar.yaml"
  fi
  if [[ "${CROWN_EARLY_LIDAR_DENSITY:-1}" == 1 && "$INTERACTIVE_CARLA_LIDAR_CANDIDATE" != long_range_900k ]]; then
    case "${CROWN_EARLY_LIDAR_PPS:-600000}" in
      900000) sensor_mapping_source="/project/config/candidates/light-weight-dense.yaml" ;;
      600000) sensor_mapping_source="/project/config/candidates/light-weight-600k.yaml" ;;
      *) die "CROWN_EARLY_LIDAR_PPS must be 600000 or 900000" ;;
    esac
  fi
  if [[ -n "$REQUESTED_EGO_MODEL" ]]; then
    [[ "$REQUESTED_EGO_MODEL" =~ ^vehicle\.[a-z0-9_.]+$ ]] || die "Invalid EGO_VEHICLE_MODEL"
    printf '%s\n' "$REQUESTED_EGO_MODEL" > "$LOG_DIR/ego-vehicle-model"
  fi
  if [[ "$REQUESTED_EGO_MODEL" == vehicle.ford.crown ]]; then
    [[ -f "$ROOT_DIR/config/vehicles/ford_crown/vehicle_info.param.yaml" && -f "$ROOT_DIR/config/vehicles/ford_crown/sensor_kit_calibration.yaml" ]] || die "Ford Crown vehicle configuration missing"
    vehicle_config_mount=(
      -v "$ROOT_DIR/config/vehicles/ford_crown/vehicle_info.param.yaml:/opt/autoware/sample_vehicle_description/share/sample_vehicle_description/config/vehicle_info.param.yaml:ro"
      -v "$ROOT_DIR/config/vehicles/ford_crown/sensor_kit_calibration.yaml:/opt/autoware/carla_sensor_kit_description/share/carla_sensor_kit_description/config/sensor_kit_calibration.yaml:ro"
    )
    printf 'ford_crown\n' > "$LOG_DIR/vehicle-config-variant"
  fi
  if [[ "$INTERACTIVE_MAP_NAME" == "Town03" ]]; then
    planning_config="$ROOT_DIR/config/maps/town03_planning_common.param.yaml"
    route_lane_change_left="$(town03_profile_value route_lane_change_left)"
    route_lane_change_right="$(town03_profile_value route_lane_change_right)"
    [[ "$route_lane_change_left" =~ ^(True|False)$ && "$route_lane_change_right" =~ ^(True|False)$ ]] || \
      die "Town03 lane-change profile must contain boolean values"
    route_lane_change_left="${route_lane_change_left,,}"
    route_lane_change_right="${route_lane_change_right,,}"
    rain_parking_args="--rain-parking-geometry /project/config/maps/town03_parking_lanes.json"
  fi
  if [[ "$INTERACTIVE_SIGNAL_MODE" == carla ]]; then
    signal_map_mount=(-v "$ROOT_DIR/maps/Town03_signal_ground_truth/lanelet2_map.osm:/home/aw/autoware_map/Town03/lanelet2_map.osm:ro")
  fi
  if [[ "$INTERACTIVE_MAP_NAME" == Town03 ]]; then
    local speed_map_source="$MAP_DIR/lanelet2_map.osm" speed_manifest_args=()
    local speed_map_output="$LOG_DIR/maps/Town03/lanelet2_map.speed.osm"
    if [[ "$INTERACTIVE_SIGNAL_MODE" == carla ]]; then
      speed_map_source="$ROOT_DIR/maps/Town03_signal_ground_truth/lanelet2_map.osm"
      speed_manifest_args=(--signal-manifest "$ROOT_DIR/maps/Town03_signal_ground_truth/lanelet2_map.manifest.json")
    fi
    python3 "$ROOT_DIR/src/dynamic_routing/speed_limits.py" "$speed_map_source" \
      "$speed_map_output" --speed-kmh 60 "${speed_manifest_args[@]}" \
      >"$LOG_DIR/speed-limit-map.json"
    local parking_manifest_args=()
    [[ -f "${speed_map_output%.osm}.manifest.json" ]] && \
      parking_manifest_args=(--manifest "${speed_map_output%.osm}.manifest.json")
    python3 "$ROOT_DIR/scripts/maps/add_town03_parking_lanelets.py" \
      "$speed_map_output" "$ROOT_DIR/config/maps/town03_parking_lanes.json" \
      "$LOG_DIR/maps/Town03/lanelet2_map.osm" "${parking_manifest_args[@]}" \
      >"$LOG_DIR/parking-lanelet-map.json"
    if [[ "$TOWN03_MAP_VARIANT" == corrected_v4 ]]; then
      mv "$LOG_DIR/maps/Town03/lanelet2_map.osm" "$LOG_DIR/maps/Town03/lanelet2_map.base.osm"
      mv "$LOG_DIR/maps/Town03/lanelet2_map.manifest.json" "$LOG_DIR/maps/Town03/lanelet2_map.base.manifest.json"
      python3 "$ROOT_DIR/scripts/maps/select_town03_corrected_v4.py" \
        "$LOG_DIR/maps/Town03/lanelet2_map.base.osm" \
        "$ROOT_DIR/maps/Town03_corrected_v4/source/lanelet2_map.osm" \
        "$LOG_DIR/maps/Town03/lanelet2_map.osm" \
        --manifest "$LOG_DIR/maps/Town03/lanelet2_map.base.manifest.json" \
        >"$LOG_DIR/corrected-map-selection.json"
      case "${INTERACTIVE_FULL_LANE_AVOIDANCE:-1}" in
        0) ;;
        1)
          full_lane_avoidance="true"
          local motion_velocity_config_dir="/opt/autoware/autoware_launch/share/autoware_launch/config/planning/scenario_planning/lane_driving/motion_planning/motion_velocity_planner"
          local behavior_velocity_config_dir="/opt/autoware/autoware_launch/share/autoware_launch/config/planning/scenario_planning/lane_driving/behavior_planning/behavior_velocity_planner"
          local static_avoidance_config_dir="/opt/autoware/autoware_launch/share/autoware_launch/config/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/autoware_behavior_path_static_obstacle_avoidance_module"
          docker run --rm --network none --read-only --user "$(id -u):$(id -g)" \
            -v "$LOG_DIR:/session:rw" --entrypoint python3 "$AUTOWARE_IMAGE" \
            -c '
import sys
from pathlib import Path

import yaml

config_dir = Path(sys.argv[1])
output_dir = Path("/session")
slow_down_file = "obstacle_slow_down.param.yaml"
slow_down = yaml.safe_load((config_dir / slow_down_file).read_text())
planning = slow_down["/**"]["ros__parameters"]["obstacle_slow_down"]["slow_down_planning"]
planning["time_margin_on_target_velocity"] = 4.0
for side in ("left", "right"):
    stationary = planning["object_type_specified_params"]["default"][side]["static"]
    stationary.update(min_ego_velocity=3.0, max_ego_velocity=4.0)
(output_dir / slow_down_file).write_text(yaml.safe_dump(slow_down, sort_keys=False))

# ObstacleSlowDown excludes objects intersecting the trajectory centerline.
# Start braking earlier for those objects through the existing stop planner.
stop_file = "obstacle_stop.param.yaml"
stop = yaml.safe_load((config_dir / stop_file).read_text())
stop_planning = stop["/**"]["ros__parameters"]["obstacle_stop"]["stop_planning"]
stop_planning["stop_margin"] = max(8.0, stop_planning["stop_margin"])
if sys.argv[5] != "1":
    # LiDAR-only perception: any unrecognised points on the path are an obstacle.
    stop["/**"]["ros__parameters"]["obstacle_stop"]["obstacle_filtering"]["check_inside"]["pointcloud"] = True
(output_dir / stop_file).write_text(yaml.safe_dump(stop, sort_keys=False))

# With the stock 0 m margin the Crown rests 0.2-0.5 m before the line and has
# rolled up to 1.6 m past it on red. Plan the stop 2 m earlier.
light_file = "traffic_light.param.yaml"
light = yaml.safe_load((Path(sys.argv[4]) / light_file).read_text())
light["/**"]["ros__parameters"]["traffic_light"]["stop_margin"] = 2.0
(output_dir / light_file).write_text(yaml.safe_dump(light, sort_keys=False))

static_file = "static_obstacle_avoidance.param.yaml"
static_config = yaml.safe_load((Path(sys.argv[2]) / static_file).read_text())
avoidance = static_config["/**"]["ros__parameters"]["avoidance"]
avoidance["use_lane_type"] = "same_direction_lane"
avoidance["target_filtering"]["avoidance_for_ambiguous_vehicle"]["policy"] = "auto"
# LiDAR first sees a stopped car at about 70 m. The stock 3 s wait used most of that
# distance, so the car braked to about 1 m/s before it could start to pass.
avoidance["target_filtering"]["avoidance_for_ambiguous_vehicle"]["condition"]["th_stopped_time"] = 1.0
# Stop for a person (or an unclassified object); never steer around one.
avoidance["target_filtering"]["target_type"]["pedestrian"] = False
avoidance["target_filtering"]["target_type"]["unknown"] = False
# Pass a stopped car at 5 m/s (stock overlay 1.85) and return at 6 (3.0).
avoidance["avoidance"]["longitudinal"]["full_lane_departure_speed"] = 5.0
avoidance["avoidance"]["longitudinal"]["full_lane_return_speed"] = 6.0
avoidance["constraints"]["lateral"]["max_accel_values"] = [1.2, 1.2, 1.2]
compact_test = sys.argv[3]
if compact_test == "1":
    lateral = avoidance["constraints"]["lateral"]
    lateral["min_jerk_values"]["avoid"] = [0.25] * len(lateral["velocity"])
elif compact_test != "0":
    raise ValueError("INTERACTIVE_STATIC_AVOIDANCE_COMPACT_TEST must be 0 or 1")
(output_dir / static_file).write_text(yaml.safe_dump(static_config, sort_keys=False))
' "$motion_velocity_config_dir" "$static_avoidance_config_dir" "${INTERACTIVE_STATIC_AVOIDANCE_COMPACT_TEST:-0}" "$behavior_velocity_config_dir" "$INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS" || die "Failed to prepare obstacle approach parameters"
          ;;
        *) die "INTERACTIVE_FULL_LANE_AVOIDANCE must be 0 or 1" ;;
      esac
    fi
    signal_map_mount=(-v "$LOG_DIR/maps/Town03/lanelet2_map.osm:/home/aw/autoware_map/Town03/lanelet2_map.osm:ro")
    local longitudinal_config="$ROOT_DIR/config/maps/town03_longitudinal.param.yaml"
    if [[ "$REQUESTED_EGO_MODEL" == vehicle.ford.crown && "${CROWN_ISOLATED_FORCE:-1}" == 1 ]]; then
      # The force-brake trial can leave positive integral effort across a speed drop.
      local force_longitudinal_config="$LOG_DIR/crown-force-longitudinal.param.yaml"
      sed -E 's/^( *max_i_effort:).*/\1 0.1/' "$longitudinal_config" > "$force_longitudinal_config"
      longitudinal_config="$force_longitudinal_config"
    fi
    control_config_mount=(-v "$longitudinal_config:/opt/autoware/autoware_launch/share/autoware_launch/config/control/trajectory_follower/longitudinal/pid.param.yaml:ro")
    if [[ "$full_lane_avoidance" == true ]]; then
      control_config_mount+=(
        -v "$LOG_DIR/obstacle_slow_down.param.yaml:$motion_velocity_config_dir/obstacle_slow_down.param.yaml:ro"
        -v "$LOG_DIR/traffic_light.param.yaml:$behavior_velocity_config_dir/traffic_light.param.yaml:ro"
        -v "$LOG_DIR/obstacle_stop.param.yaml:$motion_velocity_config_dir/obstacle_stop.param.yaml:ro"
        -v "$LOG_DIR/static_obstacle_avoidance.param.yaml:$static_avoidance_config_dir/static_obstacle_avoidance.param.yaml:ro"
      )
    fi
    if [[ "$REQUESTED_EGO_MODEL" == vehicle.ford.crown ]]; then
      # Keep the installed defaults for every other planning node; the file's
      # exact node scope changes only Crown's final velocity-smoother launch.
      control_config_mount+=(-v "$ROOT_DIR/config/maps/town03_crown_velocity_smoother.param.yaml:/opt/autoware/autoware_launch/share/autoware_launch/config/planning/scenario_planning/common/autoware_velocity_smoother/velocity_smoother.param.yaml:ro")
    fi
    # parking_policy is constructor-only in the installed Goal Planner.
    control_config_mount+=(-v "$ROOT_DIR/config/maps/town03_v4_trajectory_checker.param.yaml:/opt/autoware/autoware_launch/share/autoware_launch/config/planning/scenario_planning/common/planning_validator/trajectory_checker.param.yaml:ro")
    control_config_mount+=(-v "$ROOT_DIR/config/maps/town03_goal_planner.param.yaml:/opt/autoware/autoware_launch/share/autoware_launch/config/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/goal_planner/goal_planner.param.yaml:ro")
    control_config_mount+=(-v "$ROOT_DIR/config/maps/town03_start_planner.param.yaml:/opt/autoware/autoware_launch/share/autoware_launch/config/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/start_planner/start_planner.param.yaml:ro")
    control_config_mount+=(-v "$ROOT_DIR/config/maps/town03_path_optimizer.param.yaml:/opt/autoware/autoware_launch/share/autoware_launch/config/planning/scenario_planning/lane_driving/motion_planning/autoware_path_optimizer/path_optimizer.param.yaml:ro")
    control_config_mount+=(-v "$ROOT_DIR/config/maps/town03_roundabout.param.yaml:/opt/autoware/autoware_launch/share/autoware_launch/config/planning/scenario_planning/lane_driving/behavior_planning/behavior_velocity_planner/roundabout.param.yaml:ro")
    candidate_bpp_source="$ROOT_DIR/config/maps/town03_behavior_path_planner.param.yaml"
    if [[ "$INTERACTIVE_FRONT_VEHICLE_CANDIDATE" == centerpoint_tiny ]]; then
      candidate_bpp_source="$ROOT_DIR/config/candidates/town03_bpp_front_vehicle_candidate.param.yaml"
      candidate_data_path="/root/autoware_data/ml_models"
      local candidate_model_source="$ROOT_DIR/assets/models/centerpoint_tiny"
      [[ -d "$candidate_model_source" ]] || die "CenterPoint Tiny model bundle missing: $candidate_model_source"
      candidate_model_mount=(-v "$candidate_model_source:/root/autoware_data/ml_models/lidar_centerpoint:ro")
      python3 "$ROOT_DIR/scripts/run/front_vehicle_candidate_preflight.py" \
        --root "$ROOT_DIR" --output "$LOG_DIR/front-vehicle-candidate-start.json" \
        | tee "$LOG_DIR/front-vehicle-candidate-preflight.log"
    fi
    control_config_mount+=(-v "$candidate_bpp_source:/opt/autoware/autoware_launch/share/autoware_launch/config/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/behavior_path_planner.param.yaml:ro")
  fi
  trap show_failure ERR
  if ! container_running "$CARLA_CONTAINER"; then
    CURRENT_ACTION="starting CARLA 0.9.15 GUI"
    # The current login's Xauthority is mounted read-only by the launch config.
    docker start "$CARLA_CONTAINER" | tee "$LOG_DIR/carla-start.log"
  else
    echo "CARLA KEEP — reusing running 0.9.15 container $CARLA_CONTAINER ($(docker inspect -f '{{.Id}}' "$CARLA_CONTAINER"))" \
      | tee "$LOG_DIR/carla-start.log"
  fi
  CURRENT_ACTION="checking Town03 Traffic Manager cache"; quarantine_broken_town03_tm_cache
  CURRENT_ACTION="creating isolated Autoware runtime"
  # Cache only compiled overlays, isolated by immutable image ID. Keep the
  # same absolute container paths used by CMake and generated setup scripts.
  local build_cache_root build_cache_image
  build_cache_image="$(docker image inspect --format '{{.Id}}' "$AUTOWARE_IMAGE")"
  build_cache_image="${build_cache_image#sha256:}"
  [[ "$build_cache_image" =~ ^[a-f0-9]{64}$ ]] || die "Cannot identify build-cache image"
  build_cache_root="$ROOT_DIR/runtime-builds/$build_cache_image"
  mkdir -p "$build_cache_root"/{rviz-overlay,rviz-build,bpp-diagnostics,bpp-frenet}
  local overlay_package
  for overlay_package in bpp-recovery bpp-lane-speed gp-passenger-shift start-planner-recovery; do
    case "$overlay_package" in
      bpp-recovery) [[ "${CROWN_BPP_PATH_RECOVERY:-1}" == 1 ]] || continue ;;
      bpp-lane-speed) [[ "${CROWN_BPP_LANE_SPEED:-1}" == 1 ]] || continue ;;
      gp-passenger-shift) [[ "${CROWN_PASSENGER_FORWARD_PARKING:-1}" == 1 ]] || continue ;;
    esac
    build_v4_source_overlay "$overlay_package" "$build_cache_root/$overlay_package"
  done
  local static_full_lane_mount=() static_full_lane_source=""
  local static_full_lane_cache="$build_cache_root/static-full-lane"
  local static_full_lane_expected_sha=""
  case "${INTERACTIVE_STATIC_AVOIDANCE_DEMO:-0}" in
    0) ;;
    1)
      [[ "$full_lane_avoidance" == true ]] || die "The bidirectional demo needs the Town03 full-lane overlay"
      static_full_lane_cache="$build_cache_root/static-full-lane-bidirectional"
      static_full_lane_expected_sha=1fc04d4682ed9d37b1aabcce98b54ffadee5f67760e25d035a050f796334c485
      printf '%s  %s\n' "$static_full_lane_expected_sha" \
        "$static_full_lane_cache/install/lib/libautoware_behavior_path_static_obstacle_avoidance_module.so" \
        | sha256sum --check --status || die "The archived bidirectional avoidance library is missing or has changed"
      ;;
    *) die "INTERACTIVE_STATIC_AVOIDANCE_DEMO must be 0 or 1" ;;
  esac
  if [[ "$full_lane_avoidance" == true ]]; then
    if [[ -z "$static_full_lane_expected_sha" ]]; then
      CURRENT_ACTION="building Static Obstacle Avoidance full-lane overlay"
      build_v4_source_overlay static-full-lane "$static_full_lane_cache"
    fi
    static_full_lane_mount=(-v "$static_full_lane_cache:/tmp/v4-static-full-lane:ro")
    static_full_lane_source="source /tmp/v4-static-full-lane/install/local_setup.bash;"
  fi
  local bpp_recovery_mount=() bpp_recovery_source=""
  if [[ "${CROWN_BPP_PATH_RECOVERY:-1}" == 1 ]]; then
    [[ -s "$build_cache_root/bpp-recovery/install/lib/libautoware_behavior_path_planner_lib.so" ]] ||
      die "The isolated Behavior Path recovery overlay must be built first"
    bpp_recovery_mount=(-v "$build_cache_root/bpp-recovery:/tmp/v4-bpp-recovery:ro")
    bpp_recovery_source="source /tmp/v4-bpp-recovery/install/local_setup.bash;"
  fi
  local lane_speed_mount=()
  if [[ "${CROWN_BPP_LANE_SPEED:-1}" == 1 ]]; then
    [[ "${BPP_LANE_CHANGE_DEBUG:-0}" == 0 ]] || die "Lane-speed overlay uses the standard Frenet build"
    [[ -s "$build_cache_root/bpp-lane-speed/install/lib/libautoware_behavior_path_lane_change_module.so" ]] ||
      die "The isolated lane-speed overlay must be built first"
    lane_speed_mount=(-v "$build_cache_root/bpp-lane-speed:/tmp/v4-bpp-lane-speed:ro")
  fi
  local gp_passenger_mount=()
  if [[ "${CROWN_PASSENGER_FORWARD_PARKING:-1}" == 1 ]]; then
    [[ "${BPP_GOAL_PLANNER_DEBUG:-0}" == 0 ]] || die "Passenger parking uses its own Goal Planner build"
    [[ -s "$build_cache_root/gp-passenger-shift/install/lib/libautoware_behavior_path_goal_planner_module.so" ]] || \
      die "The isolated Passenger parking overlay must be built first"
    gp_passenger_mount=(-v "$build_cache_root/gp-passenger-shift:/tmp/v4-gp-passenger-shift:ro")
  fi
  [[ -s "$build_cache_root/start-planner-recovery/install/lib/libautoware_behavior_path_start_planner_module.so" ]] || \
    die "The Native Pull Out direction-continuity overlay must be built first"
  local start_planner_recovery_mount=(-v "$build_cache_root/start-planner-recovery:/tmp/v4-start-planner-recovery:ro")
  local start_planner_recovery_source="source /tmp/v4-start-planner-recovery/install/local_setup.bash;"
  local aw_network=host
  if [[ "$CARLA_NETWORK_MODE" == bridge ]]; then
    aw_network="container:$(docker inspect -f '{{.Id}}' "$CARLA_CONTAINER_DEFAULT")"
  fi
  local ekf_mount=()
  if [[ -n "${TOWN03_EKF_LOCALIZER_LIBRARY:-}" ]]; then
    local ekf_library
    ekf_library="$(realpath -e -- "$TOWN03_EKF_LOCALIZER_LIBRARY")" ||
      die "Cannot resolve the Town03 EKF library"
    [[ "$requested_map" == Town03 && -f "$ekf_library" ]] ||
      die "The EKF override requires a Town03 library file"
    printf '%s  %s\n' 74d95aa6521207d7647f83d9581846dcc32c85e4ad412fd2a7b057130505d3bb "$ekf_library" |
      sha256sum --check --status || die "Town03 EKF library differs from the validated build"
    ekf_mount=(-v "$ekf_library:/opt/autoware/autoware_ekf_localizer/lib/libautoware_ekf_localizer.so:ro")
  fi
  docker run -d --init --name "$AW_CONTAINER" --gpus all --network "$aw_network" --cap-add NET_ADMIN \
    "${ekf_mount[@]}" \
    "${gp_passenger_mount[@]}" \
    "${start_planner_recovery_mount[@]}" \
    "${lane_speed_mount[@]}" \
    "${bpp_recovery_mount[@]}" \
    "${static_full_lane_mount[@]}" \
    -v "$build_cache_root/rviz-overlay:/tmp/interactive-rviz-overlay:rw" \
    -v "$build_cache_root/rviz-build:/tmp/interactive-rviz-build:rw" \
    -v "$build_cache_root/bpp-diagnostics:/tmp/autoware-lane-change-diagnostics-0.52.0:rw" \
    -v "$build_cache_root/bpp-frenet:/tmp/autoware-lane-change-frenet-kink-0.52.0:rw" \
    -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e ROS_DOMAIN_ID="$ROS_DOMAIN_ID_VALUE" \
    -e CROWN_ISOLATED_FORCE="${CROWN_ISOLATED_FORCE:-1}" \
    -e TOWN03_CALIBRATED_GT_YAW="${TOWN03_CALIBRATED_GT_YAW:-0}" \
    -e TOWN03_CROWN_STEER_RADIANS="${TOWN03_CROWN_STEER_RADIANS:-0}" \
    -e INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS="$INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS" \
    -e CROWN_PASSENGER_FORWARD_PARKING="${CROWN_PASSENGER_FORWARD_PARKING:-1}" \
    -e CARLA_RENDER_MODE="$CARLA_RENDER_MODE" -e PYTHONUNBUFFERED=1 -e "DISPLAY=$INTERACTIVE_DISPLAY" -e QT_X11_NO_MITSHM=1 -e XAUTHORITY=/tmp/interactive.Xauthority \
    -v "$ROOT_DIR:/project:ro" -v "$planning_config:/opt/autoware/autoware_launch/share/autoware_launch/config/planning/scenario_planning/common/common.param.yaml:ro" \
    -v "$MAP_ROOT:/home/aw/autoware_map:ro" \
    "${candidate_model_mount[@]}" \
    "${signal_map_mount[@]}" \
    "${control_config_mount[@]}" \
    "${vehicle_config_mount[@]}" \
    -v "$LOG_DIR:/interactive_logs:rw" -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v "$XAUTHORITY_PATH:/tmp/interactive.Xauthority:ro" "$AUTOWARE_IMAGE" sleep infinity \
    | tee "$LOG_DIR/autoware-container-start.log"
  docker exec "$AW_CONTAINER" python3 /project/scripts/run/carla_runtime_profile.py \
    "$sensor_mapping_source" \
    /interactive_logs/sensor_mapping.yaml --ego-model "$REQUESTED_EGO_MODEL" \
    --calibration-file /opt/autoware/carla_sensor_kit_description/share/carla_sensor_kit_description/config/sensor_kit_calibration.yaml \
    | tee "$LOG_DIR/render-profile.json"
  docker exec "$AW_CONTAINER" sha256sum "$sensor_mapping_source" /interactive_logs/sensor_mapping.yaml \
    | tee "$LOG_DIR/carla-lidar-profile-hashes.txt"
  if [[ "$INTERACTIVE_CARLA_LIDAR_CANDIDATE" == long_range_900k ]]; then
    python3 - "$ROOT_DIR/config/candidates/town03_front_vehicle_long_range_lidar.yaml" \
      "$LOG_DIR/carla-lidar-profile-selection.json" <<'PY'
import hashlib, json, pathlib, sys
source = pathlib.Path(sys.argv[1])
output = pathlib.Path(sys.argv[2])
output.write_text(json.dumps({
    "candidate": "long_range_900k",
    "source": str(source),
    "source_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
    "runtime_mapping": "/interactive_logs/sensor_mapping.yaml",
}, indent=2) + "\n")
PY
  fi
  # A new process namespace/server lifecycle is required for mode deployment;
  # never infer cancellation of old server requests from a killed client.
  docker exec "$AW_CONTAINER" python3 /project/scripts/run/coordinator_deployment.py record-session
  CURRENT_ACTION="CARLA RPC readiness"
  docker exec "$AW_CONTAINER" python3 /project/scripts/run/baseline_carla_check.py readiness --samples 20 --timeout 120 \
    | tee "$LOG_DIR/carla-readiness.jsonl"
  resize_carla_window
  CURRENT_ACTION="loading CARLA world before Traffic Manager"
  docker exec "$AW_CONTAINER" python3 /project/scripts/run/prepare_carla_traffic_manager.py \
    --map "$CARLA_MAP_NAME" | tee "$LOG_DIR/traffic-manager-world-ready.json"
  CURRENT_ACTION="starting CARLA Traffic Manager before synchronous bridge"; start_traffic_manager
  CURRENT_ACTION="starting persistent-time preview bridge"; start_bridge 0 "$PREVIEW_SPAWN"
  docker exec "$AW_CONTAINER" python3 /project/scripts/run/baseline_carla_check.py prepare --timeout 30 \
    --start-x "$INTERACTIVE_START_X" --start-y "$INTERACTIVE_START_Y" \
    --expected-map-suffix "$CARLA_MAP_SUFFIX" | tee "$LOG_DIR/preview-world-prepare.json"
  start_camera_follower
  ros_exec 'python3 /project/scripts/run/verify_bridge_topics.py --fast' | tee "$LOG_DIR/preview-bridge-topics.jsonl"
  CURRENT_ACTION="verifying actual CARLA LiDAR blueprint attributes"
  ros_exec "python3 /project/scripts/run/verify_carla_lidar_profile.py --mapping /interactive_logs/sensor_mapping.yaml --expected-map-suffix '$CARLA_MAP_SUFFIX' --output /interactive_logs/carla-lidar-profile-runtime.json" \
    | tee "$LOG_DIR/carla-lidar-profile-runtime.json"
  CURRENT_ACTION="preparing RViz config with interactive panel"
  # This also installs the shared geometry dependencies. Do it BEFORE starting
  # the Route observer: Python caches missing PYTHONPATH directories at startup.
  ensure_rviz_panel_plugin
  if [[ "$INTERACTIVE_MAP_NAME" == Town03 ]]; then
    # Create the panel's static graph before Autoware launches RViz. The panel
    # reads this file at startup; starting the node afterward can leave its map
    # view empty for the lifetime of that RViz process.
    CURRENT_ACTION="preparing Dijkstra data for the integrated RViz panel"
    start_dijkstra_panel_data
  fi
  CURRENT_ACTION="starting persistent Autoware and RViz"
  # DEBUG uses a combined Frenet-fix + diagnostics binary; do not build the
  # standalone binary first, since it would immediately be superseded.
  local bpp_frenet_fix_overlay_source=""
  local bpp_runtime_overlay="/tmp/autoware-lane-change-frenet-kink-0.52.0/install"
  local bpp_debug_launch_args="" bpp_debug_overlay_source=""
  case "${BPP_LANE_CHANGE_DEBUG:-0}" in
    0)
      CURRENT_ACTION="building and testing pinned BPP Frenet progress fix"
      docker exec "$AW_CONTAINER" bash /project/scripts/run/build_bpp_frenet_kink_fix.sh \
        | tee "$LOG_DIR/bpp-frenet-kink-build.log"
      bpp_frenet_fix_overlay_source="source /tmp/autoware-lane-change-frenet-kink-0.52.0/install/setup.bash;"
      ;;
    1)
      CURRENT_ACTION="building and testing combined BPP Frenet/diagnostic overlay"
      docker exec "$AW_CONTAINER" bash /project/scripts/run/build_bpp_lane_change_diagnostics.sh \
        | tee "$LOG_DIR/bpp-lane-change-diagnostics-build.log"
      bpp_debug_overlay_source="source /tmp/autoware-lane-change-diagnostics-0.52.0/install/setup.bash;"
      bpp_runtime_overlay="/tmp/autoware-lane-change-diagnostics-0.52.0/install"
      bpp_debug_launch_args="--launch-prefix /project/scripts/run/ros2_lane_change_debug_prefix.sh --launch-prefix-filter '^component_container_mt$'"
      ;;
    *) die "BPP_LANE_CHANGE_DEBUG must be 0 or 1" ;;
  esac
  if [[ "${CROWN_BPP_LANE_SPEED:-1}" == 1 ]]; then
    bpp_runtime_overlay="/tmp/v4-bpp-lane-speed/install"
    bpp_frenet_fix_overlay_source+=" source $bpp_runtime_overlay/local_setup.bash;"
  fi
  local goal_planner_diag_source=""
  local goal_planner_diag_overlay="/tmp/autoware-goal-planner-decision-diagnostics/install"
  if [[ "${CROWN_PASSENGER_FORWARD_PARKING:-1}" == 1 ]]; then
    goal_planner_diag_overlay=/tmp/v4-gp-passenger-shift/install
    goal_planner_diag_source="source $goal_planner_diag_overlay/local_setup.bash;"
  fi
  if [[ "${BPP_GOAL_PLANNER_DEBUG:-0}" == 1 ]]; then
    CURRENT_ACTION="building Goal Planner diagnostics and stop-horizon fix"
    docker exec "$AW_CONTAINER" bash /project/scripts/run/build_goal_planner_decision_diagnostics.sh \
      | tee "$LOG_DIR/goal-planner-decision-diagnostics-build.log"
    goal_planner_diag_source="source $goal_planner_diag_overlay/setup.bash;"
  fi
  local localization_launch_args=""
  if [[ "$INTERACTIVE_LOCALIZATION_MODE" == carla_ground_truth ]]; then
    CURRENT_ACTION="preparing session-local CARLA ground-truth localization"
    local vehicle_objects_arg=""
    if [[ "$INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS" == 1 ]]; then
      vehicle_objects_arg="--vehicle-objects"
    else
      vehicle_objects_arg="--obstacle-points-topic /perception/obstacle_segmentation/unrecognized_pointcloud"
      docker exec -d "$AW_CONTAINER" bash -lc \
        'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; exec python3 /project/scripts/run/unrecognized_obstacle_points.py > /tmp/interactive-unrecognized-points.log 2>&1'
    fi
    ros_exec "python3 /project/scripts/run/prepare_carla_ground_truth_launch.py /interactive_logs/carla-ground-truth $vehicle_objects_arg"
    localization_launch_args="simulator_launch:=/interactive_logs/carla-ground-truth/e2e_simulator.launch.xml ground_truth_rear_axle_offset:=1.14294"
  fi
  docker exec -d "$AW_CONTAINER" bash -lc \
    "source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; $bpp_frenet_fix_overlay_source source /tmp/interactive-rviz-overlay/install/setup.bash; $bpp_debug_overlay_source $goal_planner_diag_source $bpp_recovery_source $start_planner_recovery_source $static_full_lane_source exec ros2 launch $bpp_debug_launch_args /project/launch/town01_interactive_mission.launch.xml map_path:=/home/aw/autoware_map/$INTERACTIVE_MAP_NAME enable_route_lane_change_left:=$route_lane_change_left enable_route_lane_change_right:=$route_lane_change_right lidar_detection_model_type:=$INTERACTIVE_LIDAR_DETECTION_MODEL ${INTERACTIVE_LIDAR_DETECTION_MODEL_NAME:+lidar_detection_model_name:=$INTERACTIVE_LIDAR_DETECTION_MODEL_NAME} data_path:=${candidate_data_path:-/root/autoware_data/ml_models} rviz_config:=/interactive_logs/interactive.rviz $localization_launch_args > /tmp/interactive-persistent-autoware.log 2>&1"
  ros_exec 'python3 /project/scripts/run/interactive_ros_check.py wait-localization --timeout 240' \
    | tee "$LOG_DIR/preview-localization-ready.jsonl"
  if [[ "$INTERACTIVE_FRONT_VEHICLE_CANDIDATE" == centerpoint_tiny ]]; then
    CURRENT_ACTION="verifying CenterPoint Tiny model, BPP parameters, and ROS pipeline"
    ros_exec 'python3 /project/scripts/run/verify_front_vehicle_candidate_runtime.py --manifest /interactive_logs/front-vehicle-candidate-start.json --output /interactive_logs/front-vehicle-candidate-runtime.json' \
      | tee "$LOG_DIR/front-vehicle-candidate-runtime.log"
  fi
  docker exec "$AW_CONTAINER" python3 /project/scripts/run/verify_bpp_frenet_kink_runtime.py \
    --overlay "$bpp_runtime_overlay" \
    | tee "$LOG_DIR/bpp-frenet-kink-runtime.json"
  if [[ "$full_lane_avoidance" == true ]]; then
    docker exec "$AW_CONTAINER" python3 /project/scripts/run/verify_bpp_frenet_kink_runtime.py \
      --overlay /tmp/v4-static-full-lane/install \
      --library libautoware_behavior_path_static_obstacle_avoidance_module.so \
      | tee "$LOG_DIR/static-obstacle-avoidance-runtime.json"
    if [[ -n "$static_full_lane_expected_sha" ]]; then
      grep -Fq "\"sha256\": \"$static_full_lane_expected_sha\"" \
        "$LOG_DIR/static-obstacle-avoidance-runtime.json" || die "Unexpected bidirectional avoidance library loaded"
    fi
  fi
  if [[ -n "$goal_planner_diag_source" ]]; then
    docker exec "$AW_CONTAINER" python3 /project/scripts/run/verify_bpp_frenet_kink_runtime.py \
      --overlay "$goal_planner_diag_overlay" --library libautoware_behavior_path_goal_planner_module.so \
      | tee "$LOG_DIR/goal-planner-decision-diagnostics-runtime.json"
  fi
  if [[ "$INTERACTIVE_MAP_NAME" == Town03 ]]; then
    CURRENT_ACTION="configuring CARLA trajectory deceleration validation"
    ros_exec 'timeout 10 ros2 param get /planning/planning_validator trajectory_checker.min_lon_accel.enable' \
      | tee -a "$LOG_DIR/trajectory-deceleration-validation.log" | grep -Fq 'Boolean value is: False' || \
      die "Cannot verify the CARLA trajectory deceleration threshold setting"
    CURRENT_ACTION="configuring right-side Ego pull-over parking"
    # Increase comfortable-stop deceleration and its ramp for faster rain
    # stopping. This operator is also used by other Autoware MRM requests.
    ros_exec 'ros2 param set /system/mrm_comfortable_stop_operator min_acceleration -2.0'
    ros_exec 'ros2 param set /system/mrm_comfortable_stop_operator min_jerk -1.0'
    ros_exec 'ros2 param get /planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner goal_planner.goal_search.parking_policy' \
      | tee "$LOG_DIR/goal-planner-parking-policy.log"
    grep -Fq 'right_side' "$LOG_DIR/goal-planner-parking-policy.log" || \
      die "Autoware rejected the Town03 right-side parking policy"
    # Phase22 native shoulder validations use a 60 m pull-over request window.
    # Without it this GUI session has been observed with value 0.0, so BPP
    # may not activate the goal planner before a nearby shoulder objective.
    # Set only on stopped, stationary new Town03 sessions; retain all native
    # lane-departure, object, and full padded-body safety validation.
    ros_exec 'python3 /project/scripts/run/interactive_ros_check.py status' \
      >"$LOG_DIR/goal-planner-startup-status.jsonl" || \
      die "Cannot verify STOP before configuring the Goal Planner"
    jq -se '([.[] | select(.topic == "mode") | .mode][-1] == 1) and ([.[] | select(.topic == "odom") | .speed_mps][-1] | abs < 0.1)' \
      "$LOG_DIR/goal-planner-startup-status.jsonl" >/dev/null || \
      die "Goal Planner activation change requires STOP and stationary Ego"
    ros_exec 'ros2 param set /planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner goal_planner.pull_over.minimum_request_length 60.0' \
      | tee "$LOG_DIR/goal-planner-pull-over-request-length.log" \
      | grep -Fq 'Set parameter successful' || \
      die "Autoware rejected Town03 60 m pull-over request length"
    local confirmed_pull_over_request_length
    confirmed_pull_over_request_length="$(ros_exec 'ros2 param get /planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner goal_planner.pull_over.minimum_request_length' | sed -n 's/^.* value is: //p')"
    [[ "$confirmed_pull_over_request_length" == '60.0' ]] || \
      die "Goal Planner request length did not settle at 60.0: $confirmed_pull_over_request_length"
    printf 'verified pull-over minimum_request_length: %s m\n' "$confirmed_pull_over_request_length" \
      | tee -a "$LOG_DIR/goal-planner-pull-over-request-length.log"
    # This value is read into PlannerData at construction. A runtime set or
    # an entry in goal_planner.param.yaml cannot apply the native fallback.
    local confirmed_goal_connector_radius
    confirmed_goal_connector_radius="$(ros_exec 'ros2 param get /planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner refine_goal_search_radius_range' | sed -n 's/^.* value is: //p')"
    [[ "$confirmed_goal_connector_radius" == '0.0' ]] || \
      die "Town03 native goal connector constructor setting was not loaded: $confirmed_goal_connector_radius; preserve HOLD and restart through normal shutdown/start"
    printf 'verified constructor refine_goal_search_radius_range: %s m\n' "$confirmed_goal_connector_radius" \
      | tee "$LOG_DIR/native-goal-connector-startup.log"
    # Autoware's modes 1 and 2 only expand over subtype=road lanelets; Town03
    # parking is subtype=road_shoulder and is therefore clamped out by both.
    # The pose manager independently restricts this request to a connected,
    # same-direction, right-side road_shoulder within 30 m.
    if [[ "$TOWN03_MAP_VARIANT" == corrected_v4 || "$REQUESTED_EGO_MODEL" == vehicle.ford.crown ]]; then
      local check_mode
      check_mode="$(ros_exec 'ros2 param get /planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner side_shift.drivable_area_check_mode' | sed -n 's/^.* value is: //p')"
      [[ "$check_mode" == 1 || "$check_mode" == 2 ]] || die "corrected_v4 requires an enabled Side Shift drivable-area check"
      printf 'Side Shift drivable-area check retained: %s\n' "$check_mode" | tee "$LOG_DIR/side-shift-drivable-area.log"
    else
      ros_exec 'ros2 param set /planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner side_shift.drivable_area_check_mode 0' \
        | tee "$LOG_DIR/side-shift-drivable-area.log"
      grep -Fq 'Set parameter successful' "$LOG_DIR/side-shift-drivable-area.log" || \
        die "Autoware rejected the Town03 adjacent-lane Side Shift policy"
    fi
    # Default Side Shift assumes roughly 20 km/h and a gentle remote-control
    # manoeuvre. Rain pull-over starts from rest and has at most 30 m.
    ros_exec 'ros2 param set /planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner side_shift.min_shifting_speed 1.0'
    ros_exec 'ros2 param set /planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner side_shift.shifting_lateral_jerk 0.5'
    ros_exec 'ros2 param set /planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner side_shift.min_distance_to_start_shifting 1.0'
  fi
  wait_for_stable_process '(^|/)rviz2([[:space:]]|$)' 60 8
  if [[ -n "$PASSENGER_SIMPLE_ARGS" || "${INTERACTIVE_PASSENGER_PICKUP_APPROACH:-0}" == 1 ]]; then
    ros_exec 'python3 /project/scripts/run/passenger_virtual_ros_adapter.py --register-pickup-session --map-path /home/aw/autoware_map/Town03/lanelet2_map.osm --log-dir /interactive_logs --output /interactive_logs/passenger-registration.jsonl' | tee "$LOG_DIR/passenger-registration.jsonl"
  fi
  docker exec -d "$AW_CONTAINER" bash -lc \
      "source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; exec python3 /project/scripts/run/interactive_pose_manager.py --phase persistent --log-dir /interactive_logs --map-path /home/aw/autoware_map/$INTERACTIVE_MAP_NAME/lanelet2_map.osm --carla-map-suffix $CARLA_MAP_SUFFIX $rain_parking_args $SAME_GOAL_LC_FALLBACK_ARGS $FRONT_VEHICLE_RESPONSE_ARGS $PASSENGER_SIMPLE_ARGS > /tmp/interactive-persistent-manager.log 2>&1"
  wait_for_log /tmp/interactive-persistent-manager.log '"event": "manager_started"' 20
  CURRENT_ACTION="starting Town03 CARLA signal publisher"; start_signal_publisher
  CURRENT_ACTION="starting RViz pedestrian-to-CARLA bridge"; start_pedestrian_tool_listener
  CURRENT_ACTION="starting Passenger weather observer"; start_passenger_weather_monitor
  CURRENT_ACTION="starting Passenger request/status receiver"; start_passenger_request_receiver
  CURRENT_ACTION="starting RViz control command dispatcher"; start_ui_dispatcher
  record_process_snapshot session-start
  record_gpu_snapshot
  sync_logs; trap - ERR; touch "$LOG_DIR/START_READY"
  echo; echo "START PASS — Autoware and RViz will remain persistent."
  echo "In RViz, select Start with 2D Pose Estimate; it applies automatically. Then select Goal and press Drive."
  echo "Session ID: ${LOG_DIR##*/}"
  echo "Logs: $LOG_DIR"
  if [[ -n "$PASSENGER_SIMPLE_ARGS" && -s "$LOG_DIR/passenger-recording.json" ]]; then
    echo "Passenger recording: $LOG_DIR/passenger-recording.json"
    echo "Passenger Goal and Path events: $LOG_DIR/session-events.jsonl"
  fi
}

apply_start() {
  load_state
  mark_apply_stage() {
    printf '{"event":"apply_stage","stage":"%s","wall_time":%s}\n' "$1" "$EPOCHREALTIME" >>"$LOG_DIR/start-apply-timing.jsonl"
  }
  mark_apply_stage admission_begin
  verify_runtime_code_versions
  container_running "$AW_CONTAINER" || die "Autoware container is not running"
  [[ -f "$LOG_DIR/converted-carla-spawn.json" ]] || die "Select a valid Start in RViz first"
  jq -e '.valid == true' "$LOG_DIR/converted-carla-spawn.json" >/dev/null || die "Latest Start is invalid"
  local selection_id spawn start_x start_y next previous_clock
  selection_id="$(jq -er '.selection_id' "$LOG_DIR/converted-carla-spawn.json")"
  [[ "$selection_id" != "${INTERACTIVE_START_SELECTION_ID:-}" ]] || die "Select a new Start before another apply"
  spawn="$(jq -er '.converted_carla_spawn.spawn_point' "$LOG_DIR/converted-carla-spawn.json")"
  start_x="$(jq -er '.converted_carla_spawn.x' "$LOG_DIR/converted-carla-spawn.json")"
  start_y="$(jq -er '.converted_carla_spawn.y' "$LOG_DIR/converted-carla-spawn.json")"
  trap show_failure ERR
  if [[ "$INTERACTIVE_PHASE" == REPOSITIONING ]] && ! docker exec "$AW_CONTAINER" pgrep -f \
    'town01_persistent_bridge.launch.py|persistent_carla_interface.py' >/dev/null; then
    # With the bridge gone, /clock and sensor updates are paused. Resume the
    # already confirmed STOP/UNSET checkpoint rather than waiting for them.
    next="$INTERACTIVE_ITERATION"
    if [[ -f "$LOG_DIR/iteration-$next-reset-checkpoint.json" ]]; then
      jq -e --arg id "$selection_id" '.selection_id == $id' \
        "$LOG_DIR/iteration-$next-reset-checkpoint.json" >/dev/null || \
        die "Start selection differs from the interrupted reset"
    fi
    echo "Resuming interrupted Start apply at iteration $next"
  else
    next=$((INTERACTIVE_ITERATION + 1))
    CURRENT_ACTION="confirming STOP and clearing old route"
    write_iteration_state CONTROL_STOP_REQUESTED
    ros_exec 'python3 /project/scripts/run/interactive_persistent_reset.py prepare --timeout 60' \
      | tee "$LOG_DIR/iteration-$next-pre-reset.jsonl"
  fi
  mark_apply_stage old_stop_and_clear_complete
  previous_clock="$(jq -esr '[.[]|select(.event=="reset_ready" and .result=="PASS")][-1].ros_clock' "$LOG_DIR/iteration-$next-pre-reset.jsonl")"
  [[ "$previous_clock" != null ]] || die "Missing pre-reset clock evidence"
  jq -n --arg selection_id "$selection_id" --argjson previous_clock "$previous_clock" \
    '{selection_id:$selection_id,previous_clock:$previous_clock}' \
    >"$LOG_DIR/iteration-$next-reset-checkpoint.json"
  INTERACTIVE_ITERATION="$next"; INTERACTIVE_PHASE="REPOSITIONING"; write_state; write_iteration_state REPOSITIONING
  local route_response_tmp="$LOG_DIR/route-response.json.tmp.$$"
  jq -n --argjson iteration "$INTERACTIVE_ITERATION" \
    '{success:false,code:-1,message:"new goal required after apply",iteration:$iteration}' >"$route_response_tmp"
  mv -f "$route_response_tmp" "$LOG_DIR/route-response.json"
  if [[ "$INTERACTIVE_LOCALIZATION_MODE" == carla_ground_truth ]]; then
    mark_apply_stage reposition_begin
    CURRENT_ACTION="repositioning stopped Ego with the persistent bridge"
    local reposition_log="$LOG_DIR/iteration-$INTERACTIVE_ITERATION-reposition.jsonl"
    ros_exec "python3 /project/scripts/run/interactive_persistent_reset.py reposition --pose-json /interactive_logs/selected-start-pose.json --selection-id $(printf '%q' "$selection_id") --timeout 15" \
      | tee "$reposition_log"
    previous_clock="$(jq -er 'select(.event == "ego_repositioned") | .localization_stamp_floor' "$reposition_log")"
  else
    mark_apply_stage respawn_begin
    CURRENT_ACTION="pausing spectator follow during Ego respawn"; stop_camera_follower
    CURRENT_ACTION="stopping the sole bridge/tick owner"; stop_bridge
    CURRENT_ACTION="starting bridge with selected new Ego"; start_bridge "$INTERACTIVE_ITERATION" "$spawn"
  fi
  docker exec "$AW_CONTAINER" python3 /project/scripts/run/baseline_carla_check.py prepare --timeout 30 \
    --start-x "$start_x" --start-y "$start_y" --expected-map-suffix "$CARLA_MAP_SUFFIX" \
    | tee "$LOG_DIR/iteration-$INTERACTIVE_ITERATION-world-prepare.json"
  mark_apply_stage ego_world_ready
  if [[ "$INTERACTIVE_LOCALIZATION_MODE" != carla_ground_truth ]]; then
    CURRENT_ACTION="following the respawned Ego with the CARLA spectator"; start_camera_follower
  fi
  # Reset observes the same 3s/10-sample sensor proof concurrently with standstill.
  mark_apply_stage localization_begin
  CURRENT_ACTION="official localization reinitialization at the selected pose"
  local localization_limits=""
  if [[ "$INTERACTIVE_MAP_NAME" == "Town03" ]]; then
    localization_limits="--localization-tolerance $(town03_profile_value localization_tolerance_m) --yaw-tolerance-deg $(town03_profile_value localization_yaw_tolerance_deg) --lanelet-map /home/aw/autoware_map/Town03/lanelet2_map.osm"
  fi
  if [[ "$INTERACTIVE_LOCALIZATION_MODE" == carla_ground_truth ]]; then
    localization_limits+=" --require-post-initialize-odom --localization-stable-seconds 0"
  fi
  ros_exec "python3 /project/scripts/run/interactive_persistent_reset.py initialize --pose-json /interactive_logs/selected-start-pose.json --previous-clock $previous_clock --timeout 180 $localization_limits" \
    | tee "$LOG_DIR/iteration-$INTERACTIVE_ITERATION-localization-reset.jsonl"
  mark_apply_stage localization_complete
  # Reset's STOP response leaves the journal in STOPPING. The periodic HOLD
  # supervisor requires a Drive permit, which a normal RViz Start does not have.
  # Use the existing STOP-only observer after localization: it requires a fresh
  # response, advancing CARLA frames, current ROS telemetry and physical HOLD.
  # Failure must keep Apply unready; never patch the journal or grant Drive.
  CURRENT_ACTION="confirming coordinated HOLD after Start localization"
  ros_exec 'python3 /project/scripts/run/mode_command.py stop' \
    | tee "$LOG_DIR/iteration-$INTERACTIVE_ITERATION-coordinated-hold.log"
  mark_apply_stage coordinated_hold_complete
  CURRENT_ACTION="checking Town03 CARLA signal publisher"; start_signal_publisher
  INTERACTIVE_PHASE="READY_FOR_GOAL"; INTERACTIVE_START_SELECTION_ID="$selection_id"
  INTERACTIVE_SPAWN_POINT="$spawn"; INTERACTIVE_START_X="$start_x"; INTERACTIVE_START_Y="$start_y"
  write_state; write_iteration_state READY_FOR_GOAL; record_process_snapshot "iteration-$INTERACTIVE_ITERATION-applied"
  # Archive an earlier rejected selection so status reflects this successful reset.
  if [[ -f "$LOG_DIR/last-selection-error.json" ]]; then
    mv "$LOG_DIR/last-selection-error.json" "$LOG_DIR/iteration-$INTERACTIVE_ITERATION-previous-selection-error.json"
  fi
  sync_logs; trap - ERR
  mark_apply_stage apply_complete
  echo; echo "APPLY PASS — bridge/Ego reset; Autoware and RViz PIDs preserved."
  echo "Iteration: $INTERACTIVE_ITERATION"
  echo "Select a Goal in RViz, then press 'Drive to selected Goal' in its panel."
}

status_demo() {
  load_state; set +e
  local session_state=STOPPED carla_state=STOPPED aw_pid=MISSING rviz_pid=MISSING bridge_pid=RESTARTING tm_pid=MISSING
  container_running "$AW_CONTAINER" && session_state=RUNNING
  container_running "$CARLA_CONTAINER" && carla_state=RUNNING
  if [[ "$session_state" == RUNNING ]]; then
    aw_pid="$(docker exec "$AW_CONTAINER" pgrep -of 'town01_interactive_mission.launch.xml' || echo MISSING)"
    rviz_pid="$(docker exec "$AW_CONTAINER" pgrep -of '(^|/)rviz2([[:space:]]|$)' || echo MISSING)"
    bridge_pid="$(docker exec "$AW_CONTAINER" pgrep -of '^python3 /project/scripts/run/persistent_carla_interface.py([[:space:]]|$)' || echo RESTARTING)"
    tm_pid="$(docker exec "$AW_CONTAINER" pgrep -of '^python3 /project/scripts/run/carla_traffic_manager.py' || echo MISSING)"
  fi
  echo "Interactive Session : $session_state"
  echo "Phase               : $INTERACTIVE_PHASE"
  echo "Iteration           : $INTERACTIVE_ITERATION"
  echo "Autoware container  : $AW_CONTAINER"
  echo "Autoware            : PERSISTENT / $session_state (launch PID $aw_pid)"
  echo "RViz                : $([[ "$rviz_pid" == MISSING ]] && echo STOPPED || echo RUNNING) (PID $rviz_pid)"
  echo "CARLA               : $carla_state"
  echo "Traffic Manager     : $([[ "$tm_pid" == MISSING ]] && echo STOPPED || echo RUNNING) (PID $tm_pid)"
  echo "Signal source       : $INTERACTIVE_SIGNAL_MODE"
  if [[ "$INTERACTIVE_SIGNAL_MODE" == carla && "$session_state" == RUNNING ]]; then
    local signal_pid
    signal_pid="$(docker exec "$AW_CONTAINER" pgrep -of '^python3 /project/scripts/run/publish_carla_signals.py' || true)"
    echo "Signal publisher    : ${signal_pid:-MISSING}"
  fi
  echo "Bridge              : $([[ "$bridge_pid" == RESTARTING ]] && echo RESTARTING || echo RUNNING) (PID $bridge_pid)"
  if [[ "$session_state" == RUNNING ]]; then
    [[ -f "$LOG_DIR/iteration-state.json" ]] && { echo "[Iteration state]"; jq . "$LOG_DIR/iteration-state.json"; }
    echo "[CARLA / Ego]"; docker exec "$AW_CONTAINER" python3 /project/scripts/run/baseline_carla_check.py status --timeout 10
    echo "[Localization / Route / Mode]"; ros_exec 'python3 /project/scripts/run/interactive_ros_check.py status --timeout 8'
  fi
  for file in selected-start-pose.json converted-carla-spawn.json selected-goal-pose.json route-response.json arrival.json last-selection-error.json; do
    [[ -f "$LOG_DIR/$file" ]] && { echo "[$file]"; jq . "$LOG_DIR/$file"; }
  done
  sync_logs; set -e
}

drive_demo() {
  load_state
  verify_runtime_code_versions
  [[ ! -e "$LOG_DIR/drive-stop-latch" ]] || die "STOP is in progress; Drive is blocked"
  [[ ! -e "$LOG_DIR/drive-request-uncertain" ]] || die "Previous Drive request outcome is unknown; Drive is blocked"
  [[ "$INTERACTIVE_PHASE" == READY_FOR_GOAL || "$INTERACTIVE_PHASE" == STOPPED ]] || \
    die "Run apply, or wait for the previous drive to STOP, before selecting/driving a Goal"
  [[ -f "$LOG_DIR/route-response.json" ]] || die "Select a Goal in RViz first"
  jq -e --argjson iteration "$INTERACTIVE_ITERATION" '.success == true and .iteration == $iteration' \
    "$LOG_DIR/route-response.json" >/dev/null || die "Current iteration has no successful Route response"
  local command_ticket
  command_ticket="$(jq -er '.epoch' "$LOG_DIR/mode-coordinator.json")"
  if [[ -n "${INTERACTIVE_PRESET_WEATHER_TICKET:-}" ]]; then
    [[ "$command_ticket" == "$INTERACTIVE_PRESET_WEATHER_TICKET" ]] ||
      die "Passenger weather Drive was superseded by STOP or a new mission"
    jq -e --argjson epoch "$command_ticket" --arg event "$INTERACTIVE_PRESET_WEATHER_EVENT" '
      .preset_passenger_weather as $resume |
      $resume.id == $event and $resume.phase == "RESUMED" and $resume.epoch == $epoch and
      $resume.recovered_uuid == .route_ownership.route_uuid and .state == "HOLD" and .confirmed and
      (.pending | length) == 0 and (.drive_inhibit | not)
    ' "$LOG_DIR/mode-coordinator.json" >/dev/null ||
      die "Passenger destination or approved HOLD no longer matches the queued recovery"
  fi
  local goal_generation run_id attempt_id
  goal_generation="$(jq -er '.goal_generation' "$LOG_DIR/route-response.json")"
  run_id="iteration-$INTERACTIVE_ITERATION-goal-$goal_generation"
  attempt_id="$run_id-attempt-$(date +%Y%m%dT%H%M%S%N)-$$"
  trap show_failure ERR
  # Independent read-only route checks and collision-sensor discovery can run
  # together. Await BOTH before Drive; no safety condition is bypassed.
  CURRENT_ACTION="checking Route and starting collision guard"
  local route_guard_pid="" route_guard_result=0 collision_guard_result=0
  if [[ "$INTERACTIVE_MAP_NAME" == "Town03" ]]; then
    ros_exec 'python3 /project/scripts/run/town03_route_guard.py' \
      >"$LOG_DIR/$attempt_id-route-guard.jsonl" 2>&1 &
    route_guard_pid=$!
  fi
  start_collision_guard "$goal_generation" "$attempt_id" || collision_guard_result=$?
  if [[ -n "$route_guard_pid" ]]; then
    wait "$route_guard_pid" || route_guard_result=$?
    cat "$LOG_DIR/$attempt_id-route-guard.jsonl"
  fi
  [[ "$route_guard_result" == 0 && "$collision_guard_result" == 0 ]]
  start_gui_braking_guard "$attempt_id"
  # --interactive checks the CURRENT Route, Localization, trajectory,
  # diagnostic availability and 2s physical HOLD in the same observation loop.
  # Do not start another ROS process to repeat those checks before/after it.
  CURRENT_ACTION="requesting Autoware autonomous mode"
  local request_log="$LOG_DIR/$attempt_id-autonomous-request.log"
  : >"$request_log"
  start_drive_trace "$attempt_id" || die "Read-only Drive trace did not start; Drive request withheld"
  drive_trace_event drive_request_started "ticket=$command_ticket"
  DRIVE_ACTION_ACTIVE=1
  local drive_result=0
  if ros_exec "python3 /project/scripts/run/mode_command.py drive --interactive --ticket $command_ticket" 2>&1 | tee -a "$request_log"; then
    drive_trace_event drive_request_returned 'exit_code=0'
  else
    drive_result=$?
    drive_trace_event drive_request_returned "exit_code=$drive_result"
    return "$drive_result"
  fi
  (
    flock -x 9
    jq -e --argjson ticket "$command_ticket" \
      '.epoch == $ticket and .state == "DRIVING" and (.pending | length) == 0' \
      "$LOG_DIR/mode-coordinator.json" >/dev/null || die "Drive was superseded by STOP or a new mission"
    INTERACTIVE_PHASE="DRIVING"; write_state; write_iteration_state DRIVING
  ) 9<"$LOG_DIR/mode-coordinator.lock"
  record_process_snapshot "$attempt_id-driving"
  echo "DRIVE STARTED — iteration $INTERACTIVE_ITERATION, Autoware control only."
  wait_demo
  wait_gui_braking_guard
  DRIVE_ACTION_ACTIVE=0; trap - ERR
}

hold_demo() {
  load_state
  : >"$LOG_DIR/drive-stop-latch"
  # Keep the GUI, the selected destination and all simulator processes alive.
  ros_exec 'python3 /project/scripts/run/mode_command.py stop' | tee "$LOG_DIR/gui-hold.log"
  stop_drive_trace
  rm -f "$LOG_DIR/mode-coordinator.enabled"
  docker exec "$AW_CONTAINER" pkill -INT -f \
    '^python3 /project/scripts/run/interactive_collision_guard.py' >/dev/null 2>&1 || true
  INTERACTIVE_PHASE="STOPPED"; write_state; write_iteration_state STOPPED
  rm -f "$LOG_DIR/drive-stop-latch"
  echo 'HOLD confirmed — GUI and destination preserved.'
}

pedestrian_test_action() {
  local action="$1"
  load_state
  docker exec "$AW_CONTAINER" mkdir -p /interactive_logs/experimental-perception
  docker exec "$AW_CONTAINER" bash -lc \
    "set -o pipefail; source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; python3 /project/scripts/run/spawn_test_pedestrian.py $action --log-dir /interactive_logs 2>&1 | tee -a /interactive_logs/experimental-perception/pedestrian-$action.jsonl"
}

remove_scenario_actors() {
  load_state
  docker exec "$AW_CONTAINER" bash -lc \
    'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; python3 /project/scripts/run/remove_test_actors.py --log-dir /interactive_logs'
}

wait_demo() {
  load_state
  [[ "$INTERACTIVE_PHASE" == DRIVING || "$INTERACTIVE_PHASE" == STOPPED ]] || die "No active drive to wait for"
  local goal_generation run_id
  goal_generation="$(jq -r '.goal_generation // 1' "$LOG_DIR/route-response.json")"
  run_id="iteration-$INTERACTIVE_ITERATION-goal-$goal_generation"
  local arrival_ticket
  arrival_ticket="$(jq -er '.epoch' "$LOG_DIR/mode-coordinator.json")"
  local attempt_id="${DRIVE_TRACE_RUN_ID:-}" trace_event_arg=""
  if [[ -z "$attempt_id" && -s "$LOG_DIR/drive-trace-active.json" ]]; then
    attempt_id="$(jq -r '.run_id // empty' "$LOG_DIR/drive-trace-active.json")"
  fi
  if [[ -n "$attempt_id" ]]; then
    DRIVE_TRACE_RUN_ID="$attempt_id"
    trace_event_arg="--trace-event-file /interactive_logs/$attempt_id-drive-trace-events.jsonl"
  else
    attempt_id="$run_id"
  fi
  local observation_result=0
  # A STOP is a normal cancellation, not a failed Drive that should submit a
  # second user-owned STOP and overwrite weather's ownership.
  drive_trace_event arrival_wait_process_launch "timeout=disabled ticket=$arrival_ticket"
  if ros_exec "python3 /project/scripts/run/interactive_ros_check.py wait-arrived --no-timeout --ticket $arrival_ticket $trace_event_arg" \
    | tee "$LOG_DIR/$attempt_id-arrived.jsonl"; then
    observation_result=0
  else
    observation_result=$?
  fi
  drive_trace_event arrival_wait_returned "exit_code=$observation_result timeout=disabled"
  stop_drive_trace
  if [[ "$observation_result" == 2 ]]; then
    echo 'Drive observation ended: STOP or a new mission superseded this request.'
    INTERACTIVE_PHASE="STOPPED"; write_state
    return 0
  fi
  [[ "$observation_result" == 0 ]]
  stop_collision_guard "$goal_generation" "$attempt_id"
  INTERACTIVE_PHASE="STOPPED"; write_state; write_iteration_state STOPPED
  record_process_snapshot "$attempt_id-stopped"; sync_logs
  echo "ITERATION $INTERACTIVE_ITERATION PASS — ARRIVED and physical STOP."
  echo "Select a new Goal and run drive, or select a new Start and run apply."
}

stop_all_processes() {
  stop_drive_trace || true
  echo "[2/4] Stopping RViz and session helpers..."
  docker exec "$AW_CONTAINER" pkill -INT -f '^python3 /project/scripts/run/passenger_virtual_ros_adapter.py' || true
  docker exec "$AW_CONTAINER" pkill -INT -f '^python3 /project/scripts/run/weather_odd_monitor.py' || true
  docker exec "$AW_CONTAINER" pkill -INT -f \
    '^python3 /project/src/dynamic_routing/dynamic_route_node.py' || true
  docker exec "$AW_CONTAINER" pkill -INT -f \
    '^rviz2 -d /interactive_logs/dynamic-routing/dynamic.rviz' || true
  docker exec "$AW_CONTAINER" pkill -INT -f \
    '^python3 /project/scripts/run/interactive_collision_guard.py' || true
  docker exec "$AW_CONTAINER" pkill -INT -f '^python3 /project/scripts/run/interactive_pose_manager.py' || true
  docker exec "$AW_CONTAINER" pkill -INT -f '^python3 /project/scripts/run/interactive_pedestrian_tool.py' || true
  docker exec "$AW_CONTAINER" pkill -INT -f '^python3 /project/scripts/run/carla_traffic_manager.py' || true
  docker exec "$AW_CONTAINER" pkill -INT -f '^python3 /project/scripts/run/publish_carla_signals.py' || true
  docker exec "$AW_CONTAINER" pkill -INT -f \
    '/opt/ros/jazzy/bin/ros2 launch /project/launch/town01_interactive_mission.launch.xml' || true
  docker exec "$AW_CONTAINER" pkill -INT -f '^python3 /project/scripts/run/follow_ego_camera.py' || true
  sleep 7
  echo "[3/4] Stopping the CARLA bridge (grace period: 7s)..."
  # stop_bridge intentionally calls die() if processes remain during apply.
  # Isolate that exit here so full session shutdown always reaches docker stop.
  if ! (stop_bridge); then
    echo "WARN: Bridge cleanup was incomplete; continuing with container shutdown." >&2
  fi
}

stop_demo() {
  load_state; set +e
  # Publish the barrier before sending STOP, so the normal Drive loop stops
  # submitting retries. A request already submitted still needs coordination.
  : >"$LOG_DIR/drive-stop-latch"
  rm -f "$LOG_DIR/STOPPED"
  if container_running "$AW_CONTAINER"; then
    echo "[1/4] Requesting Autoware STOP (timeout: 10s)..."
    if ! ros_exec "python3 /project/scripts/run/mode_command.py stop" \
        >"$LOG_DIR/final-stop-request.log" 2>&1; then
      touch "$LOG_DIR/COORDINATED_STOP_UNCONFIRMED" "$LOG_DIR/STOP_FAILED"
      sync_logs
      echo "ERROR: STOP_UNCONFIRMED — mode service or fresh physical STOP unavailable; containers preserved, no forced shutdown." >&2
      return 1
    fi
    stop_drive_trace || {
      echo "ERROR: Drive trace cleanup is unconfirmed; containers preserved." >&2
      return 1
    }
    stop_all_processes; sync_logs
    echo "[4/4] Stopping Autoware container (grace period: 10s)..."
    docker stop --timeout -1 "$AW_CONTAINER" | tee "$LOG_DIR/autoware-container-stop.log"
  else
    echo "Autoware already stopped: $AW_CONTAINER"
    if container_running "$CARLA_CONTAINER"; then
      touch "$LOG_DIR/COORDINATED_STOP_UNCONFIRMED" "$LOG_DIR/STOP_FAILED"
      echo "ERROR: STOP_UNCONFIRMED — Autoware is unavailable; running CARLA preserved without forced shutdown." >&2
      return 1
    fi
  fi
  # `stop` ends the complete interactive session, including CARLA even when
  # start reused a container that was already running.
  if container_running "$CARLA_CONTAINER"; then
    echo "Stopping CARLA container (grace period: ${CARLA_STOP_TIMEOUT_SEC}s)..."
    docker stop --timeout -1 "$CARLA_CONTAINER" | tee "$LOG_DIR/carla-stop.log"
    local carla_exit_code
    carla_exit_code="$(docker inspect -f '{{.State.ExitCode}}' "$CARLA_CONTAINER")"
    printf '{"container":"%s","exit_code":%s,"grace_seconds":%s}\n' \
      "$CARLA_CONTAINER" "$carla_exit_code" "$CARLA_STOP_TIMEOUT_SEC" \
      >"$LOG_DIR/carla-stop-result.json"
    if [[ "$carla_exit_code" == 137 ]]; then
      touch "$LOG_DIR/STOP_FAILED"
      echo "ERROR: CARLA exceeded the SIGTERM grace period and exited 137; shutdown is not clean." >&2
      return 1
    fi
  else
    echo "CARLA already stopped: $CARLA_CONTAINER" | tee "$LOG_DIR/carla-stop.log"
  fi
  sync_logs
  if container_running "$AW_CONTAINER" || container_running "$CARLA_CONTAINER"; then
    touch "$LOG_DIR/STOP_FAILED"
    echo "ERROR: Session containers are still running; see $LOG_DIR/*-stop.log" >&2
    return 1
  fi
  if [[ -e "$LOG_DIR/drive-request-uncertain" || -e "$LOG_DIR/COORDINATED_STOP_UNCONFIRMED" ]]; then
    touch "$LOG_DIR/STOP_FAILED"
    echo "ERROR: An earlier Drive service outcome is unknown; physical STOP was not verified." >&2
    return 1
  fi
  INTERACTIVE_PHASE="STOPPED"; write_state; write_iteration_state STOPPED
  rm -f "$LOG_DIR/STOP_FAILED"
  touch "$LOG_DIR/STOPPED"
  echo "STOP COMPLETE — containers and logs were preserved."
  echo "Logs: $LOG_DIR"; set -e
}

case "${1:-}" in
  start) start_demo ;; apply) apply_start ;; status) status_demo ;; drive) drive_demo ;;
  spawn_pedestrian) pedestrian_test_action spawn ;;
  remove_pedestrians) pedestrian_test_action remove ;;
  remove_actors) remove_scenario_actors ;;
  wait) wait_demo ;; hold) hold_demo ;; stop) stop_demo ;; -h|--help|help) usage ;; *) usage; exit 2 ;;
esac
