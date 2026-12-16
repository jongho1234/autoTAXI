#!/usr/bin/env bash
# Opt-in persistent Autoware/RViz interactive session. Official baseline is separate.
set -Eeuo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
RUNTIME_SCRIPT_PATH="$(realpath -e -- "${BASH_SOURCE[0]}")"
source "$ROOT_DIR/scripts/run/interactive_session_runtime.sh"
LOG_ROOT="$ROOT_DIR/logs"
CURRENT_LINK="$LOG_ROOT/interactive-persistent-current"
CARLA_CONTAINER_DEFAULT="${INTERACTIVE_CARLA_CONTAINER_OVERRIDE:-carla_0915}"
# Interactive demonstrations retain the GUI. Bulk validation defaults to the
# camera-free profile validated in Phase22.8; explicit mode always wins.
CARLA_WORKLOAD="${CARLA_WORKLOAD:-interactive}"
case "$CARLA_WORKLOAD" in
  interactive) CARLA_DEFAULT_RENDER_MODE=gui ;;
  validation) CARLA_DEFAULT_RENDER_MODE=no-rendering ;;
  *) echo "CARLA_WORKLOAD must be interactive or validation" >&2; exit 2 ;;
esac
export CARLA_RENDER_MODE="${CARLA_RENDER_MODE:-$CARLA_DEFAULT_RENDER_MODE}"
CARLA_RES_X="${CARLA_RES_X:-800}"
CARLA_RES_Y="${CARLA_RES_Y:-450}"
# UE4.26's Vulkan RHI thread has crashed in FPackedUniformBuffers::Init on
# this host. Keep GUI rendering, but submit RHI work on the render thread.
# This does not change the simulator tick or vehicle/control settings.
CARLA_RHI_THREAD="${CARLA_RHI_THREAD:-0}"
# Bound interactive renderer load, especially during asynchronous map loading.
# World fixed_delta_seconds and the bridge's synchronous tick remain unchanged.
CARLA_MAX_FPS="${CARLA_MAX_FPS:-30}"
AUTOWARE_IMAGE="self-driving-car/autoware-carla:1.9.0-bootstrap"
MAP_ROOT="${AUTOWARE_MAP_ROOT:-$HOME/autoware_data/maps}"
INTERACTIVE_MAP_NAME="${INTERACTIVE_MAP:-Town01}"
INTERACTIVE_SIGNAL_MODE_FROM_ENV="${INTERACTIVE_SIGNAL_MODE+x}"
INTERACTIVE_SIGNAL_MODE="${INTERACTIVE_SIGNAL_MODE:-off}"
TOWN03_MAP_VARIANT_FROM_ENV="${TOWN03_MAP_VARIANT+x}"
TOWN03_MAP_VARIANT="${TOWN03_MAP_VARIANT:-original}"
REQUESTED_EGO_MODEL="${EGO_VEHICLE_MODEL:-}"
INTERACTIVE_LIDAR_DETECTION_MODEL="${INTERACTIVE_LIDAR_DETECTION_MODEL:-clustering}"
case "$INTERACTIVE_LIDAR_DETECTION_MODEL" in
  clustering|centerpoint) ;;
  *) echo "INTERACTIVE_LIDAR_DETECTION_MODEL must be clustering or centerpoint" >&2; exit 2 ;;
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
DRIVE_TRACE_RUN_ID=""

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
  [[ "$CARLA_MAX_FPS" =~ ^[1-9][0-9]*$ ]] || die "CARLA_MAX_FPS must be a positive integer"
  local actual desired backup actual_display actual_authority actual_network actual_auth_env
  local render_args=(-windowed "-ResX=$CARLA_RES_X" "-ResY=$CARLA_RES_Y")
  case "$CARLA_RENDER_MODE" in
    gui) ;;
    no-rendering|offscreen) render_args=(-RenderOffScreen "-ResX=$CARLA_RES_X" "-ResY=$CARLA_RES_Y") ;;
    *) die "CARLA_RENDER_MODE must be gui, no-rendering or offscreen" ;;
  esac
  local runtime_args=(-vulkan -nosound -quality-level=Low "${render_args[@]}")
  [[ "$CARLA_RHI_THREAD" == 0 ]] && runtime_args+=(-norhithread)
  if [[ "$CARLA_RENDER_MODE" != no-rendering ]]; then
    runtime_args+=("-ExecCmds=t.MaxFPS $CARLA_MAX_FPS")
  fi
  actual="$(docker inspect -f '{{json .Config.Cmd}}' "$CARLA_CONTAINER_DEFAULT")"
  desired="$(jq -cn --args '$ARGS.positional' -- /bin/bash ./CarlaUE4.sh "${runtime_args[@]}")"
  actual_display="$(docker inspect -f '{{json .Config.Env}}' "$CARLA_CONTAINER_DEFAULT" | jq -r '.[] | select(startswith("DISPLAY=")) | ltrimstr("DISPLAY=")')"
  actual_authority="$(docker inspect -f '{{json .Mounts}}' "$CARLA_CONTAINER_DEFAULT" | jq -r --arg source "$XAUTHORITY_PATH" 'any(.[]; .Source == $source and .Destination == "/tmp/interactive.Xauthority" and .RW == false)')"
  actual_network="$(docker inspect -f '{{.HostConfig.NetworkMode}}' "$CARLA_CONTAINER_DEFAULT")"
  actual_auth_env="$(docker inspect -f '{{json .Config.Env}}' "$CARLA_CONTAINER_DEFAULT" | jq -r '.[] | select(startswith("XAUTHORITY=")) | ltrimstr("XAUTHORITY=")')"
  if [[ "$actual" == "$desired" && "$actual_display" == "$INTERACTIVE_DISPLAY" &&
        "$actual_authority" == true && "$actual_network" == host && "$actual_auth_env" == /tmp/interactive.Xauthority ]]; then
    return 1
  fi
  container_running "$CARLA_CONTAINER_DEFAULT" && \
    die "Running CARLA uses different launch/display/auth settings; stop it safely before changing the session"
  backup="${CARLA_CONTAINER_DEFAULT}_saved_$(date +%Y%m%d_%H%M%S)"
  echo "Preserving stopped container as $backup; creating $CARLA_RENDER_MODE / Low runtime"
  docker rename "$CARLA_CONTAINER_DEFAULT" "$backup"
  docker create --name "$CARLA_CONTAINER_DEFAULT" --gpus all --privileged --network host \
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
  source "$CURRENT_LINK/state.env"
  export CARLA_RENDER_MODE="${INTERACTIVE_RENDER_MODE:-gui}"
  LOG_DIR="$INTERACTIVE_LOG_DIR"
  AW_CONTAINER="$INTERACTIVE_AW_CONTAINER"
  CARLA_CONTAINER="$INTERACTIVE_CARLA_CONTAINER"
  INTERACTIVE_MAP_NAME="${INTERACTIVE_MAP_NAME:-Town01}"
  INTERACTIVE_SIGNAL_MODE="${INTERACTIVE_SIGNAL_MODE:-off}"
  configure_map
}

write_state() {
  cat >"$LOG_DIR/state.env" <<EOF
INTERACTIVE_RENDER_MODE=$(printf '%q' "$CARLA_RENDER_MODE")
INTERACTIVE_SESSION_DISPLAY=$(printf '%q' "$INTERACTIVE_DISPLAY")
INTERACTIVE_LOG_DIR=$(printf '%q' "$LOG_DIR")
INTERACTIVE_SESSION_ENTRYPOINT=$(printf '%q' "$INTERACTIVE_SESSION_ENTRYPOINT")
INTERACTIVE_AW_CONTAINER=$(printf '%q' "$AW_CONTAINER")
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
  while IFS= read -r container; do
    [[ -n "$container" ]] || continue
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
  [[ "$TOWN03_MAP_VARIANT" == original || "$TOWN03_MAP_VARIANT" == corrected_v2 ]] || \
    die "TOWN03_MAP_VARIANT must be original or corrected_v2"
  if [[ "$INTERACTIVE_MAP_NAME" == Town03 && "$TOWN03_MAP_VARIANT" == corrected_v2 ]]; then
    [[ "$INTERACTIVE_SIGNAL_MODE" == carla ]] || die "corrected_v2 requires the audited CARLA signal map"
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
    if ss -ltn | grep -Eq '[:.]2000[[:space:]]'; then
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
      "source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; export PYTHONPATH=/project/src:\${PYTHONPATH:-}; exec python3 /project/src/dynamic_routing/dynamic_route_node.py --map-path $map_path --log-dir /interactive_logs/dynamic-routing > /tmp/interactive-dynamic-routing.log 2>&1"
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
  [[ "$CARLA_RENDER_MODE" == "$requested_runtime_mode" ]] || die "Stop the active $CARLA_RENDER_MODE session before changing to $requested_runtime_mode"
  container_running "$CARLA_CONTAINER" || die "Managed Autoware is running but its CARLA container is stopped"
  [[ "$INTERACTIVE_MAP_NAME" == "${INTERACTIVE_MAP:-Town01}" ]] || \
    die "A $INTERACTIVE_MAP_NAME session is running; stop it before starting ${INTERACTIVE_MAP:-Town01}"

  if [[ "$INTERACTIVE_MAP_NAME" == Town03 && -n "$TOWN03_MAP_VARIANT_FROM_ENV" ]]; then
    local active_map active_hash wanted_hash
    active_map="$(docker exec "$AW_CONTAINER" bash -lc 'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; ros2 param get /map/lanelet2_map_loader lanelet2_map_path' | sed -n 's/^String value is: //p')"
    [[ -n "$active_map" ]] || die "Cannot identify the currently loaded map; preserving the session"
    active_hash="$(docker exec "$AW_CONTAINER" sha256sum "$active_map" | cut -d' ' -f1)"
    case "$TOWN03_MAP_VARIANT" in
      original) wanted_hash="$(docker exec "$AW_CONTAINER" sha256sum /home/aw/autoware_map/Town03/lanelet2_map.osm | cut -d' ' -f1)" ;;
      corrected_v2) wanted_hash=f030dfe9dd5c226f60248f195d95c8abdf8751598c971f5454657e8688e35adf ;;
      *) die "TOWN03_MAP_VARIANT must be original or corrected_v2" ;;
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
      "source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; exec python3 /project/scripts/run/interactive_pose_manager.py --phase persistent --log-dir /interactive_logs --map-path /home/aw/autoware_map/$INTERACTIVE_MAP_NAME/lanelet2_map.osm --carla-map-suffix $CARLA_MAP_SUFFIX $rain_parking_args $SAME_GOAL_LC_FALLBACK_ARGS $FRONT_VEHICLE_RESPONSE_ARGS > /tmp/interactive-persistent-manager.log 2>&1"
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
    sources+=("/tmp/interactive-persistent-bridge-$INTERACTIVE_ITERATION.log")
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
      ros_exec 'python3 /project/scripts/run/mode_command.py stop' >>"$LOG_DIR/gui-drive-failure-stop.log" 2>&1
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
      accel_map_arg="accel_map:=/project/config/vehicles/ford_crown/accel_map.csv"
      # Crown-only candidate: isolated Town03 hill A/B confirmed .4 stalls
      # and .5 climbs. Keep CSV, braking and all Native safety limits intact.
      # Full Autoware hill/signal/corner regression remains to be verified.
      max_throttle=0.5
    fi
  fi
  log="/tmp/interactive-persistent-bridge-$iteration.log"
  docker exec -d "$AW_CONTAINER" bash -lc \
    "source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; exec ros2 launch /project/launch/town01_persistent_bridge.launch.py spawn_point:=\"$spawn\" carla_map:=$CARLA_MAP_NAME sensor_mapping_file:=/interactive_logs/sensor_mapping.yaml ego_vehicle_model:=$ego_model $axle_arg max_throttle:=$max_throttle $accel_map_arg > $log 2>&1"
  wait_for_log "$log" "[CARLA READY] WORLD READY: PASS" 150
  wait_for_log "$log" "[PERSISTENT CLOCK]" 10
}

stop_bridge() {
  set +e
  docker exec "$AW_CONTAINER" pkill -INT -f \
    '/opt/ros/jazzy/bin/ros2 launch /project/launch/town01_persistent_bridge.launch.py' || true
  sleep 7
  # A converter restarted independently for calibration is no longer a child
  # of the launch process. Stop it only after the tick owner has exited.
  if ! docker exec "$AW_CONTAINER" pgrep -f \
    'town01_persistent_bridge.launch.py|persistent_carla_interface.py' >/dev/null; then
    docker exec "$AW_CONTAINER" pkill -INT -f \
      '^/opt/autoware/autoware_raw_vehicle_cmd_converter/lib/autoware_raw_vehicle_cmd_converter/autoware_raw_vehicle_cmd_converter_node([[:space:]]|$)' || true
    sleep 2
  fi
  if docker exec "$AW_CONTAINER" pgrep -af \
    'town01_persistent_bridge.launch.py|persistent_carla_interface.py|autoware_raw_vehicle_cmd_converter_node' \
    >"$LOG_DIR/iteration-$INTERACTIVE_ITERATION-bridge-after-stop.log" 2>&1; then
    set -e
    die "Bridge processes remain after graceful stop"
  fi
  set -e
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
    "source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; exec python3 /project/scripts/run/publish_carla_signals.py $manifest /home/aw/autoware_map/Town03/lanelet2_map.osm > /interactive_logs/carla-signals.jsonl 2>&1"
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

start_demo() {
  local requested_render_mode="$CARLA_RENDER_MODE"
  local requested_entrypoint
  requested_entrypoint="$(interactive_resolve_session_entrypoint "$ROOT_DIR" "${INTERACTIVE_ENTRYPOINT:-$0}")" || \
    die "Unsupported session entrypoint"
  local requested_map="${INTERACTIVE_MAP:-Town01}"
  local requested_signal_mode="${INTERACTIVE_SIGNAL_MODE:-off}"
  if [[ -z "$INTERACTIVE_SIGNAL_MODE_FROM_ENV" && "$requested_map" == Town03 ]]; then
    requested_signal_mode="$(town03_profile_value signal_mode)"
  fi
  CURRENT_ACTION="checking for a reusable interactive session"
  if reuse_current_session; then
    [[ "$CARLA_RENDER_MODE" == "$requested_render_mode" ]] || die "Stop the active session before changing render mode"
    [[ -z "$INTERACTIVE_SIGNAL_MODE_FROM_ENV" || "$INTERACTIVE_SIGNAL_MODE" == "$requested_signal_mode" ]] || \
      die "Running session uses signal mode $INTERACTIVE_SIGNAL_MODE; stop it before changing to $requested_signal_mode"
    return 0
  fi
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
  local vehicle_config_mount=()
  local rain_parking_args=""
  local route_lane_change_left="false" route_lane_change_right="false"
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
    if [[ "$TOWN03_MAP_VARIANT" == corrected_v2 ]]; then
      mv "$LOG_DIR/maps/Town03/lanelet2_map.osm" "$LOG_DIR/maps/Town03/lanelet2_map.base.osm"
      mv "$LOG_DIR/maps/Town03/lanelet2_map.manifest.json" "$LOG_DIR/maps/Town03/lanelet2_map.base.manifest.json"
      python3 "$ROOT_DIR/scripts/maps/select_town03_corrected_v2.py" \
        "$LOG_DIR/maps/Town03/lanelet2_map.base.osm" \
        "$ROOT_DIR/maps/Town03_corrected_v2/lanelet2_map.osm" \
        "$LOG_DIR/maps/Town03/lanelet2_map.osm" \
        --manifest "$LOG_DIR/maps/Town03/lanelet2_map.base.manifest.json" \
        >"$LOG_DIR/corrected-map-selection.json"
    fi
    signal_map_mount=(-v "$LOG_DIR/maps/Town03/lanelet2_map.osm:/home/aw/autoware_map/Town03/lanelet2_map.osm:ro")
    control_config_mount=(-v "$ROOT_DIR/config/maps/town03_longitudinal.param.yaml:/opt/autoware/autoware_launch/share/autoware_launch/config/control/trajectory_follower/longitudinal/pid.param.yaml:ro")
    # parking_policy is constructor-only in the installed Goal Planner.
    control_config_mount+=(-v "$ROOT_DIR/config/maps/town03_goal_planner.param.yaml:/opt/autoware/autoware_launch/share/autoware_launch/config/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/goal_planner/goal_planner.param.yaml:ro")
    control_config_mount+=(-v "$ROOT_DIR/config/maps/town03_behavior_path_planner.param.yaml:/opt/autoware/autoware_launch/share/autoware_launch/config/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/behavior_path_planner.param.yaml:ro")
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
  build_cache_root="$HOME/.cache/self_driving_car/runtime-builds/$build_cache_image"
  mkdir -p "$build_cache_root"/{rviz-overlay,rviz-build,bpp-diagnostics,bpp-frenet}
  docker run -d --name "$AW_CONTAINER" --gpus all --network host --cap-add NET_ADMIN \
    -v "$build_cache_root/rviz-overlay:/tmp/interactive-rviz-overlay:rw" \
    -v "$build_cache_root/rviz-build:/tmp/interactive-rviz-build:rw" \
    -v "$build_cache_root/bpp-diagnostics:/tmp/autoware-lane-change-diagnostics-0.52.0:rw" \
    -v "$build_cache_root/bpp-frenet:/tmp/autoware-lane-change-frenet-kink-0.52.0:rw" \
    -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e ROS_DOMAIN_ID="$ROS_DOMAIN_ID_VALUE" \
    -e CARLA_RENDER_MODE="$CARLA_RENDER_MODE" -e PYTHONUNBUFFERED=1 -e "DISPLAY=$INTERACTIVE_DISPLAY" -e QT_X11_NO_MITSHM=1 -e XAUTHORITY=/tmp/interactive.Xauthority \
    -v "$ROOT_DIR:/project:ro" -v "$planning_config:/opt/autoware/autoware_launch/share/autoware_launch/config/planning/scenario_planning/common/common.param.yaml:ro" \
    -v "$MAP_ROOT:/home/aw/autoware_map:ro" \
    "${signal_map_mount[@]}" \
    "${control_config_mount[@]}" \
    "${vehicle_config_mount[@]}" \
    -v "$LOG_DIR:/interactive_logs:rw" -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v "$XAUTHORITY_PATH:/tmp/interactive.Xauthority:ro" "$AUTOWARE_IMAGE" sleep infinity \
    | tee "$LOG_DIR/autoware-container-start.log"
  docker exec "$AW_CONTAINER" python3 /project/scripts/run/carla_runtime_profile.py \
    /opt/autoware/autoware_carla_interface/share/autoware_carla_interface/config/sensor_mapping_light_weight.yaml \
    /interactive_logs/sensor_mapping.yaml | tee "$LOG_DIR/render-profile.json"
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
  if [[ "$INTERACTIVE_MAP_NAME" == Town03 ]]; then
    # Create the panel's static graph before Autoware launches RViz. The panel
    # reads this file at startup; starting the node afterward can leave its map
    # view empty for the lifetime of that RViz process.
    CURRENT_ACTION="preparing Dijkstra data for the integrated RViz panel"
    start_dijkstra_panel_data
  fi
  CURRENT_ACTION="preparing RViz config with interactive panel"
  ensure_rviz_panel_plugin
  CURRENT_ACTION="starting persistent Autoware and RViz"
  docker exec -d "$AW_CONTAINER" bash -lc \
    "source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; source /tmp/interactive-rviz-overlay/install/setup.bash; exec ros2 launch /project/launch/town01_interactive_mission.launch.xml map_path:=/home/aw/autoware_map/$INTERACTIVE_MAP_NAME enable_route_lane_change_left:=$route_lane_change_left enable_route_lane_change_right:=$route_lane_change_right lidar_detection_model_type:=$INTERACTIVE_LIDAR_DETECTION_MODEL rviz_config:=/interactive_logs/interactive.rviz > /tmp/interactive-persistent-autoware.log 2>&1"
  ros_exec 'python3 /project/scripts/run/interactive_ros_check.py wait-localization --timeout 240' \
    | tee "$LOG_DIR/preview-localization-ready.jsonl"
  if [[ "$INTERACTIVE_MAP_NAME" == Town03 ]]; then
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
    if [[ "$TOWN03_MAP_VARIANT" == corrected_v2 || "$REQUESTED_EGO_MODEL" == vehicle.ford.crown ]]; then
      local check_mode
      check_mode="$(ros_exec 'ros2 param get /planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner side_shift.drivable_area_check_mode' | sed -n 's/^.* value is: //p')"
      [[ "$check_mode" == 1 || "$check_mode" == 2 ]] || die "corrected_v2 requires an enabled Side Shift drivable-area check"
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
  docker exec -d "$AW_CONTAINER" bash -lc \
      "source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; exec python3 /project/scripts/run/interactive_pose_manager.py --phase persistent --log-dir /interactive_logs --map-path /home/aw/autoware_map/$INTERACTIVE_MAP_NAME/lanelet2_map.osm --carla-map-suffix $CARLA_MAP_SUFFIX $rain_parking_args $SAME_GOAL_LC_FALLBACK_ARGS $FRONT_VEHICLE_RESPONSE_ARGS > /tmp/interactive-persistent-manager.log 2>&1"
  wait_for_log /tmp/interactive-persistent-manager.log '"event": "manager_started"' 20
  CURRENT_ACTION="starting Town03 CARLA signal publisher"; start_signal_publisher
  CURRENT_ACTION="starting RViz pedestrian-to-CARLA bridge"; start_pedestrian_tool_listener
  CURRENT_ACTION="starting RViz control command dispatcher"; start_ui_dispatcher
  record_process_snapshot session-start
  record_gpu_snapshot
  sync_logs; trap - ERR; touch "$LOG_DIR/START_READY"
  echo; echo "START PASS — Autoware and RViz will remain persistent."
  echo "In RViz, select Start with 2D Pose Estimate; it applies automatically. Then select Goal and press Drive."
  echo "Logs: $LOG_DIR"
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
  mark_apply_stage respawn_begin
  CURRENT_ACTION="pausing spectator follow during Ego respawn"; stop_camera_follower
  CURRENT_ACTION="stopping the sole bridge/tick owner"; stop_bridge
  CURRENT_ACTION="starting bridge with selected new Ego"; start_bridge "$INTERACTIVE_ITERATION" "$spawn"
  docker exec "$AW_CONTAINER" python3 /project/scripts/run/baseline_carla_check.py prepare --timeout 30 \
    --start-x "$start_x" --start-y "$start_y" --expected-map-suffix "$CARLA_MAP_SUFFIX" \
    | tee "$LOG_DIR/iteration-$INTERACTIVE_ITERATION-world-prepare.json"
  mark_apply_stage ego_world_ready
  CURRENT_ACTION="following the respawned Ego with the CARLA spectator"; start_camera_follower
  # Reset observes the same 3s/10-sample sensor proof concurrently with standstill.
  mark_apply_stage localization_begin
  CURRENT_ACTION="official localization reinitialization at the selected pose"
  local localization_limits=""
  if [[ "$INTERACTIVE_MAP_NAME" == "Town03" ]]; then
    localization_limits="--localization-tolerance $(town03_profile_value localization_tolerance_m) --yaw-tolerance-deg $(town03_profile_value localization_yaw_tolerance_deg) --lanelet-map /home/aw/autoware_map/Town03/lanelet2_map.osm"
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
  local command_ticket drive_request_result=0
  command_ticket="$(jq -er '.epoch' "$LOG_DIR/mode-coordinator.json")"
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
  # --interactive checks the CURRENT Route, Localization, trajectory,
  # diagnostic availability and 2s physical HOLD in the same observation loop.
  # Do not start another ROS process to repeat those checks before/after it.
  CURRENT_ACTION="requesting Autoware autonomous mode"
  local request_log="$LOG_DIR/$attempt_id-autonomous-request.log"
  : >"$request_log"
  start_drive_trace "$attempt_id" || die "Read-only Drive trace did not start; Drive request withheld"
  drive_trace_event drive_request_started "ticket=$command_ticket"
  DRIVE_ACTION_ACTIVE=1
  if ros_exec "python3 /project/scripts/run/mode_command.py drive --interactive --ticket $command_ticket" 2>&1 | tee -a "$request_log"; then
    drive_trace_event drive_request_returned 'exit_code=0'
  else
    drive_request_result=$?
    drive_trace_event drive_request_returned "exit_code=$drive_request_result"
    return "$drive_request_result"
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
  stop_drive_trace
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
  drive_trace_event arrival_wait_process_launch "timeout_sec=240 ticket=$arrival_ticket"
  if ros_exec "python3 /project/scripts/run/interactive_ros_check.py wait-arrived --timeout 240 --ticket $arrival_ticket $trace_event_arg" \
    | tee "$LOG_DIR/$attempt_id-arrived.jsonl"; then
    observation_result=0
  else
    observation_result=$?
  fi
  drive_trace_event arrival_wait_returned "exit_code=$observation_result timeout_sec=240"
  drive_trace_event drive_wait_returned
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
    if ! stop_drive_trace; then
      echo "ERROR: Drive trace cleanup is unconfirmed; containers preserved." >&2
      return 1
    fi
    stop_all_processes; sync_logs
    echo "[4/4] Stopping Autoware container (grace period: 10s)..."
    docker stop -t 10 "$AW_CONTAINER" | tee "$LOG_DIR/autoware-container-stop.log"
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
    echo "Stopping CARLA container (grace period: 15s)..."
    docker stop -t 15 "$CARLA_CONTAINER" | tee "$LOG_DIR/carla-stop.log"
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
