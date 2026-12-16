#!/usr/bin/env bash
# Shared, fail-closed session entrypoint and runtime-code manifest helpers.

interactive_resolve_session_entrypoint() {
  local root="$1" candidate="$2"
  root="$(realpath -e -- "$root")" || return 1
  [[ "$candidate" == /* ]] || candidate="$root/$candidate"
  candidate="$(realpath -e -- "$candidate")" || return 1
  case "$candidate" in
    "$root/scripts/run/interactive_demo.sh"|\
    "$root/scripts/run/interactive_persistent_demo.sh"|\
    "$root/scripts/run/interactive_persistent_demo_v4.sh") printf '%s\n' "$candidate" ;;
    *) echo "Unsupported interactive session entrypoint: $candidate" >&2; return 1 ;;
  esac
}

interactive_runtime_engine_for_entrypoint() {
  local root="$1" entrypoint="$2"
  root="$(realpath -e -- "$root")" || return 1
  case "$entrypoint" in
    "$root/scripts/run/interactive_demo.sh"|\
    "$root/scripts/run/interactive_persistent_demo.sh")
      printf '%s\n' "$root/scripts/run/interactive_persistent_demo.sh" ;;
    "$root/scripts/run/interactive_persistent_demo_v4.sh")
      printf '%s\n' "$root/scripts/run/interactive_persistent_demo_v4.sh" ;;
    *) echo "Unsupported saved session entrypoint: $entrypoint" >&2; return 1 ;;
  esac
}

interactive_runtime_manifest_paths() {
  local root="$1" entrypoint="$2" engine
  root="$(realpath -e -- "$root")" || return 1
  engine="$(interactive_runtime_engine_for_entrypoint "$root" "$entrypoint")" || return 1
  {
    realpath --relative-to="$root" -- "$entrypoint"
    realpath --relative-to="$root" -- "$engine"
    printf '%s\n' \
      scripts/run/interactive_session_runtime.sh \
      scripts/run/persistent_carla_interface.py \
      scripts/run/carla_lidar_mapping.py \
      scripts/run/unrecognized_obstacle_points.py \
      scripts/run/carla_runtime_profile.py \
      scripts/run/verify_carla_lidar_profile.py \
      scripts/run/mode_command.py \
      scripts/run/drive_stop_coordinator.py \
      scripts/run/interactive_gui_mode.py \
      src/route_ownership.py \
      src/passenger/route_contract.py \
      src/passenger/virtual_ros_adapter.py \
      src/passenger/virtual_service.py \
      src/pull_over/weather_execution.py \
      src/pull_over/passenger_workflow.py \
      src/dynamic_routing/autoware_reroute.py \
      src/dynamic_routing/dynamic_route_node.py \
      config/dynamic_routing.yaml \
      scripts/run/gui_weather_executor.py \
      scripts/run/interactive_pose_manager.py \
      scripts/run/preemptive_lane_change.py \
      scripts/run/interactive_drive_trace.py \
      src/front_vehicle_response/policy.py \
      src/front_vehicle_response/__init__.py \
      src/front_vehicle_response/live_inputs.py \
      src/front_vehicle_response/native_evidence.py \
      src/front_vehicle_response/native_worker.py \
      src/front_vehicle_response/ros_adapter.py \
      scripts/run/front_vehicle_admission.py \
      config/candidates/town03_front_vehicle_long_range_lidar.yaml \
      config/front_vehicle_response.yaml \
      config/maps/town03_v4_markings.json \
      scripts/run/ros2_lane_change_debug_prefix.sh \
      scripts/run/build_bpp_lane_change_diagnostics.sh \
      docker/autoware-carla/patches/autoware-universe-0.52.0-lane-change-rejection-diagnostics.patch
    if [[ "$engine" == "$root/scripts/run/interactive_persistent_demo_v4.sh" ]]; then
      printf '%s\n' \
        scripts/run/carla_traffic_manager.py \
        scripts/run/interactive_scenarios.py \
        scripts/run/roundabout_traffic.py \
        scripts/run/start_interactive_scenarios.sh \
        config/demos/town03_scenarios.json \
        config/demos/town03_scenario_verification.json \
        src/passenger/weather_handoff.py \
        scripts/run/gui_braking_distance_guard.py \
        scripts/run/carla_ego_torque.py \
        scripts/run/build_bpp_frenet_kink_fix.sh \
        scripts/run/verify_bpp_frenet_kink_runtime.py \
        docker/autoware-carla/patches/autoware-universe-0.52.0-frenet-kink-fix.patch
    fi
  } | awk '!seen[$0]++'
}

interactive_record_runtime_code_versions() {
  local root="$1" entrypoint="$2" running_engine="$3" destination="$4"
  local expected_engine temporary
  expected_engine="$(interactive_runtime_engine_for_entrypoint "$root" "$entrypoint")" || return 1
  running_engine="$(realpath -e -- "$running_engine")" || return 1
  [[ "$running_engine" == "$expected_engine" ]] || {
    echo "Session entrypoint/runtime mismatch: expected $expected_engine, running $running_engine" >&2
    return 1
  }
  temporary="$destination.tmp.$$"
  if ! (cd "$root" && mapfile -t files < <(interactive_runtime_manifest_paths "$root" "$entrypoint") &&
        sha256sum "${files[@]}") >"$temporary"; then
    rm -f "$temporary"
    return 1
  fi
  mv -f -- "$temporary" "$destination"
}

interactive_verify_runtime_code_versions() {
  local root="$1" entrypoint="$2" running_engine="$3" manifest="$4"
  local expected_engine actual temporary
  [[ -s "$manifest" ]] || { echo "Runtime code manifest is missing" >&2; return 1; }
  expected_engine="$(interactive_runtime_engine_for_entrypoint "$root" "$entrypoint")" || return 1
  running_engine="$(realpath -e -- "$running_engine")" || return 1
  [[ "$running_engine" == "$expected_engine" ]] || {
    echo "Dispatcher selected $entrypoint but executed $running_engine (expected $expected_engine)" >&2
    return 1
  }
  temporary="$manifest.check.$$"
  if ! (cd "$root" && mapfile -t files < <(interactive_runtime_manifest_paths "$root" "$entrypoint") &&
        sha256sum "${files[@]}") >"$temporary"; then
    rm -f "$temporary"
    return 1
  fi
  if ! cmp -s -- "$manifest" "$temporary"; then
    diff -u -- "$manifest" "$temporary" >&2 || true
    rm -f -- "$temporary"
    echo "Runtime code differs from the immutable session-start manifest" >&2
    return 1
  fi
  rm -f -- "$temporary"
}

# Read-only trace shared by the ordinary and V4 runners. DRIVE is withheld if
# the trace cannot be started; cleanup only signals the exact recorded process.
drive_trace_event() {
  local event="$1" detail="${2:-}" run_id="${DRIVE_TRACE_RUN_ID:-}"
  [[ -n "$run_id" ]] || return 0
  if ! python3 - "$LOG_DIR/$run_id-drive-trace-events.jsonl" "$event" "$detail" <<'PY'
import json,sys,time
with open(sys.argv[1], 'a', encoding='utf-8') as f:
    f.write(json.dumps({'wall_time_unix':time.time(), 'event':sys.argv[2],
                        'detail':sys.argv[3]})+'\n')
PY
  then
    echo "WARN: Drive trace event could not be recorded: $event" >&2
  fi
}

start_drive_trace() {
  local run_id="$1" pid_file="/interactive_logs/$1-drive-trace.pid" pid="" attempt
  local ndt_capture_arg=""
  if [[ "${INTERACTIVE_DRIVE_TRACE_NDT_CAPTURE:-0}" == 1 ]]; then
    ndt_capture_arg="--ndt-capture"
  fi
  [[ "$run_id" =~ ^[A-Za-z0-9_.-]+$ ]] || { echo 'Invalid Drive trace attempt ID' >&2; return 1; }
  DRIVE_TRACE_RUN_ID="$run_id"
  if ! : >"$LOG_DIR/$run_id-drive-trace-events.jsonl"; then
    DRIVE_TRACE_RUN_ID=""
    return 1
  fi
  if ! docker exec -d "$AW_CONTAINER" bash -lc \
    "source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; nohup python3 /project/scripts/run/interactive_drive_trace.py --output /interactive_logs/$run_id-drive-trace.jsonl --events /interactive_logs/$run_id-drive-trace-events.jsonl --coordinator-dir /interactive_logs --duration 360 --hz 5 $ndt_capture_arg >/tmp/$run_id-drive-trace.log 2>&1 </dev/null & echo \$! > $pid_file"; then
    pid="$(docker exec "$AW_CONTAINER" cat "$pid_file" 2>/dev/null || true)"
    if [[ "$pid" =~ ^[0-9]+$ ]]; then stop_drive_trace || true; else DRIVE_TRACE_RUN_ID=""; fi
    return 1
  fi
  for attempt in {1..30}; do
    if docker exec "$AW_CONTAINER" test -s "/interactive_logs/$run_id-drive-trace.jsonl"; then
      pid="$(docker exec "$AW_CONTAINER" cat "$pid_file" 2>/dev/null || true)"
      [[ "$pid" =~ ^[0-9]+$ ]] || break
      jq -n --arg run_id "$run_id" --argjson pid "$pid" \
        '{run_id:$run_id,pid:$pid}' >"$LOG_DIR/drive-trace-active.json.tmp.$$"
      mv -f -- "$LOG_DIR/drive-trace-active.json.tmp.$$" "$LOG_DIR/drive-trace-active.json"
      drive_trace_event trace_started "pid=$pid"
      return 0
    fi
    sleep 0.1
  done
  echo "WARN: Drive trace did not become ready for $run_id" >&2
  docker exec "$AW_CONTAINER" cat "/tmp/$run_id-drive-trace.log" 2>/dev/null >&2 || true
  pid="$(docker exec "$AW_CONTAINER" cat "$pid_file" 2>/dev/null || true)"
  if [[ "$pid" =~ ^[0-9]+$ ]]; then
    DRIVE_TRACE_RUN_ID="$run_id"
    stop_drive_trace || true
  else
    DRIVE_TRACE_RUN_ID=""
  fi
  return 1
}

stop_drive_trace() {
  local run_id="${DRIVE_TRACE_RUN_ID:-}" pid_file pid process attempt
  local active_file="$LOG_DIR/drive-trace-active.json"
  if [[ -z "$run_id" && -s "$active_file" ]]; then
    run_id="$(jq -r '.run_id // empty' "$active_file" 2>/dev/null || true)"
  fi
  [[ -n "$run_id" ]] || return 0
  [[ "$run_id" =~ ^[A-Za-z0-9_.-]+$ ]] || { echo 'Invalid active Drive trace ID' >&2; return 1; }
  DRIVE_TRACE_RUN_ID="$run_id"
  drive_trace_event trace_stop_requested
  pid_file="/interactive_logs/$run_id-drive-trace.pid"
  pid="$(docker exec "$AW_CONTAINER" cat "$pid_file" 2>/dev/null || true)"
  if [[ "$pid" =~ ^[0-9]+$ ]]; then
    process="$(docker exec "$AW_CONTAINER" ps -p "$pid" -o args= 2>/dev/null || true)"
    if [[ "$process" == *"interactive_drive_trace.py --output /interactive_logs/$run_id-drive-trace.jsonl"* ]]; then
      docker exec "$AW_CONTAINER" kill -INT "$pid" >/dev/null 2>&1 || true
      for attempt in {1..50}; do
        process="$(docker exec "$AW_CONTAINER" ps -p "$pid" -o args= 2>/dev/null || true)"
        [[ "$process" == *"interactive_drive_trace.py --output /interactive_logs/$run_id-drive-trace.jsonl"* ]] || break
        sleep 0.1
      done
      process="$(docker exec "$AW_CONTAINER" ps -p "$pid" -o args= 2>/dev/null || true)"
      if [[ "$process" == *"interactive_drive_trace.py --output /interactive_logs/$run_id-drive-trace.jsonl"* ]]; then
        echo "WARN: Drive trace did not stop cleanly; PID evidence retained for $run_id" >&2
        DRIVE_TRACE_RUN_ID=""
        return 1
      fi
    elif [[ -n "$process" ]]; then
      echo "WARN: trace PID $pid no longer identifies $run_id; refusing to signal it" >&2
      DRIVE_TRACE_RUN_ID=""
      return 1
    fi
  fi
  if ! docker exec "$AW_CONTAINER" grep -Fq '"kind":"trace_stopped"' \
      "/interactive_logs/$run_id-drive-trace.jsonl" 2>/dev/null; then
    echo "WARN: Drive trace stop record missing for $run_id; PID evidence retained" >&2
    DRIVE_TRACE_RUN_ID=""
    return 1
  fi
  docker exec "$AW_CONTAINER" rm -f "$pid_file" >/dev/null 2>&1 || true
  if [[ -s "$active_file" ]] && [[ "$(jq -r '.run_id // empty' "$active_file" 2>/dev/null || true)" == "$run_id" ]]; then
    rm -f -- "$active_file"
  fi
  DRIVE_TRACE_RUN_ID=""
}

handle_drive_trace_signal() {
  local signal_name="$1" exit_code=143
  [[ "$signal_name" == INT ]] && exit_code=130
  drive_trace_event runner_signal "$signal_name"
  if [[ "${DRIVE_ACTION_ACTIVE:-0}" == 1 ]] && container_running "$AW_CONTAINER"; then
    ros_exec 'python3 /project/scripts/run/mode_command.py stop' \
      >>"$LOG_DIR/trace-signal-stop.log" 2>&1 || true
  fi
  stop_drive_trace || true
  trap - "$signal_name"
  exit "$exit_code"
}
