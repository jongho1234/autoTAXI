#!/usr/bin/env bash
# Independent experiment; route API writes require explicit reroute enablement.
set -Eeuo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
CURRENT="$ROOT_DIR/logs/interactive-persistent-current"
ACTION="${1:-status}"

load_session() {
  [[ -f "$CURRENT/state.env" ]] || { echo "Start interactive_demo.sh first" >&2; exit 1; }
  # shellcheck disable=SC1090
  source "$CURRENT/state.env"
  [[ "$(docker inspect -f '{{.State.Running}}' "$INTERACTIVE_AW_CONTAINER" 2>/dev/null || true)" == true ]] || {
    echo "Interactive Autoware container is not running" >&2; exit 1;
  }
  DYNAMIC_DIR="$INTERACTIVE_LOG_DIR/dynamic-routing"
}

node_running() {
  docker exec "$INTERACTIVE_AW_CONTAINER" pgrep -f \
    '^python3 /project/src/dynamic_routing/dynamic_route_node.py' >/dev/null 2>&1
}

window_running() {
  docker exec "$INTERACTIVE_AW_CONTAINER" pgrep -f \
    '^rviz2 -d /interactive_logs/dynamic-routing/dynamic.rviz' >/dev/null 2>&1
}

segments_running() {
  docker exec "$INTERACTIVE_AW_CONTAINER" pgrep -f \
    '^/tmp/dynamic-routing-overlay/install/dynamic_routing_rviz/lib/dynamic_routing_rviz/route_segments' >/dev/null 2>&1
}

prepare_overlay() {
  local source_hash
  # Qt needs a Korean font for the route totals; keep it in the small overlay.
  if [[ -f /usr/share/fonts/truetype/nanum/NanumGothic.ttf ]]; then
    docker exec "$INTERACTIVE_AW_CONTAINER" mkdir -p /tmp/dynamic-routing-overlay
    # docker cp can fail when the running container has nested read-only
    # bind mounts, even when copying to /tmp. Stream into the writable overlay
    # through docker exec instead; the map mounts stay untouched.
    docker exec -i "$INTERACTIVE_AW_CONTAINER" sh -c \
      'umask 022; tee /tmp/dynamic-routing-overlay/NanumGothic.ttf >/dev/null' \
      < /usr/share/fonts/truetype/nanum/NanumGothic.ttf
  fi
  source_hash="$(python3 - "$ROOT_DIR/src/dynamic_routing/rviz_hover" <<'PY_HASH'
import hashlib, sys
from pathlib import Path
p=Path(sys.argv[1])
h=hashlib.sha256()
for f in sorted(p.iterdir()):
    if f.is_file():
        h.update(f.name.encode()); h.update(f.read_bytes())
print(h.hexdigest())
PY_HASH
)"
  if [[ "$(docker exec "$INTERACTIVE_AW_CONTAINER" cat /tmp/dynamic-routing-overlay/source.sha 2>/dev/null || true)" != "$source_hash" ]]; then
    echo "Building the small Dynamic Routing RViz/helper package"
    docker exec "$INTERACTIVE_AW_CONTAINER" bash -lc \
      'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; colcon --log-base /tmp/dynamic-routing-overlay/log build --base-paths /project/src/dynamic_routing/rviz_hover --build-base /tmp/dynamic-routing-overlay/build --install-base /tmp/dynamic-routing-overlay/install' \
      > "$DYNAMIC_DIR/hover-build.log" 2>&1 || { tail -50 "$DYNAMIC_DIR/hover-build.log" >&2; exit 1; }
    docker exec "$INTERACTIVE_AW_CONTAINER" bash -c 'printf "%s" "$1" > /tmp/dynamic-routing-overlay/source.sha' _ "$source_hash"
  fi
  if ! segments_running; then
    docker exec -d "$INTERACTIVE_AW_CONTAINER" bash -lc \
      'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; source /tmp/dynamic-routing-overlay/install/setup.bash; exec /tmp/dynamic-routing-overlay/install/dynamic_routing_rviz/lib/dynamic_routing_rviz/route_segments --ros-args -p use_sim_time:=true > /interactive_logs/dynamic-routing/segments.log 2>&1'
  fi
}

start_window() {
  if window_running; then return 0; fi
  docker exec "$INTERACTIVE_AW_CONTAINER" python3 \
    /project/scripts/run/prepare_dynamic_rviz_config.py \
    --map-path "$ACTIVE_MAP_PATH" \
    --status-path /interactive_logs/dynamic-routing/status.json \
    --output /interactive_logs/dynamic-routing/dynamic.rviz
  docker exec -d "$INTERACTIVE_AW_CONTAINER" bash -lc \
    'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; source /tmp/dynamic-routing-overlay/install/setup.bash; exec rviz2 -d /interactive_logs/dynamic-routing/dynamic.rviz --ros-args -r __node:=dynamic_routing_rviz -p use_sim_time:=true > /interactive_logs/dynamic-routing/rviz.log 2>&1'
  for _ in {1..20}; do
    if window_running; then return 0; fi
    sleep 1
  done
  tail -40 "$DYNAMIC_DIR/rviz.log" >&2 || true
  echo "Dynamic Routing RViz window did not start" >&2
  exit 1
}

case "$ACTION" in
  start)
    load_session
    [[ -f "$INTERACTIVE_LOG_DIR/START_READY" ]] || {
      echo "Interactive startup did not finish; check ./scripts/run/interactive_demo.sh status" >&2
      exit 1
    }
    [[ "$(docker inspect -f '{{.State.Running}}' "$INTERACTIVE_CARLA_CONTAINER" 2>/dev/null || true)" == true ]] || {
      echo "CARLA is stopped; check the interactive session's carla.log" >&2
      exit 1
    }
    [[ "${ENABLE_DYNAMIC_REROUTE:-0}" =~ ^[01]$ ]] || {
      echo "ENABLE_DYNAMIC_REROUTE must be 0 or 1" >&2
      exit 1
    }
    ACTIVE_MAP_PATH="$(docker exec "$INTERACTIVE_AW_CONTAINER" bash -lc \
      'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; ros2 param get /map/lanelet2_map_loader lanelet2_map_path' | sed -n 's/^String value is: //p')"
    [[ -n "$ACTIVE_MAP_PATH" && "$ACTIVE_MAP_PATH" == /* ]] || { echo "Cannot identify the active Autoware map" >&2; exit 1; }
    ACTIVE_MAP_HASH="$(docker exec "$INTERACTIVE_AW_CONTAINER" sha256sum "$ACTIVE_MAP_PATH" | cut -d' ' -f1)"
    [[ "$ACTIVE_MAP_HASH" =~ ^[0-9a-f]{64}$ ]] || { echo "Cannot hash active Autoware map" >&2; exit 1; }
    mkdir -p "$DYNAMIC_DIR"
    prepare_overlay
    if node_running && [[ "$(jq -r '.search_map_sha256 // empty' "$DYNAMIC_DIR/ready.json" 2>/dev/null || true)" != "$ACTIVE_MAP_HASH" ]]; then
      echo "Dynamic Routing is running with a different or unverified map; stop it before restarting" >&2
      exit 1
    fi
    if ! node_running; then
      rm -f "$DYNAMIC_DIR/ready.json"
      gt_flag=""
      if [[ "${DYNAMIC_ROUTING_GROUND_TRUTH:-0}" == 1 ]]; then
        gt_flag="--ground-truth"
        echo "EXPERIMENTAL GROUND-TRUTH MODE: reading CARLA actors passively"
      fi
      printf -v quoted_active_map '%q' "$ACTIVE_MAP_PATH"
      docker exec -d "$INTERACTIVE_AW_CONTAINER" bash -lc \
        "source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; export PYTHONPATH=/project/src:\${PYTHONPATH:-}; exec python3 /project/src/dynamic_routing/dynamic_route_node.py --map-path $quoted_active_map --log-dir /interactive_logs/dynamic-routing $gt_flag > /interactive_logs/dynamic-routing/node.log 2>&1"
      for _ in {1..30}; do
        node_running && [[ -f "$DYNAMIC_DIR/ready.json" ]] && break
        sleep 1
      done
      if ! node_running || [[ ! -f "$DYNAMIC_DIR/ready.json" ]]; then
        tail -50 "$DYNAMIC_DIR/node.log" >&2 || true
        echo "Dynamic routing node did not become ready" >&2
        exit 1
      fi
      [[ "$(jq -r '.search_map_sha256 // empty' "$DYNAMIC_DIR/ready.json")" == "$ACTIVE_MAP_HASH" ]] || {
        echo "Dynamic Routing loaded a different map" >&2; exit 1;
      }
    fi
    start_window
    if [[ -n "${ENABLE_DYNAMIC_REROUTE+x}" ]]; then
      python3 "$ROOT_DIR/src/dynamic_routing/control.py" "$DYNAMIC_DIR/overrides.json" reroute "$ENABLE_DYNAMIC_REROUTE"
    fi
    echo "Dynamic Routing Town03 map window STARTED; select Start and Goal in the original RViz"
    ;;
  status)
    load_session
    if node_running; then echo "Node: RUNNING"; else echo "Node: STOPPED"; fi
    if window_running; then echo "Window: RUNNING"; else echo "Window: STOPPED"; fi
    if [[ -f "$DYNAMIC_DIR/reroute_status.json" ]]; then cat "$DYNAMIC_DIR/reroute_status.json"; fi
    if [[ -f "$DYNAMIC_DIR/status.json" ]]; then
      cat "$DYNAMIC_DIR/status.json"
    else
      echo "No route calculation yet"
    fi
    ;;
  block|unblock|reset|traffic|obstacle|block-road|unblock-road|traffic-road|preview|live|reroute)
    load_session
    python3 "$ROOT_DIR/src/dynamic_routing/control.py" \
      "$DYNAMIC_DIR/overrides.json" "$ACTION" "${@:2}"
    ;;
  roads)
    load_session
    python3 - "$DYNAMIC_DIR" <<'PY_ROADS'
import json, sys
from pathlib import Path
path = Path(sys.argv[1])
network = json.loads((path / "display_network.json").read_text())
costs = json.loads((path / "display_costs.json").read_text())
status = json.loads((path / "status.json").read_text())
print("Cost unit: m-equivalent. Travel cost is conditional on entry/exit lane; Route includes actual transitions.")
for edge_id, edge in sorted(network["edges"].items(), key=lambda item: int(item[0])):
    print(f'E{edge_id} nodes={edge["nodes"]} lanelets={edge["lanelets"]}')
    for direction in costs[edge_id]["directions"]:
        print(f'  {direction["from"]}->{direction["to"]}: B={direction["base"]} T={direction["transition"]} C={direction["congestion"]} O={direction["obstacle"]} Total={direction["total"]}')
    for item in status.get("display_cost_contributions", []):
        if item["edge"] == int(edge_id):
            print(f'  Route: B={item["base"]:.3f} T={item["transition"]:.3f} C={item["congestion"]} O={item["obstacle"]} Total={item["total"]:.3f}')
PY_ROADS
    ;;
  verify-network|use-verified-map|restore-map)
    load_session
    [[ "$INTERACTIVE_MAP_NAME" == Town03 ]] || { echo "Town03 validation only" >&2; exit 1; }
    prepare_overlay
    if [[ "$ACTION" == verify-network ]]; then
      docker exec "$INTERACTIVE_AW_CONTAINER" bash -lc \
        'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; export PYTHONPATH=/project/src:${PYTHONPATH:-}; exec python3 -m dynamic_routing.network_validation --map-path /interactive_logs/dynamic-routing/Town03/lanelet2_map.osm --original-map /home/aw/autoware_map/Town03/lanelet2_map.osm --output-dir /interactive_logs/dynamic-routing/network-validation/latest --native'
    elif [[ "$ACTION" == use-verified-map ]]; then
      docker exec "$INTERACTIVE_AW_CONTAINER" bash -lc \
        'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; export PYTHONPATH=/project/src:${PYTHONPATH:-}; exec python3 -m dynamic_routing.native_map --map-path /interactive_logs/dynamic-routing/Town03/lanelet2_map.osm --speed-limit-kmh 60 --output-dir /interactive_logs/dynamic-routing/network-validation/latest-map-load'
      echo "Experimental map loaded in STOP. Select Goal again before driving."
    else
      docker exec "$INTERACTIVE_AW_CONTAINER" bash -lc \
        'source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; export PYTHONPATH=/project/src:${PYTHONPATH:-}; exec python3 -m dynamic_routing.native_map --restore --map-path /home/aw/autoware_map/Town03/lanelet2_map.osm --output-dir /interactive_logs/dynamic-routing/network-validation/latest-map-restore'
      echo "Original runtime map restored in STOP. Select Goal again before driving."
    fi
    ;;
  stop)
    load_session
    docker exec "$INTERACTIVE_AW_CONTAINER" pkill -INT -f \
      '^rviz2 -d /interactive_logs/dynamic-routing/dynamic.rviz' || true
    docker exec "$INTERACTIVE_AW_CONTAINER" pkill -INT -f \
      '^python3 /project/src/dynamic_routing/dynamic_route_node.py' || true
    docker exec "$INTERACTIVE_AW_CONTAINER" pkill -INT -f \
      '^/tmp/dynamic-routing-overlay/install/dynamic_routing_rviz/lib/dynamic_routing_rviz/route_segments' || true
    for _ in {1..20}; do
      if ! node_running && ! window_running && ! segments_running; then break; fi
      sleep 1
    done
    if node_running || window_running || segments_running; then
      echo "Dynamic Routing process did not stop; inspect node.log and rviz.log" >&2
      exit 1
    fi
    echo "Dynamic Routing window and node stopped; Autoware and CARLA remain running"
    ;;
  *)
    echo "Usage: $0 {start|status|roads|verify-network|use-verified-map|restore-map|block-road ROAD_ID|unblock-road ROAD_ID|traffic-road ROAD_ID VEHICLE_COUNT|reroute 0|1|preview START_LANE GOAL_LANE|live|block ID|unblock ID|traffic ID COUNT|obstacle ID partial|full|clear|reset|stop}" >&2
    exit 2
    ;;
esac
