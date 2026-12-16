#!/usr/bin/env bash
# Companion to the existing baseline runtime. Does not launch another bridge.
set -Eeuo pipefail
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
action="${1:-}"
if [[ "$action" == "test" ]]; then
  cd "$ROOT_DIR"
  exec python3 -m unittest discover -s tests/odd -p 'test_*.py' -v
fi
case "$action" in
  check|monitor|enforce-stop) ;;
  *) echo "Usage: bash scripts/run/odd_monitor.sh {test|check|monitor|enforce-stop}"; exit 2 ;;
esac
state="$ROOT_DIR/logs/baseline-demo-current/state.env"
[[ -r "$state" ]] || { echo "Run baseline_demo.sh start first" >&2; exit 1; }
# Same locally-generated, shell-escaped state file used by baseline_demo.sh.
# shellcheck disable=SC1090
source "$state"
[[ "$(docker inspect -f '{{.State.Running}}' "$BASELINE_AW_CONTAINER")" == "true" ]] || { echo "Autoware runtime is stopped" >&2; exit 1; }
profile="${BASELINE_ROUTE_PROFILE:-short}"
[[ "$profile" == short || "$profile" == corner ]] || { echo "Unknown profile" >&2; exit 1; }
args=(--profile "$profile")
[[ "$action" != check ]] || args+=(--check)
[[ "$action" != enforce-stop ]] || args+=(--enforce-stop)
printf -v arguments '%q ' "${args[@]}"
log="$BASELINE_LOG_DIR/odd-$action-$(date +%Y%m%d-%H%M%S).jsonl"
echo "ODD $action / profile=$profile / logs=$log" >&2
# Foreground: use a second terminal for drive. Ctrl-C is NOT an E-stop.
docker exec -i "$BASELINE_AW_CONTAINER" bash -lc \
  "source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash; exec python3 -u /project/scripts/run/odd_monitor.py $arguments" \
  | tee "$log"
