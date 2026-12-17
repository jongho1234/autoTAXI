#!/usr/bin/env bash
# Integration tests against a running session (scripts/run/interactive_persistent_demo_v4.sh).
# Usage: run_integration_tests.sh [--list] [CASE...]
set -euo pipefail
ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
if [[ "${1:-}" == --list ]]; then
  python3 - "$ROOT_DIR/tests/integration/cases.json" <<'PY'
import json, sys
for name, case in json.load(open(sys.argv[1])).items():
    if not name.startswith('_'):
        print(f"{name:28}{case['title']}")
PY
  exit 0
fi
CONTAINER="${AUTOWARE_CONTAINER:-$(docker ps --filter "name=aw_interactive_persistent" --filter status=running --format '{{.Names}}' | head -n 1)}"
[[ -n "$CONTAINER" ]] || { echo "No running Autoware container. Start the session first." >&2; exit 2; }
docker exec "$CONTAINER" test -f /interactive_logs/START_READY ||
  { echo "The session in $CONTAINER is not ready." >&2; exit 2; }
commit="$(git -C "$ROOT_DIR" rev-parse --short HEAD 2>/dev/null || echo unknown)"
stamp="$(date +%Y%m%d-%H%M%S)"
status=0
docker exec "$CONTAINER" bash -lc '
  source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash
  export PYTHONDONTWRITEBYTECODE=1
  exec python3 /project/tests/integration/run_cases.py "$@"' _ \
  --commit "$commit" --output "/interactive_logs/integration-$stamp.json" "$@" || status=$?
mkdir -p "$ROOT_DIR/results/integration"
docker exec "$CONTAINER" cat "/interactive_logs/integration-$stamp.json" \
  > "$ROOT_DIR/results/integration/$stamp.json"
echo "Result: results/integration/$stamp.json"
exit "$status"
