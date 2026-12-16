#!/usr/bin/env bash
# Start the scenario mailbox only in the managed Town03 V4 container.
set -euo pipefail
container=${1:?Autoware container required}
if docker exec "$container" pgrep -f '^python3 /project/scripts/run/interactive_scenarios.py$' >/dev/null; then
  exit 0
fi
docker exec -d "$container" bash -lc '
  source /opt/ros/jazzy/setup.bash
  source /opt/autoware/setup.bash
  exec python3 /project/scripts/run/interactive_scenarios.py >> /interactive_logs/scenario-runtime.log 2>&1
'
