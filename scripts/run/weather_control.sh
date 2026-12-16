#!/usr/bin/env bash
# Read or change CARLA weather through the currently running interactive stack.
set -Eeuo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
ACTION="${1:-}"
MODE="${2:-}"

usage() {
  echo "Usage: $0 {status|watch|rain|clear}" >&2
  exit 2
}

case "$ACTION" in
  status|watch|rain|clear) ;;
  *) usage ;;
esac

read -r -d '' PYTHON_CODE <<'PYTHON' || true
import sys
import time

import carla


def connect_world():
    """Connect to the already-running CARLA server without advancing it."""
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(5.0)
    return client.get_world()


def print_weather(world, title="Weather:"):
    """Read back and print the current CARLA weather values."""
    weather = world.get_weather()
    print(title)
    print(f"cloudiness    : {weather.cloudiness:.1f}")
    print(f"precipitation : {weather.precipitation:.1f}")
    print(f"deposits      : {weather.precipitation_deposits:.1f}")
    print(f"wetness       : {weather.wetness:.1f}")
    print(f"fog           : {weather.fog_density:.1f}")
    print(f"sun altitude  : {weather.sun_altitude_angle:.1f}")


def main():
    action = sys.argv[1]
    world = connect_world()

    if action == "status":
        print_weather(world)
        return

    if action == "rain":
        # Start from the current values so unrelated weather settings survive.
        weather = world.get_weather()
        weather.cloudiness = 80.0
        weather.precipitation = 60.0
        weather.precipitation_deposits = 60.0
        weather.wetness = 80.0
        world.set_weather(weather)
        print_weather(world, "Weather after rain:")
        return

    if action == "clear":
        world.set_weather(carla.WeatherParameters.ClearNoon)
        print_weather(world, "Weather after clear:")
        return

    if action == "watch":
        print("Watching CARLA weather every second; Ctrl-C to stop.", flush=True)
        try:
            while True:
                weather = world.get_weather()
                print(
                    f"cloud={weather.cloudiness:.1f} "
                    f"rain={weather.precipitation:.1f} "
                    f"wetness={weather.wetness:.1f} "
                    f"fog={weather.fog_density:.1f}",
                    flush=True,
                )
                time.sleep(1.0)
        except KeyboardInterrupt:
            print("Weather watch stopped; simulator state was not changed.", flush=True)
        return

    raise ValueError(f"Unsupported action: {action}")


if __name__ == "__main__":
    main()
PYTHON

if [[ "$MODE" == --local ]]; then
  exec python3 -c "$PYTHON_CODE" "$ACTION"
fi

command -v docker >/dev/null 2>&1 || {
  echo "ERROR: docker command is not available." >&2
  exit 1
}

mapfile -t RUNNING_CONTAINERS < <(
  docker ps --filter status=running --format '{{.Names}}' |
    awk '/^aw_interactive_persistent_/ { print }'
)

if (( ${#RUNNING_CONTAINERS[@]} == 0 )); then
  echo "ERROR: interactive Autoware container is not running." >&2
  echo "Run:" >&2
  echo "./scripts/run/interactive_demo.sh start" >&2
  exit 1
fi

if (( ${#RUNNING_CONTAINERS[@]} > 1 )); then
  echo "ERROR: multiple interactive Autoware containers are running:" >&2
  printf '  %s\n' "${RUNNING_CONTAINERS[@]}" >&2
  echo "Stop or resolve the extra session, then retry." >&2
  exit 1
fi

AW_CONTAINER="${RUNNING_CONTAINERS[0]}"

if [[ "$ACTION" == "watch" && -t 0 && -t 1 ]]; then
  docker exec -it "$AW_CONTAINER" python3 -c "$PYTHON_CODE" "$ACTION"
else
  docker exec "$AW_CONTAINER" python3 -c "$PYTHON_CODE" "$ACTION"
fi
