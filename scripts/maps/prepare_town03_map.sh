#!/usr/bin/env bash
# Hard-link the original Town03 assets into Autoware's expected map directory.
# Docker only mounts the map directory, so absolute symlinks would break inside it.
set -Eeuo pipefail

source_root="${CARLA_AUTOWARE_CONTENTS:-$HOME/autoware_data/carla-autoware-contents}"
map_root="${AUTOWARE_MAP_ROOT:-$HOME/autoware_data/maps}"
project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
target="$map_root/Town03"
source_lanelet="$source_root/maps/vector_maps/lanelet2/Town03.osm"
source_cloud="$source_root/maps/point_cloud_maps/Town03.pcd"
source_projector="$project_root/config/maps/town03_map_projector_info.yaml"

for source_file in "$source_lanelet" "$source_cloud" "$source_projector"; do
  [[ -s "$source_file" ]] || { echo "ERROR: missing Town03 asset: $source_file" >&2; exit 1; }
done
mkdir -p "$target"
for entry in \
  "$source_cloud:$target/pointcloud_map.pcd" \
  "$source_projector:$target/map_projector_info.yaml"; do
  source_file="${entry%%:*}"
  destination="${entry#*:}"
  if [[ -e "$destination" || -L "$destination" ]]; then
    [[ "$(readlink -f "$destination")" == "$(readlink -f "$source_file")" || \
       "$destination" -ef "$source_file" ]] || {
      echo "ERROR: $destination already points to different data; left unchanged" >&2
      exit 1
    }
  fi
  ln -fT "$source_file" "$destination"
done
python3 "$project_root/scripts/maps/connect_town03_lanelets.py" \
  "$source_lanelet" "$target/lanelet2_map.osm"
echo "Town03 map ready: $target"
