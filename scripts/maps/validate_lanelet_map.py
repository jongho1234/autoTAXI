"""Parse Lanelet2 OSM with Autoware's installed Python bindings."""
import argparse
import json
from pathlib import Path

import lanelet2
import autoware_lanelet2_extension_python.regulatory_elements  # noqa: F401  (roundabout element)
from lanelet2.io import Origin
from lanelet2.projection import LocalCartesianProjector


def validate(path: Path) -> dict:
    lane_map, errors = lanelet2.io.loadRobust(
        str(path), LocalCartesianProjector(Origin(0.0, 0.0))
    )
    traffic_lights = []
    for regulatory in lane_map.regulatoryElementLayer:
        if isinstance(regulatory, lanelet2.core.TrafficLight):
            traffic_lights.append({
                "id": int(regulatory.id),
                "roles": list(regulatory.roles),
                "parameters": {key: [int(item.id) for item in value]
                               for key, value in regulatory.parameters.items()},
            })
    return {
        "path": str(path),
        "lanelets": len(lane_map.laneletLayer),
        "linestrings": len(lane_map.lineStringLayer),
        "regulatory_elements": len(lane_map.regulatoryElementLayer),
        "traffic_light_regulatory_elements": traffic_lights,
        "parser_errors": [str(error) for error in errors],
        "result": "PASS" if not errors else "FAIL",
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("maps", nargs="+", type=Path)
    args = parser.parse_args()
    results = [validate(path) for path in args.maps]
    print(json.dumps(results, indent=2))
    raise SystemExit(0 if all(item["result"] == "PASS" for item in results) else 1)
