#!/usr/bin/env python3
"""Export CARLA parking and sufficiently wide shoulder geometry.

Run this in the Autoware container while the matching CARLA world is loaded.
CARLA coordinates are converted to the ROS map convention (x, -y).
"""

import argparse
import json
import math
import xml.etree.ElementTree as ET

import carla


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    parser.add_argument("--map-suffix", default="/Town03_Opt")
    parser.add_argument("--step", type=float, default=1.0)
    args = parser.parse_args()

    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(10.0)
    world = client.get_world()
    world.wait_for_tick(5.0)
    cmap = world.get_map()
    if not cmap.name.endswith(args.map_suffix):
        raise RuntimeError(f"expected {args.map_suffix}, got {cmap.name}")
    root = ET.fromstring(cmap.to_opendrive())
    lanes = []
    for road in root.findall("road"):
        road_id = int(road.get("id"))
        sections = road.findall("./lanes/laneSection")
        road_length = float(road.get("length"))
        for section_index, section in enumerate(sections):
            start = float(section.get("s"))
            end = (float(sections[section_index + 1].get("s"))
                   if section_index + 1 < len(sections) else road_length)
            for side in ("left", "right"):
                for lane in section.findall(f"./{side}/lane"):
                    lane_type = lane.get("type")
                    if lane_type not in ("parking", "shoulder"):
                        continue
                    lane_id = int(lane.get("id"))
                    count = max(2, int(math.ceil((end - start) / args.step)) + 1)
                    samples = []
                    for index in range(count):
                        s = start + (end - start) * index / (count - 1)
                        # Endpoints at an OpenDRIVE section boundary can resolve to
                        # the neighbouring section, so move them one millimetre in.
                        query_s = min(end - 0.001, max(start + 0.001, s))
                        waypoint = cmap.get_waypoint_xodr(road_id, lane_id, query_s)
                        if waypoint is None:
                            continue
                        transform = waypoint.transform
                        yaw = -math.radians(transform.rotation.yaw)
                        samples.append({
                            "s": query_s,
                            "x": transform.location.x,
                            "y": -transform.location.y,
                            "z": transform.location.z,
                            "yaw": yaw,
                            "width": waypoint.lane_width,
                        })
                    if lane_id > 0:
                        samples.reverse()
                    if lane_type == "shoulder" and samples:
                        # Only an outer right-hand shoulder directly bordering
                        # a same-direction driving lane can be a pull-over.
                        middle = samples[len(samples) // 2]
                        candidate = cmap.get_waypoint_xodr(road_id, lane_id, middle["s"])
                        left = candidate.get_left_lane() if candidate else None
                        if (left is None or left.lane_type != carla.LaneType.Driving or
                                left.road_id != road_id or left.lane_id * lane_id <= 0 or
                                min(p["width"] for p in samples) < 2.4):
                            continue
                    if len(samples) >= 2 and max(p["width"] for p in samples) >= 2.0:
                        lanes.append({"road_id": road_id, "section_index": section_index,
                                      "lane_id": lane_id, "lane_type": lane_type,
                                      "samples": samples})
    payload = {"map": cmap.name, "coordinate_transform": "ROS=(CARLA.x,-CARLA.y,CARLA.z)",
               "step_m": args.step, "lane_types": ["parking", "shoulder"], "lanes": lanes}
    with open(args.output, "w", encoding="utf-8") as stream:
        json.dump(payload, stream, indent=2)
        stream.write("\n")
    print(json.dumps({"output": args.output, "parking_lane_sections": len(lanes)}))


if __name__ == "__main__":
    main()
