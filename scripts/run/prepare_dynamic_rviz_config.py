#!/usr/bin/env python3
"""Create a separate RViz view of actual Lanelet2 roads and Dijkstra costs."""

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


TOPICS = (
    ("Gray road / Orange / Red", "/experimental/dynamic_routing/graph", True),
    ("Green route / Blue / Purple",
     "/experimental/dynamic_routing/optimal_route", True),
    ("Yellow dashed alternative",
     "/experimental/dynamic_routing/alternative_route", True),
    ("Clear previous route text",
     "/experimental/dynamic_routing/cost_labels", True),
    ("All road costs (toggle)", "/experimental/dynamic_routing/edge_cost_labels", False),
    ("Lanelet details (toggle)", "/experimental/dynamic_routing/lanelet_graph", False),
    ("Lanelet route (toggle)", "/experimental/dynamic_routing/lanelet_route", False),
)


def map_bounds(path, route_ids=()):
    root = ET.parse(path).getroot()
    nodes = {}
    for node in root.findall("node"):
        tags = {tag.get("k"): tag.get("v") for tag in node.findall("tag")}
        if "local_x" in tags and "local_y" in tags:
            nodes[node.get("id")] = (float(tags["local_x"]), float(tags["local_y"]))
    if not nodes:
        raise ValueError(f"No local map coordinates in {path}")
    selected_ways = set()
    for relation in root.findall("relation"):
        if relation.get("id") in route_ids:
            selected_ways.update(member.get("ref") for member in relation.findall("member")
                                 if member.get("type") == "way")
    selected_nodes = set()
    for way in root.findall("way"):
        if way.get("id") in selected_ways:
            selected_nodes.update(nd.get("ref") for nd in way.findall("nd"))
    coordinates = [nodes[node_id] for node_id in selected_nodes if node_id in nodes]
    if not coordinates:
        coordinates = list(nodes.values())
    xs, ys = zip(*coordinates)
    return min(xs), max(xs), min(ys), max(ys)


def marker_display(name, topic, enabled):
    return {
        "Class": "rviz_default_plugins/MarkerArray", "Enabled": enabled, "Name": name,
        "Topic": {"Depth": 1, "Durability Policy": "Transient Local",
                  "History Policy": "Keep Last", "Reliability Policy": "Reliable",
                  "Value": topic},
        "Value": enabled,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--map-path", required=True, type=Path)
    parser.add_argument("--status-path", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()

    route_ids = set()
    if args.status_path and args.status_path.exists():
        try:
            status = json.loads(args.status_path.read_text(encoding="utf-8"))
            route_ids = {str(value) for value in status.get("route_lanelets", [])}
        except (OSError, ValueError):
            pass
    network_path = args.output.parent / "display_network.json"
    if network_path.exists():
        network = json.loads(network_path.read_text())
        xs, ys, _ = zip(*network["nodes"].values())
        min_x, max_x, min_y, max_y = min(xs), max(xs), min(ys), max(ys)
    else:
        min_x, max_x, min_y, max_y = map_bounds(args.map_path)
    min_y -= 60
    max_y += 55
    width, height = max_x - min_x, max_y - min_y
    scale = min(760 / max(width + 50, 1), 605 / max(height + 30, 1))
    config = {
        "Panels": [{"Class": "rviz_common/Displays", "Name": "Displays"}],
        "Visualization Manager": {
            "Class": "", "Displays": [marker_display(*item) for item in TOPICS] + [
                {"Class": "dynamic_routing_rviz/RoadHover", "Enabled": True,
                 "Name": "Route totals / Hover Road ID", "Value": True}],
            "Enabled": True,
            "Global Options": {"Background Color": "0; 0; 0", "Default Light": True,
                               "Fixed Frame": "map", "Frame Rate": 15},
            "Name": "root",
            "Tools": [{"Class": "rviz_default_plugins/Interact"},
                      {"Class": "rviz_default_plugins/MoveCamera"}],
            "Views": {"Current": {"Angle": 0,
                                  "Class": "rviz_default_plugins/TopDownOrtho",
                                  "Invert Z Axis": False,
                                  "Name": "Town03 Dijkstra costs",
                                  # RViz can restore a maximized window and scale
                                  # by its width; retain room for totals/legend.
                                  "Scale": round(scale * 0.75, 3),
                                  "Target Frame": "<Fixed Frame>",
                                  "X": round((min_x + max_x) / 2, 3),
                                  "Y": round((min_y + max_y) / 2, 3)},
                      "Saved": []},
        },
        "Window Geometry": {"Height": 720, "Width": 1100, "X": 320, "Y": 120},
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")


if __name__ == "__main__":
    main()
