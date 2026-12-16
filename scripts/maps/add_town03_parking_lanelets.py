#!/usr/bin/env python3
"""Add CARLA parking lanes to Town03 as Autoware road-shoulder lanelets."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def tags(element):
    return {tag.get("k"): tag.get("v") for tag in element.findall("tag")}


def add_tag(element, key, value):
    ET.SubElement(element, "tag", k=key, v=str(value))


def point_segment_distance(point, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    if dx == 0.0 and dy == 0.0:
        return math.dist(point, start)
    ratio = max(0.0, min(1.0, ((point[0] - start[0]) * dx +
                                (point[1] - start[1]) * dy) / (dx * dx + dy * dy)))
    return math.hypot(point[0] - start[0] - ratio * dx,
                      point[1] - start[1] - ratio * dy)


def line_distance(point, line):
    return min(point_segment_distance(point, start, end)
               for start, end in zip(line, line[1:]))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("geometry", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--manifest", type=Path)
    args = parser.parse_args()
    tree = ET.parse(args.source)
    root = tree.getroot()
    geometry = json.loads(args.geometry.read_text())
    if not geometry["map"].endswith("/Town03_Opt"):
        raise RuntimeError("parking geometry is not Town03_Opt")

    nodes = root.findall("node")
    # The supplied Local projector map has an extremely stable affine mapping
    # between local_x/local_y and OSM lon/lat. Use the full-map end points to
    # preserve the same encoding while retaining explicit local coordinates.
    records = []
    for node in nodes:
        attrs = tags(node)
        if "local_x" in attrs and "local_y" in attrs:
            records.append((float(attrs["local_x"]), float(attrs["local_y"]),
                            float(node.get("lon")), float(node.get("lat"))))
    if not records:
        raise RuntimeError("source map has no local coordinates")
    node_xy = {node.get("id"): (float(tags(node)["local_x"]), float(tags(node)["local_y"]))
               for node in nodes if "local_x" in tags(node) and "local_y" in tags(node)}
    way_elements = {way.get("id"): way for way in root.findall("way")}
    road_boundary_ids = set()
    for relation in root.findall("relation"):
        attrs = tags(relation)
        if attrs.get("type") == "lanelet" and attrs.get("subtype") == "road":
            road_boundary_ids.update(member.get("ref") for member in relation.findall("member")
                                     if member.get("type") == "way" and
                                     member.get("role") in ("left", "right"))
    road_boundaries = {
        way_id: [node_xy[nd.get("ref")] for nd in way_elements[way_id].findall("nd")
                 if nd.get("ref") in node_xy]
        for way_id in road_boundary_ids if way_id in way_elements
    }
    # With origin (0,0), longitude depends on x and latitude on y. Least-squares
    # slopes through the origin avoid adding a dependency on a GIS package.
    lon_scale = sum(x * lon for x, _, lon, _ in records) / sum(x * x for x, *_ in records)
    lat_scale = sum(y * lat for _, y, _, lat in records) / sum(y * y for _, y, _, lat in records)
    used = [int(item.get("id")) for kind in ("node", "way", "relation")
            for item in root.findall(kind)]
    next_id = max(used) + 1
    inserted = []
    endpoint_nodes = {}

    def new_id():
        nonlocal next_id
        value = str(next_id)
        next_id += 1
        return value

    for lane in geometry["lanes"]:
        samples = lane["samples"]
        if len(samples) < 2:
            continue
        left_refs, right_refs = [], []
        left_coordinates = []
        for sample_index, sample in enumerate(samples):
            # yaw is the ROS direction of travel. The left normal is (-sin, cos).
            nx, ny = -math.sin(sample["yaw"]), math.cos(sample["yaw"])
            half = sample["width"] / 2.0
            for side_name, refs, sign in (("left", left_refs, 1.0), ("right", right_refs, -1.0)):
                x, y = sample["x"] + sign * half * nx, sample["y"] + sign * half * ny
                if side_name == "left":
                    left_coordinates.append((x, y))
                # OpenDRIVE section queries are moved 1 mm off the boundary.
                # Reuse a coincident end node from the adjacent section so the
                # Lanelet2 routing graph sees one continuous shoulder.
                endpoint_key = (lane["road_id"], lane["lane_id"], side_name,
                                round(x, 1), round(y, 1))
                if sample_index in (0, len(samples) - 1) and endpoint_key in endpoint_nodes:
                    previous_ref, previous_x, previous_y = endpoint_nodes[endpoint_key]
                    if math.hypot(x - previous_x, y - previous_y) <= 0.05:
                        refs.append(previous_ref)
                        continue
                node = ET.Element("node", id=new_id(), visible="true", version="1",
                                  lat=f"{y * lat_scale:.11f}", lon=f"{x * lon_scale:.11f}")
                add_tag(node, "ele", f'{sample["z"]:.6f}')
                add_tag(node, "local_x", f"{x:.6f}")
                add_tag(node, "local_y", f"{y:.6f}")
                root.append(node)
                refs.append(node.get("id"))
                if sample_index in (0, len(samples) - 1):
                    endpoint_nodes[endpoint_key] = (node.get("id"), x, y)
        # CARLA parking lanes are outside the right-most driving lane. Their
        # left edge is therefore the driving lane's outer boundary. Reusing
        # the exact Lanelet2 way ID is essential: geometric coincidence alone
        # does not create lateral routing adjacency for Goal Planner.
        shared_left = None
        candidates = []
        for way_id, line in road_boundaries.items():
            if len(line) < 2:
                continue
            distances = [line_distance(point, line) for point in left_coordinates]
            if max(distances) <= 0.15:
                same = math.dist(left_coordinates[0], line[0]) + math.dist(left_coordinates[-1], line[-1])
                reverse = math.dist(left_coordinates[0], line[-1]) + math.dist(left_coordinates[-1], line[0])
                if same < reverse:
                    candidates.append((sum(distances) / len(distances), max(distances), way_id))
        if candidates:
            shared_left = min(candidates)[2]

        way_ids = []
        for side_name, refs, subtype in (("left", left_refs, "solid"),
                                         ("right", right_refs, "solid")):
            if side_name == "left" and shared_left is not None:
                way_ids.append(shared_left)
                continue
            way = ET.Element("way", id=new_id(), visible="true", version="1")
            for ref in refs:
                ET.SubElement(way, "nd", ref=ref)
            add_tag(way, "type", "line_thin")
            add_tag(way, "subtype", subtype)
            root.append(way)
            way_ids.append(way.get("id"))
        relation = ET.Element("relation", id=new_id(), visible="true", version="1")
        ET.SubElement(relation, "member", type="way", ref=way_ids[0], role="left")
        ET.SubElement(relation, "member", type="way", ref=way_ids[1], role="right")
        add_tag(relation, "type", "lanelet")
        add_tag(relation, "subtype", "road_shoulder")
        add_tag(relation, "location", "urban")
        add_tag(relation, "one_way", "yes")
        add_tag(relation, "participant:vehicle", "yes")
        add_tag(relation, "speed_limit", "10 km/h")
        add_tag(relation, "carla_road_id", lane["road_id"])
        add_tag(relation, "carla_section_index", lane["section_index"])
        add_tag(relation, "carla_lane_id", lane["lane_id"])
        add_tag(relation, "adjacent_road_boundary", shared_left or "none")
        root.append(relation)
        inserted.append(int(relation.get("id")))

    ET.indent(tree, space="  ")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    tree.write(args.output, encoding="utf-8", xml_declaration=True)
    output_hash = hashlib.sha256(args.output.read_bytes()).hexdigest()
    if args.manifest and args.manifest.exists():
        manifest = json.loads(args.manifest.read_text())
        manifest["parking_lane_source_sha256"] = manifest["output_sha256"]
        manifest["output_sha256"] = output_hash
        manifest["road_shoulder_lanelets"] = inserted
        args.output.with_suffix(".manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    report = {"source": str(args.source), "geometry": str(args.geometry),
              "output": str(args.output), "output_sha256": output_hash,
              "road_shoulder_lanelets": inserted}
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
