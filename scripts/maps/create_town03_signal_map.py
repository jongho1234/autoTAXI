#!/usr/bin/env python3
"""Build a separate Town03 map from uniquely matched CARLA signal stop points."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from match_signal_lanelets import match


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def tags(element, **values):
    for key, value in values.items():
        ET.SubElement(element, "tag", k=key, v=str(value))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("inventory", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists() or args.source.resolve() == args.output.resolve():
        raise ValueError("Output must be a new map file")
    inventory = json.loads(args.inventory.read_text())
    if not inventory["map"].endswith("/Town03_Opt"):
        raise ValueError("CARLA inventory is not Town03_Opt")
    matches = match(args.source, inventory)
    root = ET.parse(args.source).getroot()
    existing = {int(element.get("id")) for element in root if element.get("id")}
    local, geographic = [], []
    for element in root.findall("node"):
        values = {tag.get("k"): tag.get("v") for tag in element.findall("tag")}
        local.append([float(values["local_x"]), float(values["local_y"]), 1.0])
        geographic.append([float(element.get("lat")), float(element.get("lon"))])
    local, geographic = np.asarray(local), np.asarray(geographic)
    fit = np.linalg.lstsq(local, geographic, rcond=None)[0]
    residual = float(np.max(np.abs(local @ fit - geographic)))
    if residual >= 1e-7:
        raise ValueError(f"Local-to-geographic fit is uncertain: {residual}")

    def node(x, y, z, identifier):
        lat, lon = np.array([x, y, 1.0]) @ fit
        item = ET.SubElement(root, "node", id=str(identifier), version="1",
                             lat=f"{lat:.12f}", lon=f"{lon:.12f}")
        tags(item, local_x=f"{x:.6f}", local_y=f"{y:.6f}", ele=f"{z:.6f}")
        return identifier

    def line(points, identifier, **attributes):
        item = ET.SubElement(root, "way", id=str(identifier), version="1")
        for point_id in points:
            ET.SubElement(item, "nd", ref=str(point_id))
        tags(item, **attributes)
        return identifier

    lanelets = {int(relation.get("id")): relation for relation in root.findall("relation")}
    records, excluded = [], []
    offset = 0
    for signal in inventory["signals"]:
        signal_matches = matches[offset:offset + len(signal["stop_waypoints"])]
        offset += len(signal_matches)
        lanes = [result["lanelet_candidates"][0] for result in signal_matches
                 if result["result"] == "UNIQUE_GEOMETRIC_MATCH"]
        if (len(lanes) != len(signal_matches) or len(set(lanes)) != len(lanes)
                or not signal["light_boxes"]):
            excluded.append(signal["opendrive_id"])
            continue
        for index, (stop, lane_id) in enumerate(zip(signal["stop_waypoints"], lanes)):
            base = 10_000_000 + int(signal["opendrive_id"]) * 100 + index * 10
            ids = {base + number for number in range(10)}
            if ids & existing:
                raise ValueError(f"Generated IDs collide with source map: {base}")
            existing.update(ids)
            position = stop["location"]
            yaw = -math.radians(stop["yaw"])
            normal_x, normal_y = -math.sin(yaw), math.cos(yaw)
            half_width = stop["width"] / 2
            left = node(position["x"] + normal_x * half_width,
                        -position["y"] + normal_y * half_width, position["z"], base)
            right = node(position["x"] - normal_x * half_width,
                         -position["y"] - normal_y * half_width, position["z"], base + 1)
            stop_id = line([left, right], base + 2, type="stop_line", subtype="solid")
            box = min(signal["light_boxes"], key=lambda item:
                      (item["location"]["x"] - position["x"]) ** 2 +
                      (item["location"]["y"] - position["y"]) ** 2)
            center, extent = box["location"], box["extent"]
            angle = math.radians(box["rotation"]["yaw"])
            dx, dy = math.cos(angle) * extent["x"], math.sin(angle) * extent["x"]
            first = node(center["x"] - dx, -center["y"] + dy,
                         center["z"] - extent["z"], base + 3)
            second = node(center["x"] + dx, -center["y"] - dy,
                          center["z"] - extent["z"], base + 4)
            light_id = line([first, second], base + 5, type="traffic_light",
                            subtype="red_yellow_green", height=f"{2 * extent['z']:.6f}")
            group_id = base + 9
            regulatory = ET.SubElement(root, "relation", id=str(group_id), version="1")
            ET.SubElement(regulatory, "member", type="way", ref=str(stop_id), role="ref_line")
            ET.SubElement(regulatory, "member", type="way", ref=str(light_id), role="refers")
            tags(regulatory, type="regulatory_element", subtype="traffic_light")
            ET.SubElement(lanelets[lane_id], "member", type="relation",
                          ref=str(group_id), role="regulatory_element")
            records.append(dict(opendrive_id=signal["opendrive_id"], lanelet_id=lane_id,
                                regulatory_element_id=group_id, stop_line_id=stop_id))
    root[:] = sorted(root, key=lambda item: {"node": 0, "way": 1, "relation": 2}[item.tag])
    ET.indent(root, space="  ")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(root).write(args.output, encoding="UTF-8", xml_declaration=True)
    manifest = dict(status="EXPERIMENTAL_GROUND_TRUTH_MODE", carla_map="Town03_Opt",
                    source_sha256=digest(args.source), output_sha256=digest(args.output),
                    inventory_world_id=inventory["world_id"], signals=records,
                    excluded_opendrive_ids=excluded, fit_residual_degrees=residual)
    args.output.with_suffix(".manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(json.dumps(dict(signals=len(records), actors=len(set(r["opendrive_id"] for r in records)),
                          excluded=excluded, output=str(args.output))))


if __name__ == "__main__":
    main()
