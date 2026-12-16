#!/usr/bin/env python3
"""Repair CARLA-verified Town03 Lanelet2 joins without editing the source OSM.

Most joins are exact duplicates. The roundabout entry has a separately checked
1.8 cm export mismatch on a CARLA-permitted lane change boundary.
"""

import argparse
from collections import defaultdict
import hashlib
import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

# 1000/1028 were sampled at 11 points each. 11181 was separately sampled on
# both adjacent lanes: CARLA permits the lane change, with Broken markings on
# the drivable portions (the middle junction connector reports NONE).
# 2356 and 12133 are the Town03 roundabout entry lane-2/3 marking: CARLA
# reports Broken above y=45 and lane-change permission through road 1691.
# Other boundaries remain unannotated.
CARLA_VERIFIED_BROKEN_BOUNDARIES = {"1000", "1028", "11181", "2384", "2356", "12133"}

# Road 1275 branches from road 29 lane 3. The outer lane of road 2 also
# continues from lanelet 7691 into the curve at lanelet 1535. At both joins,
# the entrance vertex duplicates an exactly coincident exit vertex; Lanelet2
# requires the same node ID to recognize the longitudinal connection.
CARLA_VERIFIED_SHARED_NODES = {"2396": "2388", "1418": "1296", "2368": "2360"}

# The two sides of the same road-1691 lane marking differ by 1.8 cm in the
# exported OSM. CARLA permits the lane-2/3 change throughout this connector.
CARLA_VERIFIED_NEAR_NODES = {"2350": "2340"}
CARLA_VERIFIED_NEAR_BOUNDARIES = {"12165": "12133"}


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    source, output = args.source.resolve(), args.output
    if source == output.resolve():
        raise RuntimeError("source and output must be different paths")

    root = ET.parse(source).getroot()
    node_coords = {}
    for node in root.findall("node"):
        tags = {tag.get("k"): tag.get("v") for tag in node.findall("tag")}
        if "local_x" in tags and "local_y" in tags:
            node_coords[node.get("id")] = (tags["local_x"], tags["local_y"], tags.get("ele", "0"))

    for duplicate, canonical in CARLA_VERIFIED_SHARED_NODES.items():
        if node_coords[duplicate] != node_coords[canonical]:
            raise RuntimeError(f"Town03 entrance nodes {duplicate}/{canonical} no longer coincide")
        for way in root.findall("way"):
            for nd in way.findall("nd"):
                if nd.get("ref") == duplicate:
                    nd.set("ref", canonical)

    for duplicate, canonical in CARLA_VERIFIED_NEAR_NODES.items():
        dx = float(node_coords[duplicate][0]) - float(node_coords[canonical][0])
        dy = float(node_coords[duplicate][1]) - float(node_coords[canonical][1])
        if (dx * dx + dy * dy) ** 0.5 > 0.03:
            raise RuntimeError(f"Town03 lane boundary nodes {duplicate}/{canonical} moved apart")
        for way in root.findall("way"):
            for nd in way.findall("nd"):
                if nd.get("ref") == duplicate:
                    nd.set("ref", canonical)

    for duplicate, canonical in CARLA_VERIFIED_NEAR_BOUNDARIES.items():
        pair = {way.get("id"): way for way in root.findall("way")
                if way.get("id") in (duplicate, canonical)}
        left = [node_coords[nd.get("ref")] for nd in pair[duplicate].findall("nd")]
        right = [node_coords[nd.get("ref")] for nd in pair[canonical].findall("nd")]
        if len(left) != len(right) or any(
            ((float(a[0]) - float(b[0])) ** 2 + (float(a[1]) - float(b[1])) ** 2) ** 0.5 > 0.03
            for a, b in zip(left, right)
        ):
            raise RuntimeError(f"Town03 lane boundaries {duplicate}/{canonical} moved apart")
        for member in root.iter("member"):
            if member.get("type") == "way" and member.get("ref") == duplicate:
                member.set("ref", canonical)
        for way in root.findall("way"):
            if way.get("id") == duplicate:
                root.remove(way)
                break

    boundary_groups = defaultdict(list)
    for way in root.findall("way"):
        refs = [node.get("ref") for node in way.findall("nd")]
        if len(refs) < 2 or any(ref not in node_coords for ref in refs):
            continue
        geometry = tuple(node_coords[ref] for ref in refs)
        tags = tuple(sorted((tag.get("k"), tag.get("v")) for tag in way.findall("tag")))
        boundary_groups[(geometry, tags)].append(way)

    replacements = {}
    for ways in boundary_groups.values():
        if len(ways) < 2:
            continue
        canonical = min(ways, key=lambda way: int(way.get("id")))
        for duplicate in ways:
            if duplicate is not canonical:
                replacements[duplicate.get("id")] = canonical.get("id")
                root.remove(duplicate)

    for member in root.iter("member"):
        if member.get("type") == "way" and member.get("ref") in replacements:
            member.set("ref", replacements[member.get("ref")])

    for way in root.findall("way"):
        if way.get("id") in CARLA_VERIFIED_BROKEN_BOUNDARIES:
            ET.SubElement(way, "tag", k="type", v="line_thin")
            ET.SubElement(way, "tag", k="subtype", v="dashed")

    ET.indent(root, space="  ")
    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = output.with_name(output.name + f".tmp.{os.getpid()}")
    ET.ElementTree(root).write(temporary, encoding="UTF-8", xml_declaration=True)
    with temporary.open("ab") as stream:
        stream.write(b"\n")
    if output.exists() and not output.samefile(source):
        if sha256(output) != sha256(temporary):
            temporary.unlink()
            raise RuntimeError(f"{output} has different existing content; left unchanged")
        temporary.unlink()
    else:
        os.replace(temporary, output)
    print(json.dumps({"source": str(source), "output": str(output),
                      "shared_boundaries": len(replacements), "source_sha256": sha256(source),
                      "output_sha256": sha256(output)}, sort_keys=True))


if __name__ == "__main__":
    main()
