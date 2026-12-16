#!/usr/bin/env python3
"""Render Town03 road geometry with CARLA parking lanes highlighted."""

import argparse
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("osm", type=Path)
    parser.add_argument("parking", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    root = ET.parse(args.osm).getroot()
    nodes = {}
    for node in root.findall("node"):
        tags = {tag.get("k"): tag.get("v") for tag in node.findall("tag")}
        if "local_x" in tags and "local_y" in tags:
            nodes[node.get("id")] = (float(tags["local_x"]), float(tags["local_y"]))
    ways = {way.get("id"): [nodes[nd.get("ref")] for nd in way.findall("nd")
                             if nd.get("ref") in nodes]
            for way in root.findall("way")}
    road_lines = []
    for relation in root.findall("relation"):
        tags = {tag.get("k"): tag.get("v") for tag in relation.findall("tag")}
        if tags.get("type") != "lanelet" or tags.get("subtype") != "road":
            continue
        members = {member.get("role"): member.get("ref")
                   for member in relation.findall("member") if member.get("type") == "way"}
        left, right = ways.get(members.get("left"), []), ways.get(members.get("right"), [])
        if len(left) == len(right) and len(left) >= 2:
            road_lines.append([((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
                               for a, b in zip(left, right)])

    parking = json.loads(args.parking.read_text())
    parking_lines = [[(p["x"], p["y"]) for p in lane["samples"]]
                     for lane in parking["lanes"]]
    all_points = [point for line in road_lines + parking_lines for point in line]
    min_x, max_x = min(p[0] for p in all_points), max(p[0] for p in all_points)
    min_y, max_y = min(p[1] for p in all_points), max(p[1] for p in all_points)
    width, height, margin = 1400, 1400, 70
    scale = min((width - 2 * margin) / (max_x - min_x),
                (height - 2 * margin) / (max_y - min_y))

    def pixel(point):
        return (margin + (point[0] - min_x) * scale,
                height - margin - (point[1] - min_y) * scale)

    image = Image.new("RGB", (width, height), "#f7f7f4")
    draw = ImageDraw.Draw(image)
    for line in road_lines:
        draw.line([pixel(p) for p in line], fill="#b9bec4", width=4)
    for lane, line in zip(parking["lanes"], parking_lines):
        points = [pixel(p) for p in line]
        draw.line(points, fill="#e53935", width=9)
        if len(points) >= 2:
            index = len(points) // 2
            a, b = points[max(0, index - 1)], points[min(len(points) - 1, index + 1)]
            angle = math.atan2(b[1] - a[1], b[0] - a[0])
            tip = points[index]
            size = 13
            wing1 = (tip[0] - size * math.cos(angle - 0.55),
                     tip[1] - size * math.sin(angle - 0.55))
            wing2 = (tip[0] - size * math.cos(angle + 0.55),
                     tip[1] - size * math.sin(angle + 0.55))
            draw.polygon([tip, wing1, wing2], fill="#7f0000")

    font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 18)
    small = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 16)
    # One label per road ID, positioned at the longest exported parking section.
    longest = {}
    for lane, line in zip(parking["lanes"], parking_lines):
        road_id = lane["road_id"]
        if road_id not in longest or len(line) > len(longest[road_id]):
            longest[road_id] = line
    for road_id, line in longest.items():
        x, y = pixel(line[len(line) // 2])
        text = str(road_id)
        box = draw.textbbox((x, y), text, font=small, anchor="mm")
        draw.rounded_rectangle((box[0] - 3, box[1] - 2, box[2] + 3, box[3] + 2),
                               radius=3, fill="#ffffff", outline="#e53935")
        draw.text((x, y), text, fill="#7f0000", font=small, anchor="mm")

    draw.rounded_rectangle((25, 20, 530, 105), radius=10, fill="#ffffff", outline="#c5c5c5")
    draw.text((45, 34), "Town03 Ego pull-over parking map", fill="#202124", font=font)
    draw.line((45, 78, 105, 78), fill="#e53935", width=9)
    draw.text((120, 78), "Parking allowed (arrow = travel direction)",
              fill="#303134", font=small, anchor="lm")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    image.save(args.output)
    print(json.dumps({"output": str(args.output), "parking_lane_sections": len(parking_lines),
                      "parking_road_ids": sorted(longest)}))


if __name__ == "__main__":
    main()
