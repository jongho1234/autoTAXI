#!/usr/bin/env python3
"""Generate session-local launch and diagnostic variants from the installed Autoware."""

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import yaml


def required(root, query):
    matches = root.findall(query)
    if len(matches) != 1:
        raise RuntimeError(f"Expected one installed launch element matching {query}: {len(matches)}")
    return matches[0]


def select_ground_truth_tracker(stack, launch, out):
    component_include = required(
        stack, ".//include[@file='$(find-pkg-share autoware_launch)/launch/components/tier4_perception_component.launch.xml']")
    component = ET.parse(launch / "components/tier4_perception_component.launch.xml")
    perception_include = required(
        component, ".//include[@file='$(find-pkg-share tier4_perception_launch)/launch/perception.launch.xml']")
    perception_dir = Path(get_package_share_directory("tier4_perception_launch")) / "launch"
    perception = ET.parse(perception_dir / "perception.launch.xml")
    tracking_include = required(
        perception, ".//include[@file='$(find-pkg-share tier4_perception_launch)/launch/object_recognition/tracking/tracking.launch.xml']")
    required(tracking_include, "./arg[@name='use_multi_channel_tracker_merger']").set("value", "true")
    required(tracking_include, "./arg[@name='use_radar_tracking_fusion']").set("value", "false")
    tracking = ET.parse(perception_dir / "object_recognition/tracking/tracking.launch.xml")
    tracker = required(
        tracking,
        ".//group[@if='$(var use_multi_channel_tracker_merger)']"
        "/include[@file='$(find-pkg-share autoware_multi_object_tracker)/launch/multi_object_tracker.launch.xml']",
    )
    required(tracker, "./arg[@name='input/detection01/objects']").set(
        "value", "/perception/object_recognition/detection/carla_ground_truth/objects")
    for slot in range(2, 13):
        name = f"input/detection{slot:02}/channel"
        channel = tracker.find(f"./arg[@name='{name}']")
        if channel is None:
            channel = ET.SubElement(tracker, "arg", name=name)
        channel.set("value", "none")

    for include, tree, filename in (
        (tracking_include, tracking, "tracking.launch.xml"),
        (perception_include, perception, "perception.launch.xml"),
        (component_include, component, "tier4_perception_component.launch.xml"),
    ):
        path = out / filename
        tree.write(path, encoding="unicode")
        include.set("file", str(path))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    parser.add_argument("--vehicle-objects", action="store_true")
    parser.add_argument("--obstacle-points-topic")
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    share = Path(get_package_share_directory("autoware_launch"))
    launch = share / "launch"
    diagnostics = share / "config/system/diagnostics"
    graph = yaml.safe_load((diagnostics / "autoware-carla.yaml").read_text())
    for entry in graph["files"]:
        entry["path"] = entry["path"].replace("$(dirname)", str(diagnostics))
    units = graph["units"]
    scan = [u for u in units if u["path"] == "/autoware/localization/scan_matching_status"]
    if len(scan) != 1 or scan[0]["node"] != "ndt_scan_matcher":
        raise RuntimeError("Installed CARLA localization diagnostic graph does not match")
    stream = "/autoware/localization/carla_ground_truth_pose_stream"
    scan[0].update(path=stream, node="carla_ground_truth_localization", name="pose_stream", timeout=1.0)
    localization, = [u for u in units if u["path"] == "/autoware/localization"]
    links = [item for group in localization["list"] for item in group.get("list", [])
             if item.get("link") == "/autoware/localization/scan_matching_status"]
    link, = links
    link["link"] = stream
    graph_path = out / "diagnostics.yaml"
    graph_path.write_text(yaml.safe_dump(graph, sort_keys=False))

    stack = ET.parse(launch / "autoware.launch.xml")
    component = required(stack, ".//include[@file='$(find-pkg-share autoware_launch)/launch/components/tier4_localization_component.launch.xml']")
    ET.SubElement(component, "arg", name="pose_source", value="carla_ground_truth")
    if args.vehicle_objects:
        select_ground_truth_tracker(stack, launch, out)
    if args.obstacle_points_topic:
        planning = required(stack, ".//include[@file='$(find-pkg-share autoware_launch)/launch/components/tier4_planning_component.launch.xml']")
        ET.SubElement(
            planning, "arg", name="planning_input_pointcloud_topic_name",
            value=args.obstacle_points_topic)
    stack_path = out / "autoware.launch.xml"
    stack.write(stack_path, encoding="unicode")

    e2e = ET.parse(launch / "e2e_simulator.launch.xml")
    include = required(e2e, ".//include[@file='$(find-pkg-share autoware_launch)/launch/autoware.launch.xml']")
    include.set("file", str(stack_path))
    required(include, "./arg[@name='diagnostic_graph_aggregator_graph_path']").set("value", str(graph_path))
    e2e.write(out / "e2e_simulator.launch.xml", encoding="unicode")


if __name__ == "__main__":
    main()
