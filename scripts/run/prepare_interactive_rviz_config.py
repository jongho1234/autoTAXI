#!/usr/bin/env python3
"""Copy Autoware's RViz config and add the interactive session control panel."""

import argparse
import re
from pathlib import Path

PANEL_BLOCK = (
    "  - Class: rviz_interactive_control/InteractiveControlPanel\n"
    "    Name: Interactive Driving\n"
)

TAXI_STATUS_PANEL_BLOCK = (
    "  - Class: rviz_interactive_control/TaxiStatusPanel\n"
    "    Name: Taxi Status\n"
)

PEDESTRIAN_MARKER_DISPLAY = (
    "    - Class: rviz_default_plugins/MarkerArray\n"
    "      Enabled: true\n"
    "      Name: Experimental Pedestrian Candidates\n"
    "      Namespaces: {}\n"
    "      Topic:\n"
    "        Depth: 5\n"
    "        Durability Policy: Volatile\n"
    "        History Policy: Keep Last\n"
    "        Reliability Policy: Best Effort\n"
    "        Value: /experimental/perception/pedestrian/markers\n"
    "      Value: true\n"
)

SHOULDER_PREVIEW_MARKER_DISPLAY = (
    "    - Class: rviz_default_plugins/MarkerArray\n"
    "      Enabled: true\n"
    "      Name: Pull Over Shoulder Preview\n"
    "      Namespaces: {}\n"
    "      Topic:\n"
    "        Depth: 5\n"
    "        Durability Policy: Volatile\n"
    "        History Policy: Keep Last\n"
    "        Reliability Policy: Reliable\n"
    "        Value: /pull_over_manager/shoulder_preview\n"
    "      Value: true\n"
)

PASSENGER_MARKER_DISPLAY = (
    "    - Class: rviz_default_plugins/MarkerArray\n"
    "      Enabled: true\n"
    "      Name: Passenger Selections\n"
    "      Namespaces: {}\n"
    "      Topic:\n"
    "        Depth: 1\n"
    "        Durability Policy: Transient Local\n"
    "        History Policy: Keep Last\n"
    "        Reliability Policy: Reliable\n"
    "        Value: /interactive/passenger/markers\n"
    "      Value: true\n"
)

CAMERA_DEBUG_TOPIC = "/experimental/perception/camera/debug_image"
CAMERA_IMAGE_DISPLAY = "Name: RecognitionResultOnImage"
CAMERA_DOCK_NAME = "RecognitionResultOnImage"
CAMERA_DOCK_WIDTH = 520
PEDESTRIAN_TOOL = "- Class: rviz_plugins/PedestrianInitialPoseTool\n      Pose Topic: "
PEDESTRIAN_CARLA_TOPIC = "/interactive/pedestrian/placement"
VEHICLE_TOOL = "- Class: rviz_plugins/CarInitialPoseTool\n      Pose Topic: "
VEHICLE_CARLA_TOPIC = "/interactive/vehicle/placement"


def set_camera_image_topic(config):
    """Point Autoware's currently blank recognition image display to our debug feed."""
    display_name = config.find(CAMERA_IMAGE_DISPLAY)
    if display_name < 0:
        raise SystemExit(f"RViz image display not found: {CAMERA_IMAGE_DISPLAY}")
    topic_value = config.find("Value:", display_name)
    if topic_value < 0:
        raise SystemExit("Recognition image display has no Topic Value")
    line_end = config.find("\n", topic_value)
    value_line = config[topic_value:line_end]
    if "/experimental/perception/camera/debug_image" in value_line:
        return config
    return config[:topic_value] + f"Value: {CAMERA_DEBUG_TOPIC}" + config[line_end:]


def enlarge_camera_dock(config):
    """Widen the saved RViz Image dock without changing other dock geometry."""
    geometry_start = config.find("Window Geometry:")
    state_start = config.find("QMainWindow State:", geometry_start)
    if geometry_start < 0 or state_start < 0:
        raise SystemExit("RViz config has no saved QMainWindow dock layout")
    line_end = config.find("\n", state_start)
    state_line = config[state_start:line_end]
    encoded_name = CAMERA_DOCK_NAME.encode("utf-16-be").hex()
    name_index = state_line.find(encoded_name)
    if name_index < 0:
        raise SystemExit(f"RViz dock layout has no {CAMERA_DOCK_NAME} dock")

    # Qt stores this dock's saved x/y/width/height immediately after its name.
    # Match the existing RViz layout shape and only replace the width field.
    record_start = name_index + len(encoded_name)
    record = state_line[record_start:record_start + 34]
    match = re.fullmatch(r"(01[0-9a-f]{16})[0-9a-f]{8}(00ffffff)", record)
    if not match:
        raise SystemExit("Unrecognized RecognitionResultOnImage dock geometry")
    width_hex = f"{CAMERA_DOCK_WIDTH:08x}"
    replacement = match.group(1) + width_hex + match.group(2)
    absolute_record_start = state_start + record_start
    return (
        config[:absolute_record_start]
        + replacement
        + config[absolute_record_start + len(record):]
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    config = args.source.read_text(encoding="utf-8")
    config = remove_direct_mode_panels(config)
    marker = "Visualization Manager:\n"
    if marker not in config:
        raise SystemExit(f"RViz config has no {marker.strip()} section")
    config = set_camera_image_topic(config)
    config = enlarge_camera_dock(config)
    tool_start = config.find(PEDESTRIAN_TOOL)
    if tool_start < 0:
        raise SystemExit("RViz PedestrianInitialPoseTool is missing")
    topic_start = tool_start + len(PEDESTRIAN_TOOL)
    topic_end = config.find("\n", topic_start)
    config = config[:topic_start] + PEDESTRIAN_CARLA_TOPIC + config[topic_end:]
    vehicle_start = config.find(VEHICLE_TOOL)
    if vehicle_start < 0:
        raise SystemExit("RViz CarInitialPoseTool is missing")
    vehicle_topic_start = vehicle_start + len(VEHICLE_TOOL)
    vehicle_topic_end = config.find("\n", vehicle_topic_start)
    config = (
        config[:vehicle_topic_start]
        + VEHICLE_CARLA_TOPIC
        + config[vehicle_topic_end:]
    )
    if "rviz_interactive_control/InteractiveControlPanel" not in config:
        config = config.replace(marker, PANEL_BLOCK + marker, 1)
    if "rviz_interactive_control/TaxiStatusPanel" not in config:
        if PANEL_BLOCK in config:
            config = config.replace(PANEL_BLOCK, TAXI_STATUS_PANEL_BLOCK + PANEL_BLOCK, 1)
        else:
            config = config.replace(marker, TAXI_STATUS_PANEL_BLOCK + marker, 1)
    if "/experimental/perception/pedestrian/markers" not in config:
        manager_start = config.find(marker)
        displays_marker = "  Displays:\n"
        displays_start = config.find(displays_marker, manager_start)
        if manager_start < 0 or displays_start < 0:
            raise SystemExit("RViz config has no Visualization Manager Displays section")
        insert_at = displays_start + len(displays_marker)
        config = config[:insert_at] + PEDESTRIAN_MARKER_DISPLAY + config[insert_at:]
    if "/pull_over_manager/shoulder_preview" not in config:
        manager_start = config.find(marker)
        displays_start = config.find("  Displays:\n", manager_start)
        if manager_start < 0 or displays_start < 0:
            raise SystemExit("RViz config has no Visualization Manager Displays section")
        insert_at = displays_start + len("  Displays:\n")
        config = config[:insert_at] + SHOULDER_PREVIEW_MARKER_DISPLAY + config[insert_at:]
    if "/interactive/passenger/markers" not in config:
        displays_start = config.find("  Displays:\n", config.find(marker))
        if displays_start < 0:
            raise SystemExit("RViz config has no Displays section")
        insert_at = displays_start + len("  Displays:\n")
        config = config[:insert_at] + PASSENGER_MARKER_DISPLAY + config[insert_at:]
    args.output.write_text(config, encoding="utf-8")
    return 0


def remove_direct_mode_panels(config):
    """Keep Autoware status visible; mode-call isolation belongs to ROS remaps.

    Removing AutowareStatePanel here erased it on every session start, even
    after users added it manually. Both RViz launch paths already remap its
    operation-mode services away from Autoware. Keep the legacy control-mode
    panel excluded, but retain the state panel and its saved dock layout.
    """
    return re.sub(r'^  - Class: rviz_plugins/ControlModeDisplay\n'
                  r'(?:(?!^  - Class:|^Visualization Manager:).)*', '', config,
                  flags=re.MULTILINE|re.DOTALL)


if __name__ == "__main__":
    raise SystemExit(main())
