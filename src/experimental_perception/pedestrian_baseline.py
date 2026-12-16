#!/usr/bin/env python3
"""EXPERIMENTAL BASELINE: classify Autoware LiDAR clusters by box geometry."""

import json
import math
import os
import time

import rclpy
import yaml
from autoware_perception_msgs.msg import DetectedObjects, ObjectClassification
from geometry_msgs.msg import Point, Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from visualization_msgs.msg import Marker, MarkerArray


def load_config(path):
    """Read the shared YAML and return only the pedestrian settings."""
    with open(path, encoding="utf-8") as config_file:
        return yaml.safe_load(config_file)["pedestrian"]


def inside(value, minimum, maximum):
    """Return whether a measured box dimension falls inside its configured range."""
    return minimum <= value <= maximum


def object_dimensions(detected_object):
    """Return width, length, and height, using polygon footprint when needed."""
    dimensions = detected_object.shape.dimensions
    x_size = float(dimensions.x)
    y_size = float(dimensions.y)
    if x_size <= 0.0 or y_size <= 0.0:
        points = detected_object.shape.footprint.points
        if len(points) < 3:
            return 0.0, 0.0, float(dimensions.z)
        x_values = [point.x for point in points]
        y_values = [point.y for point in points]
        x_size = max(x_values) - min(x_values)
        y_size = max(y_values) - min(y_values)
    return min(x_size, y_size), max(x_size, y_size), float(dimensions.z)


def is_pedestrian_candidate(detected_object, settings):
    """Apply configured geometry rules to one box or polygon cluster object."""
    # TODO: add raw cluster point count when the detector output carries it.
    width, length, height = object_dimensions(detected_object)
    return (
        inside(height, settings["min_height_m"], settings["max_height_m"])
        and inside(width, settings["min_width_m"], settings["max_width_m"])
        and inside(length, settings["min_length_m"], settings["max_length_m"])
        and detected_object.existence_probability >= settings["min_existence_probability"]
    )


class PedestrianBaseline(Node):
    """Turn existing Autoware LiDAR cluster boxes into easy-to-inspect candidates."""

    def __init__(self):
        super().__init__("experimental_pedestrian_baseline")
        self.declare_parameter("config_path", "/project/config/experimental_perception.yaml")
        config = load_config(self.get_parameter("config_path").value)
        self.settings = config
        self.latest_ego_pose = None
        self.output = self.create_publisher(DetectedObjects, config["output_topic"], 10)
        self.markers = self.create_publisher(MarkerArray, config["marker_topic"], 10)
        self.create_subscription(
            DetectedObjects, config["input_topic"], self.on_objects, qos_profile_sensor_data
        )
        self.create_subscription(
            Odometry, config["ego_pose_topic"], self.on_ego_pose, qos_profile_sensor_data
        )
        os.makedirs(os.path.dirname(config["log_file"]), exist_ok=True)
        self.log_file = open(config["log_file"], "a", encoding="utf-8")
        self.get_logger().info(
            f"Listening to {config['input_topic']}; output is isolated at {config['output_topic']}"
        )

    def on_ego_pose(self, message):
        """Cache localization pose for an approximate map-frame distance metric."""
        self.latest_ego_pose = message

    def distance_to_ego(self, message, obj):
        """Compute distance only when object and localization frames match."""
        ego = self.latest_ego_pose
        if ego is None or message.header.frame_id != ego.header.frame_id:
            return None
        position = obj.kinematics.pose_with_covariance.pose.position
        ego_position = ego.pose.pose.position
        return math.hypot(position.x - ego_position.x, position.y - ego_position.y)

    def on_objects(self, message):
        """Filter cluster boxes, publish pedestrian-compatible objects and RViz markers."""
        # TODO: replace box-only rules with semantic classification and tracking.
        cfg = self.settings
        candidates = DetectedObjects()
        candidates.header = message.header
        marker_array = MarkerArray()
        records = []
        now = self.get_clock().now().to_msg()
        for index, detected_object in enumerate(message.objects):
            width, length, height = object_dimensions(detected_object)
            if not is_pedestrian_candidate(detected_object, cfg):
                continue

            # This is a rule pass score, not a calibrated probability.
            rule_score = 1.0
            detected_object.classification = [
                ObjectClassification(label=ObjectClassification.PEDESTRIAN, probability=rule_score)
            ]
            candidates.objects.append(detected_object)
            position = detected_object.kinematics.pose_with_covariance.pose.position
            distance = self.distance_to_ego(message, detected_object)
            records.append({
                "cluster_index": index,
                "distance_m": distance,
                "height_m": height,
                "width_m": width,
                "length_m": length,
                "rule_score": rule_score,
            })
            marker_dimensions = Vector3(x=length, y=width, z=height)
            pose = detected_object.kinematics.pose_with_covariance.pose
            marker_array.markers.extend(self.make_markers(
                index, message.header.frame_id, position, marker_dimensions, now, pose.orientation
            ))

        self.output.publish(candidates)
        self.markers.publish(marker_array)
        stamp = message.header.stamp
        self.log_file.write(json.dumps({
            "sensor_stamp_sec": stamp.sec + stamp.nanosec * 1e-9,
            "receive_wall_time_sec": time.time(),
            "input_object_count": len(message.objects),
            "candidate_count": len(records),
            "candidates": records,
        }) + "\n")
        self.log_file.flush()

    def make_markers(self, marker_id, frame_id, position, dimensions, stamp, orientation):
        """Create a simple green box and readable label for the RViz display."""
        lifetime = float(self.settings["marker_lifetime_sec"])
        box = Marker()
        box.header.frame_id = frame_id
        box.header.stamp = stamp
        box.ns = "experimental_pedestrian_baseline"
        box.id = marker_id
        box.type = Marker.CUBE
        box.action = Marker.ADD
        box.pose.position = position
        box.pose.orientation = orientation
        box.scale.x, box.scale.y, box.scale.z = dimensions.x, dimensions.y, dimensions.z
        box.color.r, box.color.g, box.color.b, box.color.a = 0.1, 1.0, 0.1, 0.45
        box.lifetime.sec = int(lifetime)
        box.lifetime.nanosec = int((lifetime % 1.0) * 1e9)

        label = Marker()
        label.header = box.header
        label.ns = box.ns + "_label"
        label.id = marker_id
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position = Point(x=position.x, y=position.y, z=position.z + dimensions.z / 2 + 0.2)
        label.pose.orientation.w = 1.0
        label.scale.z = 0.45
        label.color.r, label.color.g, label.color.b, label.color.a = 1.0, 1.0, 1.0, 1.0
        label.text = "pedestrian candidate"
        label.lifetime = box.lifetime
        return [box, label]


def main():
    rclpy.init()
    node = PedestrianBaseline()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.log_file.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
