#!/usr/bin/env python3
"""Forward obstacle points that do not belong to a recognised vehicle.

The stop planner treats every point on the path as an obstacle, whatever it is.
Recognised vehicles are avoided or followed as objects, so their points must not
also stop the car. Without fresh tracks the cloud is forwarded unchanged.
"""

from collections import deque
import math

import numpy as np
import rclpy
from autoware_perception_msgs.msg import TrackedObjects
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2

INPUT = "/perception/obstacle_segmentation/pointcloud"
OUTPUT = "/perception/obstacle_segmentation/unrecognized_pointcloud"
VEHICLE_LABELS = frozenset(range(1, 7))  # car, truck, bus, trailer, motorcycle, bicycle
MARGIN = 0.6  # m, covers box error and mirrors
MAX_TRACK_AGE = 0.6  # s
MAX_POSE_AGE = 0.3  # s


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def outside_boxes(x, y, boxes):
    """Return the mask of base_link points outside every (x, y, yaw, length, width) box."""
    keep = np.ones(len(x), dtype=bool)
    for cx, cy, yaw, length, width in boxes:
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = x - cx, y - cy
        keep &= (np.abs(c * dx + s * dy) > length / 2 + MARGIN) | (
            np.abs(c * dy - s * dx) > width / 2 + MARGIN)
    return keep


class UnrecognizedObstaclePoints(Node):
    def __init__(self):
        super().__init__("unrecognized_obstacle_points")
        self.poses = deque(maxlen=100)
        self.tracks = None
        self.publisher = self.create_publisher(PointCloud2, OUTPUT, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/localization/kinematic_state", self.on_pose, 10)
        self.create_subscription(
            TrackedObjects, "/perception/object_recognition/tracking/objects", self.on_tracks, 1)
        self.create_subscription(PointCloud2, INPUT, self.on_cloud, qos_profile_sensor_data)

    def on_pose(self, msg):
        p = msg.pose.pose
        self.poses.append((seconds(msg.header.stamp), p.position.x, p.position.y, yaw_of(p.orientation)))

    def on_tracks(self, msg):
        self.tracks = msg

    def boxes(self, stamp):
        if self.tracks is None or not self.poses:
            return []
        age = stamp - seconds(self.tracks.header.stamp)
        pose = min(self.poses, key=lambda item: abs(item[0] - stamp))
        if abs(age) > MAX_TRACK_AGE or abs(pose[0] - stamp) > MAX_POSE_AGE:
            return []
        _, ex, ey, eyaw = pose
        c, s = math.cos(eyaw), math.sin(eyaw)
        result = []
        for item in self.tracks.objects:
            label = max(item.classification, key=lambda k: k.probability, default=None)
            if label is None or label.label not in VEHICLE_LABELS:
                continue
            kinematics = item.kinematics
            p = kinematics.pose_with_covariance.pose
            v = kinematics.twist_with_covariance.twist.linear
            yaw = yaw_of(p.orientation)
            x = p.position.x + age * (v.x * math.cos(yaw) - v.y * math.sin(yaw)) - ex
            y = p.position.y + age * (v.x * math.sin(yaw) + v.y * math.cos(yaw)) - ey
            size = item.shape.dimensions
            result.append((c * x + s * y, c * y - s * x, yaw - eyaw, size.x, size.y))
        return result

    def on_cloud(self, msg):
        boxes = self.boxes(seconds(msg.header.stamp))
        count = msg.width * msg.height
        if boxes and count and msg.header.frame_id == "base_link":
            offsets = {field.name: field.offset for field in msg.fields}
            rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(count, msg.point_step)
            values = rows.view(np.float32)
            keep = outside_boxes(values[:, offsets["x"] // 4], values[:, offsets["y"] // 4], boxes)
            rows = rows[keep]
            msg.height, msg.width = 1, len(rows)
            msg.row_step = msg.point_step * len(rows)
            msg.data = rows.tobytes()
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = UnrecognizedObstaclePoints()
    node.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
