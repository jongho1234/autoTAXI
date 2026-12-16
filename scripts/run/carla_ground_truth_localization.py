#!/usr/bin/env python3
"""Supply CARLA rear-axle poses to the existing Autoware localization filter."""

import argparse
import math
import os
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data


MAX_AGE = 0.5


def rear_axle_position(position, quaternion, offset):
    x, y, z, w = quaternion
    return (
        position[0] - offset * (1 - 2 * (y*y + z*z)),
        position[1] - offset * 2 * (x*y + w*z),
        position[2] - offset * 2 * (x*z - w*y),
    )


class GroundTruth(Node):
    def __init__(self, offset):
        super().__init__("carla_ground_truth_localization", parameter_overrides=[
            Parameter("use_sim_time", value=True),
        ])
        self.offset = offset
        self.calibrated_yaw = os.environ.get("TOWN03_CALIBRATED_GT_YAW") == "1"
        self.last_stamp = 0
        self.last_progress = -math.inf
        self.pose = self.create_publisher(
            PoseWithCovarianceStamped, "/localization/pose_estimator/pose_with_covariance", 1
        )
        self.diagnostics = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.subscription = self.create_subscription(
            PoseWithCovarianceStamped, "/sensing/gnss/pose_with_covariance",
            self.receive, qos_profile_sensor_data,
        )
        self.watchdog = self.create_timer(
            0.1, self.publish_status, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )

    def age(self, stamp):
        return (self.get_clock().now().nanoseconds - stamp) / 1e9

    def receive(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if msg.header.frame_id != "map" or stamp <= self.last_stamp:
            return
        if not -0.1 <= self.age(stamp) <= MAX_AGE:
            return
        pose = msg.pose.pose
        xyz = (pose.position.x, pose.position.y, pose.position.z)
        q = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
        if not all(math.isfinite(v) for v in (*xyz, *q)) or abs(math.hypot(*q) - 1) > 1e-3:
            return
        pose.position.x, pose.position.y, pose.position.z = rear_axle_position(xyz, q, self.offset)
        # The orientation is exact, but the generic 1 rad^2 roll/pitch variance made the
        # filter follow a grade 4-5 s late, with the wrong slope compensation until then.
        msg.pose.covariance[21] = msg.pose.covariance[28] = math.radians(0.1) ** 2
        if self.calibrated_yaw:
            # The CARLA bridge copies the actor's exact simulated orientation,
            # while the GNSS message carries a generic 1 rad² yaw variance.
            # Keep a one-degree sigma for timing and frame uncertainty.
            msg.pose.covariance[35] = math.radians(1.0) ** 2
        self.pose.publish(msg)
        self.last_stamp = stamp
        self.last_progress = time.monotonic()

    def publish_status(self):
        fresh = (
            time.monotonic() - self.last_progress <= MAX_AGE
            and -0.1 <= self.age(self.last_stamp) <= MAX_AGE
        )
        status = DiagnosticStatus()
        status.name = "carla_ground_truth_localization: pose_stream"
        status.hardware_id = "CARLA"
        status.level = DiagnosticStatus.OK if fresh else DiagnosticStatus.ERROR
        status.message = "Fresh rear-axle pose" if fresh else "No fresh CARLA ground-truth pose"
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.status = [status]
        self.diagnostics.publish(msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("rear_axle_offset", type=float)
    args = parser.parse_args()
    if not math.isfinite(args.rear_axle_offset) or args.rear_axle_offset <= 0:
        parser.error("rear axle offset must be finite and positive")
    rclpy.init()
    node = GroundTruth(args.rear_axle_offset)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
