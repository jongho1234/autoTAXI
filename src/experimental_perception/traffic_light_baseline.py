#!/usr/bin/env python3
"""EXPERIMENTAL BASELINE: find red/yellow/green blobs in a camera HSV image."""

import json
import os
import time

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


def load_config(path):
    """Read the shared YAML and return only the traffic-light settings."""
    with open(path, encoding="utf-8") as config_file:
        return yaml.safe_load(config_file)["traffic_light"]


def make_mask(hsv_image, ranges):
    """Combine configured HSV intervals into one binary color mask."""
    mask = np.zeros(hsv_image.shape[:2], dtype=np.uint8)
    for lower, upper in ranges:
        mask = cv2.bitwise_or(
            mask,
            cv2.inRange(hsv_image, np.array(lower, dtype=np.uint8),
                        np.array(upper, dtype=np.uint8)),
        )
    return mask


def best_color_candidate(hsv_roi, color_ranges, minimum_area, maximum_area, minimum_circularity):
    """Return the largest sufficiently circular color blob in this ROI."""
    best = None
    for color_name, ranges in color_ranges.items():
        mask = make_mask(hsv_roi, ranges)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < minimum_area or area > maximum_area:
                continue
            perimeter = cv2.arcLength(contour, True)
            circularity = 0.0 if perimeter == 0 else 4.0 * np.pi * area / (perimeter * perimeter)
            if circularity < minimum_circularity:
                continue
            x, y, width, height = cv2.boundingRect(contour)
            score = min(1.0, circularity) * min(1.0, area / max(minimum_area * 4.0, 1.0))
            candidate = {
                "state": color_name,
                "confidence": float(score),
                "area_px": float(area),
                "circularity": float(circularity),
                "box": [int(x), int(y), int(width), int(height)],
            }
            if best is None or candidate["confidence"] > best["confidence"]:
                best = candidate
    return best


class TrafficLightBaseline(Node):
    """Publish an isolated experimental light-color estimate and annotated image."""

    def __init__(self):
        super().__init__("experimental_traffic_light_baseline")
        self.declare_parameter("config_path", "/project/config/experimental_perception.yaml")
        self.settings = load_config(self.get_parameter("config_path").value)
        self.bridge = CvBridge()
        self.result_pub = self.create_publisher(String, self.settings["result_topic"], 10)
        self.debug_pub = self.create_publisher(Image, self.settings["debug_image_topic"], 10)
        self.create_subscription(Image, self.settings["input_topic"], self.on_image,
                                 qos_profile_sensor_data)
        os.makedirs(os.path.dirname(self.settings["log_file"]), exist_ok=True)
        self.log_file = open(self.settings["log_file"], "a", encoding="utf-8")
        self.get_logger().info(f"Listening to real camera input {self.settings['input_topic']}")

    def on_image(self, message):
        """Crop the ROI, classify HSV blobs, annotate, publish and log each frame."""
        # TODO: add map-based ROI and temporal filtering before trying a learned model.
        started = time.perf_counter()
        image = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        height, width = image.shape[:2]
        x0f, y0f, x1f, y1f = self.settings["roi"]
        x0, y0 = int(width * x0f), int(height * y0f)
        x1, y1 = int(width * x1f), int(height * y1f)
        roi = image[y0:y1, x0:x1]
        hsv_roi = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        color_ranges = {
            "RED": self.settings["red_hsv_ranges"],
            "YELLOW": self.settings["yellow_hsv_ranges"],
            "GREEN": self.settings["green_hsv_ranges"],
        }
        max_area = roi.shape[0] * roi.shape[1] * self.settings["max_contour_area_fraction"]
        candidate = best_color_candidate(
            hsv_roi, color_ranges, self.settings["min_contour_area_px"], max_area,
            self.settings["min_circularity"],
        )
        debug = image.copy()
        cv2.rectangle(debug, (x0, y0), (x1, y1), (255, 200, 0), 2)
        state = "UNKNOWN" if candidate is None else candidate["state"]
        confidence = 0.0 if candidate is None else candidate["confidence"]
        if candidate is not None:
            bx, by, box_width, box_height = candidate["box"]
            cv2.rectangle(debug, (x0 + bx, y0 + by),
                          (x0 + bx + box_width, y0 + by + box_height), (0, 255, 0), 2)
        cv2.putText(debug, f"{state} ({confidence:.2f})", (20, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)

        processing_ms = (time.perf_counter() - started) * 1000.0
        result = {
            "sensor_stamp_sec": message.header.stamp.sec + message.header.stamp.nanosec * 1e-9,
            "receive_wall_time_sec": time.time(),
            "state": state,
            "confidence": confidence,
            "processing_time_ms": processing_ms,
            "candidate": candidate,
            # Ground truth stays empty here: it must never affect perception.
            "ground_truth_state": None,
        }
        output = String()
        output.data = json.dumps(result)
        self.result_pub.publish(output)
        debug_message = self.bridge.cv2_to_imgmsg(debug, encoding="bgr8")
        debug_message.header = message.header
        self.debug_pub.publish(debug_message)
        self.log_file.write(json.dumps(result) + "\n")
        self.log_file.flush()


def main():
    rclpy.init()
    node = TrafficLightBaseline()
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
