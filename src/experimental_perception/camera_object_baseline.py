#!/usr/bin/env python3
"""EXPERIMENTAL BASELINE: detect lights, people and vehicles in the front camera."""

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

from traffic_light_baseline import best_color_candidate


COCO_CLASSES = (
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck",
    "boat", "traffic light", "fire hydrant", "stop sign", "parking meter", "bench",
    "bird", "cat", "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra",
    "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee",
    "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove",
    "skateboard", "surfboard", "tennis racket", "bottle", "wine glass", "cup", "fork",
    "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange", "broccoli",
    "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch", "potted plant",
    "bed", "dining table", "toilet", "tv", "laptop", "mouse", "remote", "keyboard",
    "cell phone", "microwave", "oven", "toaster", "sink", "refrigerator", "book",
    "clock", "vase", "scissors", "teddy bear", "hair drier", "toothbrush",
)
TARGET_CLASS_IDS = (0, 2, 5, 7, 9)  # person, car, bus, truck, traffic light
SIGNAL_CLASSES = ("GREEN", "RED", "YELLOW")  # Roboflow data.yaml class order
YOLOV5_INPUT_SIZE = 640


def load_settings(config_path):
    """Load the camera detector and HSV traffic-light settings."""
    with open(config_path, encoding="utf-8") as config_file:
        config = yaml.safe_load(config_file)
    return config["camera_objects"], config["traffic_light"]


def letterbox(image, target_size=YOLOV5_INPUT_SIZE):
    """Resize an image without distortion and return scale and padding values."""
    height, width = image.shape[:2]
    scale = min(target_size / width, target_size / height)
    resized_width, resized_height = round(width * scale), round(height * scale)
    resized = cv2.resize(image, (resized_width, resized_height), interpolation=cv2.INTER_LINEAR)
    left = (target_size - resized_width) // 2
    top = (target_size - resized_height) // 2
    canvas = np.full((target_size, target_size, 3), 114, dtype=np.uint8)
    canvas[top:top + resized_height, left:left + resized_width] = resized
    return canvas, scale, left, top


class YoloV5OpenCv:
    """Run COCO YOLOv5s with ONNX Runtime; use OpenCV for image processing."""

    def __init__(self, model_path, confidence_threshold, nms_threshold,
                 class_names=COCO_CLASSES, target_class_ids=TARGET_CLASS_IDS):
        if not os.path.isfile(model_path):
            raise FileNotFoundError(f"YOLOv5s model not found: {model_path}")
        try:
            import onnxruntime as ort
        except ImportError as error:
            raise RuntimeError("ONNX Runtime missing; start via experimental_perception.sh") from error
        self.session = ort.InferenceSession(model_path, providers=["CPUExecutionProvider"])
        model_input = self.session.get_inputs()[0]
        self.input_name = model_input.name
        if model_input.shape != [1, 3, YOLOV5_INPUT_SIZE, YOLOV5_INPUT_SIZE]:
            raise ValueError(f"Unexpected YOLOv5s input shape: {model_input.shape}")
        self.input_dtype = np.float16 if model_input.type == "tensor(float16)" else np.float32
        self.confidence_threshold = float(confidence_threshold)
        self.nms_threshold = float(nms_threshold)
        self.class_names = tuple(class_names)
        self.target_class_ids = tuple(target_class_ids)

    def infer(self, bgr_image):
        """Run the model and return selected COCO boxes in source image pixels."""
        input_image, scale, pad_x, pad_y = letterbox(bgr_image)
        blob = cv2.dnn.blobFromImage(
            input_image, scalefactor=1.0 / 255.0, size=(YOLOV5_INPUT_SIZE,) * 2,
            swapRB=True, crop=False,
        )
        output = self.session.run(None, {self.input_name: blob.astype(self.input_dtype)})[0]
        boxes, scores, class_ids = self.decode_outputs(output)
        detections = []
        for class_id in self.target_class_ids:
            class_indices = np.flatnonzero(class_ids == class_id)
            if class_indices.size == 0:
                continue
            class_boxes = boxes[class_indices]
            class_scores = scores[class_indices]
            xywh_boxes = [
                [float(x1), float(y1), float(max(0.0, x2 - x1)), float(max(0.0, y2 - y1))]
                for x1, y1, x2, y2 in class_boxes
            ]
            kept = cv2.dnn.NMSBoxes(
                xywh_boxes, class_scores.tolist(), self.confidence_threshold, self.nms_threshold
            )
            for local_index in np.asarray(kept).reshape(-1):
                x1, y1, x2, y2 = class_boxes[int(local_index)]
                detections.append({
                    "label": self.class_names[class_id],
                    "confidence": float(class_scores[int(local_index)]),
                    "bbox": self.unletterbox_box(
                        (x1, y1, x2, y2), scale, pad_x, pad_y,
                        bgr_image.shape[1], bgr_image.shape[0],
                    ),
                })
        return detections

    def decode_outputs(self, output):
        """Decode [cx, cy, w, h, objectness, class scores] model rows."""
        rows = np.asarray(output, dtype=np.float32).reshape(-1, 5 + len(self.class_names))
        class_ids = rows[:, 5:].argmax(axis=1)
        scores = rows[:, 4] * rows[np.arange(len(rows)), class_ids + 5]
        keep = np.isin(class_ids, self.target_class_ids) & (scores >= self.confidence_threshold)
        centers = rows[keep, :2]
        sizes = rows[keep, 2:4]
        boxes = np.column_stack((centers - sizes / 2, centers + sizes / 2))
        return boxes, scores[keep], class_ids[keep]

    @staticmethod
    def unletterbox_box(box, scale, pad_x, pad_y, image_width, image_height):
        """Map one model box back to the original camera image."""
        x1, y1, x2, y2 = box
        x1 = int(np.clip((x1 - pad_x) / scale, 0, image_width - 1))
        y1 = int(np.clip((y1 - pad_y) / scale, 0, image_height - 1))
        x2 = int(np.clip((x2 - pad_x) / scale, 0, image_width - 1))
        y2 = int(np.clip((y2 - pad_y) / scale, 0, image_height - 1))
        return [x1, y1, x2, y2]


def detect_traffic_light_color(image, settings, traffic_light_boxes):
    """Apply HSV only inside a YOLOv5s traffic-light box to reduce false alarms."""
    if settings["require_model_traffic_light"] and not traffic_light_boxes:
        return None
    height, width = image.shape[:2]
    if traffic_light_boxes:
        regions = [
            [max(0, x1), max(0, y1), min(width, x2), min(height, y2)]
            for x1, y1, x2, y2 in traffic_light_boxes
        ]
    else:
        x0f, y0f, x1f, y1f = settings["roi"]
        regions = [[int(width * x0f), int(height * y0f),
                    int(width * x1f), int(height * y1f)]]
    color_ranges = {
        "RED": settings["red_hsv_ranges"],
        "YELLOW": settings["yellow_hsv_ranges"],
        "GREEN": settings["green_hsv_ranges"],
    }
    best = None
    for x0, y0, x1, y1 in regions:
        if x1 <= x0 or y1 <= y0:
            continue
        hsv_roi = cv2.cvtColor(image[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
        area_fraction = (
            settings["max_model_light_area_fraction"] if traffic_light_boxes
            else settings["max_contour_area_fraction"]
        )
        maximum_area = max(
            settings["min_model_light_area_px"],
            hsv_roi.shape[0] * hsv_roi.shape[1] * area_fraction,
        )
        candidate = best_color_candidate(
            hsv_roi, color_ranges, settings["min_model_light_area_px"], maximum_area,
            settings["min_circularity"],
        )
        if candidate is None:
            continue
        x, y, box_width, box_height = candidate["box"]
        candidate["box"] = [x + x0, y + y0, x + x0 + box_width, y + y0 + box_height]
        if best is None or candidate["confidence"] > best["confidence"]:
            best = candidate
    return best


class CameraObjectBaseline(Node):
    """Annotate the Autoware front camera with experimental object candidates."""

    def __init__(self):
        super().__init__("experimental_camera_object_baseline")
        self.declare_parameter("config_path", "/project/config/experimental_perception.yaml")
        self.declare_parameter(
            "model_path", "/interactive_logs/experimental-perception/models/yolov5s.onnx"
        )
        self.settings, self.light_settings = load_settings(self.get_parameter("config_path").value)
        self.detector = YoloV5OpenCv(
            self.get_parameter("model_path").value,
            self.settings["confidence_threshold"], self.settings["nms_threshold"],
        )
        signal_path = self.settings.get("signal_model_path", "")
        self.signal_detector = None
        if signal_path:
            self.signal_detector = YoloV5OpenCv(
                signal_path, self.settings["signal_confidence_threshold"],
                self.settings["nms_threshold"], SIGNAL_CLASSES, range(len(SIGNAL_CLASSES)),
            )
        cv2.setNumThreads(int(self.settings["opencv_threads"]))
        self.bridge = CvBridge()
        self.last_process_time = 0.0
        self.image_publisher = self.create_publisher(Image, self.settings["debug_image_topic"], 10)
        self.result_publisher = self.create_publisher(String, self.settings["result_topic"], 10)
        self.create_subscription(
            Image, self.settings["input_topic"], self.on_image, qos_profile_sensor_data
        )
        os.makedirs(os.path.dirname(self.settings["log_file"]), exist_ok=True)
        self.log_file = open(self.settings["log_file"], "a", encoding="utf-8")
        self.get_logger().info(
            f"OpenCV {cv2.__version__} YOLOv5s listening to {self.settings['input_topic']}"
        )

    def on_image(self, message):
        """Detect selected COCO classes, draw the results, publish and log."""
        now = time.monotonic()
        minimum_interval = 1.0 / float(self.settings["max_processing_fps"])
        if now - self.last_process_time < minimum_interval:
            return
        self.last_process_time = now
        started = time.perf_counter()
        image = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        detections = self.detector.infer(image)
        signal_detections = self.signal_detector.infer(image) if self.signal_detector else []
        light_boxes = [
            item["bbox"] for item in detections if item["label"] == "traffic light"
        ]
        light = detect_traffic_light_color(image, self.light_settings, light_boxes)
        debug_image = image.copy()
        colors = {
            "person": (0, 190, 255), "car": (255, 120, 0), "bus": (255, 120, 0),
            "truck": (255, 120, 0), "traffic light": (0, 255, 0),
        }
        for detection in detections:
            x1, y1, x2, y2 = detection["bbox"]
            label = f"{detection['label']} {detection['confidence']:.2f}"
            color = colors[detection["label"]]
            cv2.rectangle(debug_image, (x1, y1), (x2, y2), color, 2)
            cv2.putText(debug_image, label, (x1, max(20, y1 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)

        light_result = {"state": "UNKNOWN", "confidence": 0.0, "bbox": None,
                        "source": "none"}
        if signal_detections:
            signal = max(signal_detections, key=lambda item: item["confidence"])
            light_result = {
                "state": signal["label"], "confidence": signal["confidence"],
                "bbox": signal["bbox"], "source": "roboflow_yolov5s",
            }
        elif light is not None:
            light_result = {
                "state": light["state"], "confidence": light["confidence"],
                "bbox": light["box"], "source": "hsv_fallback",
            }
        if light_result["bbox"] is not None:
            x1, y1, x2, y2 = light_result["bbox"]
            cv2.rectangle(debug_image, (x1, y1), (x2, y2), (0, 255, 255), 2)
        summary = f"Signal: {light_result['state']} | Camera objects: {len(detections)}"
        cv2.rectangle(debug_image, (0, 0), (debug_image.shape[1], 42), (0, 0, 0), -1)
        cv2.putText(debug_image, summary, (12, 28), cv2.FONT_HERSHEY_SIMPLEX,
                    0.7, (255, 255, 255), 2)

        elapsed_ms = (time.perf_counter() - started) * 1000.0
        result = {
            "sensor_stamp_sec": message.header.stamp.sec + message.header.stamp.nanosec * 1e-9,
            "receive_wall_time_sec": time.time(),
            "processing_time_ms": elapsed_ms,
            "traffic_light": light_result,
            "objects": detections,
            "signal_candidates": signal_detections,
            "control_connected": False,
        }
        result_message = String()
        result_message.data = json.dumps(result)
        self.result_publisher.publish(result_message)
        output_image = self.bridge.cv2_to_imgmsg(debug_image, encoding="bgr8")
        output_image.header = message.header
        self.image_publisher.publish(output_image)
        self.log_file.write(json.dumps(result) + "\n")
        self.log_file.flush()


def main():
    """Run the camera-only experimental baseline until interrupted."""
    rclpy.init()
    node = CameraObjectBaseline()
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
