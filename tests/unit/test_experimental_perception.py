"""Fast unit checks for the small experimental perception rules."""

import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src" / "experimental_perception"))

from pedestrian_baseline import is_pedestrian_candidate, object_dimensions  # noqa: E402
from traffic_light_baseline import best_color_candidate  # noqa: E402
from camera_object_baseline import (  # noqa: E402
    YoloV5OpenCv, detect_traffic_light_color, letterbox,
)


class PerceptionRuleTests(unittest.TestCase):
    def test_pedestrian_geometry_candidate(self):
        dimensions = SimpleNamespace(x=0.45, y=0.55, z=1.7)
        candidate = SimpleNamespace(
            shape=SimpleNamespace(dimensions=dimensions), existence_probability=0.8
        )
        settings = {
            "min_height_m": 1.0, "max_height_m": 2.3,
            "min_width_m": 0.15, "max_width_m": 1.2,
            "min_length_m": 0.15, "max_length_m": 1.2,
            "min_existence_probability": 0.0,
        }
        self.assertTrue(is_pedestrian_candidate(candidate, settings))
        candidate.shape.dimensions.z = 0.4
        self.assertFalse(is_pedestrian_candidate(candidate, settings))

    def test_pedestrian_polygon_footprint_candidate(self):
        points = [
            SimpleNamespace(x=-0.25, y=-0.2), SimpleNamespace(x=0.25, y=-0.2),
            SimpleNamespace(x=0.25, y=0.2), SimpleNamespace(x=-0.25, y=0.2),
        ]
        candidate = SimpleNamespace(
            shape=SimpleNamespace(
                dimensions=SimpleNamespace(x=0.0, y=0.0, z=1.7),
                footprint=SimpleNamespace(points=points),
            ),
            existence_probability=0.8,
        )
        settings = {
            "min_height_m": 1.0, "max_height_m": 2.3,
            "min_width_m": 0.15, "max_width_m": 1.2,
            "min_length_m": 0.15, "max_length_m": 1.2,
            "min_existence_probability": 0.0,
        }
        self.assertEqual((0.4, 0.5, 1.7), object_dimensions(candidate))
        self.assertTrue(is_pedestrian_candidate(candidate, settings))

    def test_hsv_baseline_finds_a_red_circle(self):
        image = np.zeros((180, 240, 3), dtype=np.uint8)
        cv2.circle(image, (120, 90), 12, (0, 0, 255), -1)
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        candidate = best_color_candidate(
            hsv,
            {"RED": [[[0, 90, 70], [12, 255, 255]], [[168, 90, 70], [180, 255, 255]]]},
            12, 500, 0.35,
        )
        self.assertIsNotNone(candidate)
        self.assertEqual("RED", candidate["state"])

    def test_yolov5_decode_uses_objectness_times_class_score(self):
        detector = YoloV5OpenCv.__new__(YoloV5OpenCv)
        detector.confidence_threshold = 0.3
        detector.class_names = tuple(range(80))
        detector.target_class_ids = (0, 2, 5, 7, 9)
        output = np.zeros((1, 3, 85), dtype=np.float32)
        output[0, 0, :5] = [100, 120, 40, 60, 0.8]
        output[0, 0, 5] = 0.9  # person: 0.72
        output[0, 1, :5] = [100, 120, 40, 60, 0.3]
        output[0, 1, 7] = 0.9  # car: 0.27, below threshold
        output[0, 2, :5] = [200, 220, 20, 30, 0.9]
        output[0, 2, 14] = 0.7  # traffic light: 0.63
        boxes, scores, class_ids = detector.decode_outputs(output)
        self.assertEqual([0, 9], class_ids.tolist())
        self.assertTrue(np.allclose(scores, [0.72, 0.63]))
        self.assertEqual([80, 90, 120, 150], boxes[0].tolist())

    def test_roboflow_signal_class_order(self):
        detector = YoloV5OpenCv.__new__(YoloV5OpenCv)
        detector.confidence_threshold = 0.25
        detector.class_names = ("GREEN", "RED", "YELLOW")
        detector.target_class_ids = (0, 1, 2)
        output = np.zeros((1, 1, 8), dtype=np.float32)
        output[0, 0, :5] = [100, 120, 40, 60, 0.8]
        output[0, 0, 6] = 0.9  # Roboflow class 1: RED
        boxes, scores, class_ids = detector.decode_outputs(output)
        self.assertEqual([1], class_ids.tolist())
        self.assertAlmostEqual(0.72, float(scores[0]), places=5)
        self.assertEqual([80, 90, 120, 150], boxes[0].tolist())

    def test_yolov5_letterbox_preserves_aspect_ratio(self):
        image = np.zeros((360, 640, 3), dtype=np.uint8)
        resized, scale, pad_x, pad_y = letterbox(image)
        self.assertEqual((640, 640, 3), resized.shape)
        self.assertAlmostEqual(1.0, scale)
        self.assertEqual(0, pad_x)
        self.assertGreater(pad_y, 0)
        self.assertEqual(114, resized[0, 0, 0])

    def test_signal_color_requires_a_model_traffic_light_box(self):
        image = np.zeros((100, 100, 3), dtype=np.uint8)
        cv2.circle(image, (90, 30), 5, (0, 0, 255), -1)
        settings = {
            "roi": [0.2, 0.0, 0.75, 0.52],
            "red_hsv_ranges": [[[0, 90, 70], [12, 255, 255]], [[168, 90, 70], [180, 255, 255]]],
            "yellow_hsv_ranges": [[[15, 80, 90], [40, 255, 255]]],
            "green_hsv_ranges": [[[40, 70, 50], [95, 255, 255]]],
            "min_contour_area_px": 12,
            "require_model_traffic_light": True,
            "min_model_light_area_px": 3,
            "max_model_light_area_fraction": 0.8,
            "max_contour_area_fraction": 0.05,
            "min_circularity": 0.35,
        }
        self.assertIsNone(detect_traffic_light_color(image, settings, []))
        candidate = detect_traffic_light_color(image, settings, [[80, 20, 100, 40]])
        self.assertIsNotNone(candidate)
        self.assertEqual("RED", candidate["state"])


if __name__ == "__main__":
    unittest.main()
