import math
import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src'))
from pull_over.native_path_consistency import shoulder_path_goal_evidence


class NativePathConsistencyTests(unittest.TestCase):
    def test_accepts_current_native_route_goal(self):
        row = shoulder_path_goal_evidence((-152.56, -107.34), (-152.1, -107.4))
        self.assertEqual(row['matched_goal_source'], 'native_route_goal')

    def test_rejects_stale_faraway_path_seen_in_live_log(self):
        with self.assertRaisesRegex(ValueError, 'not associated'):
            shoulder_path_goal_evidence((-142.05, -106.31), (20.72, -6.24))

    def test_rejects_stationary_path_seen_in_live_log(self):
        with self.assertRaisesRegex(ValueError, 'not associated'):
            shoulder_path_goal_evidence((-152.56, -107.34), (-149.03, -107.30))

    def test_accepts_native_selected_goal_only_with_explicit_parameter(self):
        with self.assertRaises(ValueError):
            shoulder_path_goal_evidence((-152.0, -107.0), (-150.0, -107.0))
        row = shoulder_path_goal_evidence(
            (-152.0, -107.0), (-150.0, -107.0),
            modified_goal=(-150.1, -107.0))
        self.assertEqual(row['matched_goal_source'], 'uuid_matched_modified_goal')

    def test_rejects_nonfinite_values(self):
        with self.assertRaisesRegex(ValueError, 'non-finite'):
            shoulder_path_goal_evidence((1, 2), (math.nan, 2))

    def test_rejects_unbounded_tolerance(self):
        with self.assertRaisesRegex(ValueError, 'tolerance'):
            shoulder_path_goal_evidence((1, 2), (1, 2), tolerance_m=10)

    def test_endpoint_boundary(self):
        self.assertAlmostEqual(shoulder_path_goal_evidence((0, 0), (1.5, 0))['endpoint_to_goal_m'], 1.5)
        with self.assertRaises(ValueError):
            shoulder_path_goal_evidence((0, 0), (1.5001, 0))


if __name__ == '__main__':
    unittest.main()
