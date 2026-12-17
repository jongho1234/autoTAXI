import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src'))
from pull_over.native_path_consistency import shoulder_route_goal_evidence


class ShoulderRouteGoalGuardTests(unittest.TestCase):
    def test_accepts_identical_native_goal(self):
        row = shoulder_route_goal_evidence((-142.77, -131.78), (-142.77, -131.78))
        self.assertEqual(row['requested_to_native_route_goal_m'], 0.0)

    def test_accepts_small_native_adjustment(self):
        row = shoulder_route_goal_evidence((0., 0.), (1.0, 0.0))
        self.assertEqual(row['requested_to_native_route_goal_m'], 1.0)

    def test_rejects_thirty_meter_goal_relocation_observed_in_live_snapshot(self):
        with self.assertRaisesRegex(ValueError, 'diverges'):
            shoulder_route_goal_evidence(
                (-142.76907445820257, -131.77743297255498),
                (-114.3627, -140.111))

    def test_boundary_and_outside(self):
        shoulder_route_goal_evidence((0., 0.), (1.5, 0.))
        with self.assertRaisesRegex(ValueError, 'diverges'):
            shoulder_route_goal_evidence((0., 0.), (1.5001, 0.))

    def test_nonfinite_and_invalid_tolerance_are_rejected(self):
        with self.assertRaisesRegex(ValueError, 'non-finite'):
            shoulder_route_goal_evidence((math.nan, 0.), (0., 0.))
        with self.assertRaisesRegex(ValueError, 'tolerance'):
            shoulder_route_goal_evidence((0., 0.), (0., 0.), tolerance_m=10.0)


if __name__ == '__main__':
    unittest.main()
