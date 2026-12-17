"""Native goal relocation must stay in the exact selected padded parking area."""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src'))
from pull_over.native_path_consistency import shoulder_route_goal_evidence


class GoalModificationTests(unittest.TestCase):
    # A 3.5m shoulder, rear-axle positions heading west, real padded Crown.
    shoulder = [(-61., -129.5), (-19., -129.5), (-19., -126.), (-61., -126.)]
    requested = (-32.7774, -127.7094, -3.11896)
    native = (-41.0539, -127.8448, -3.11896)

    def evidence(self, **changes):
        args = dict(modified_goal=self.native, modification_fresh=True,
                    selected_shoulder=self.shoulder)
        args.update(changes)
        return shoulder_route_goal_evidence(self.requested, self.native, **args)

    def test_live_longitudinal_shift_in_same_shoulder_is_accepted(self):
        row = self.evidence()
        self.assertGreater(row['requested_to_native_route_goal_m'], 8.)
        self.assertEqual(row['association'], 'fresh_native_modification_within_selected_shoulder')

    def test_uuid_alone_or_old_modified_goal_cannot_authorize_relocation(self):
        for change in ({'modified_goal': None}, {'modification_fresh': False},
                       {'selected_shoulder': None}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.evidence(**change)

    def test_modified_goal_must_match_actual_accepted_goal(self):
        for pose in ((-42., -127.84, -3.11896), (-41.0539, -127.8448, 0.)):
            with self.subTest(pose=pose), self.assertRaises(ValueError):
                self.evidence(modified_goal=pose)

    def test_other_shoulder_or_road_endpoint_still_rejected(self):
        for pose in ((-119.69, -139.73, .02), (-41., -131.2, -3.11896)):
            with self.subTest(pose=pose), self.assertRaises(ValueError):
                shoulder_route_goal_evidence(self.requested, pose, modified_goal=pose,
                                             modification_fresh=True, selected_shoulder=self.shoulder)

    def test_entire_padded_body_not_only_point_must_fit(self):
        # Centre is inside; required .15m margin is not.
        pose = (-41., -128.5, -math.pi)
        with self.assertRaises(ValueError):
            shoulder_route_goal_evidence(self.requested, pose, modified_goal=pose,
                                         modification_fresh=True, selected_shoulder=self.shoulder)

    def test_old_strict_gate_remains_default(self):
        with self.assertRaises(ValueError):
            shoulder_route_goal_evidence(self.requested, self.native)


if __name__ == '__main__':
    unittest.main()
