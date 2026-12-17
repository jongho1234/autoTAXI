import unittest
from pull_over.validation_registry import merge, summary


class RegistryTest(unittest.TestCase):
    def record(self, eid='live', status='LIVE_VALIDATED', **kw):
        return dict(evidence_id=eid, status=status, lanelet_id='42',
                    map_sha256='map', vehicle_sha256='car',
                    pose=[1., 2., 0.], scope='RECORDED_POSE_ONLY', **kw)

    def test_failure_never_overwrites_live_and_reimport_deduplicates(self):
        live = self.record()
        records = merge([live], [live, self.record('failed', 'PLANNER_FAILED')])
        self.assertEqual(len(records), 2)
        self.assertEqual(summary(records, 'map', 'car'), {'42': 'LIVE_VALIDATED'})
        self.assertEqual(summary(records, 'different map', 'car'), {})

    def test_no_whole_lanelet_from_one_pose(self):
        r = self.record(); r['scope'] = 'WHOLE_LANELET'
        with self.assertRaises(ValueError): merge([], [r])
        r['scope'] = 'RECORDED_POSE_ONLY'; r['pose'] = None
        with self.assertRaises(ValueError): merge([], [r])

    def test_immutable_identity(self):
        r = self.record(); changed = dict(r, pose=[2., 2., 0.])
        with self.assertRaises(ValueError): merge([r], [changed])

    def test_json_round_trip_is_idempotent(self):
        r = self.record(); r['footprint'] = [(1., 2.), (3., 4.)]
        stored = merge([], [r])
        self.assertEqual(merge(stored, [r]), stored)
