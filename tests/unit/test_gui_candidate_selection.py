"""Offline regression tests: no CARLA or ROS2 required."""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src'))
from pull_over.gui_candidate_selection import order_gui_shoulder_candidates
from pull_over.automatic_selection import native_route_distance


def pose(x, y, yaw=0.):
    return {'position': {'x': x, 'y': y, 'z': 0.},
            'orientation': {'x': 0., 'y': 0., 'z': math.sin(yaw/2),
                            'w': math.cos(yaw/2)}}


class GuiCandidateSelectionTest(unittest.TestCase):
    def test_distinct_lanelets_before_duplicate_anchors(self):
        fixtures = {
            'A': {'candidate_id':'A', 'goal_pose':pose(4,0)},
            'A__goal1': {'candidate_id':'A', 'goal_pose':pose(5,0)},
            'B': {'candidate_id':'B', 'goal_pose':pose(7,0)},
            'B__goal1': {'candidate_id':'B', 'goal_pose':pose(8,0)},
            'C': {'candidate_id':'C', 'goal_pose':pose(10,0)},
        }
        ordered, info = order_gui_shoulder_candidates(fixtures, pose(0,0), 45., 3)
        self.assertEqual([f['candidate_id'] for _, f, _ in ordered], ['A','B','C'])
        self.assertEqual(info['unique_lanelets_within_prefilter'], 3)
        self.assertEqual(info['unchecked_within_prefilter'], 2)

    def test_failing_original_six_does_not_hide_more_unique_lanes(self):
        fixtures={f'K{i}':{'candidate_id':f'K{i}', 'goal_pose':pose(i+1,0)} for i in range(14)}
        ordered, info=order_gui_shoulder_candidates(fixtures,pose(0,0),45.,12)
        self.assertEqual(len(ordered),12)
        self.assertEqual(ordered[6][1]['candidate_id'],'K6')
        self.assertEqual(info['unchecked_within_prefilter'],2)

    def test_distance_cap_is_only_a_lower_bound_filter(self):
        fixtures={'near':{'candidate_id':'near','goal_pose':pose(3,4)},
                  'far':{'candidate_id':'far','goal_pose':pose(50,0)}}
        ordered, _=order_gui_shoulder_candidates(fixtures,pose(0,0),6.,12)
        self.assertEqual([item[0] for item in ordered],['near'])

    def test_invalid_limits_are_rejected(self):
        with self.assertRaises(ValueError):order_gui_shoulder_candidates({},pose(0,0),float('nan'),12)
        with self.assertRaises(ValueError):order_gui_shoulder_candidates({},pose(0,0),45.,0)
        with self.assertRaises(ValueError):order_gui_shoulder_candidates({},pose(0,0),45.,101)

    def test_native_distance_counts_intermediate_lanelets(self):
        class Lane:
            def __init__(self,lid):self.id=lid
        class Routing:
            def following(self,lane):return [Lane(lane.id+1)] if lane.id<3 else []
        class Graph:
            lines={1:[(0.,0.),(10.,0.)], 2:[(10.,0.),(20.,0.)], 3:[(20.,0.),(40.,0.)]}
            lanelets={x:Lane(x) for x in (1,2,3)}
            routing=Routing()
        route={'segments':[{'preferred_primitive':{'id':i}} for i in (1,2,3)],
               'start_pose':pose(2,0),'goal_pose':pose(30,0)}
        evidence=native_route_distance(route,Graph(),pose(2,0))
        self.assertAlmostEqual(evidence['route_distance_m'],28.)


if __name__=='__main__':unittest.main()
