"""GUI weather candidate geometry tests; no ROS, CARLA, or motion."""
import json
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src'))
from pull_over.directional_shoulder_geometry import (
    assess_shoulder_goal, direction_policy,
)
from pull_over.gui_candidate_selection import order_gui_shoulder_candidates
from pull_over.automatic_selection import AutomaticShoulderSelector, polygon_bounds_distance
from pull_over.shoulder_segments import message_pose


CURRENT = (-149.149887, -102.227013, -1.5700593)


def pose(x, y, heading):
    return message_pose((x, y, heading, 0.0))


def fixture(candidate, goal):
    return dict(candidate_id=candidate, goal_pose=pose(*goal), segment_id='SEG-1')


class DirectionTests(unittest.TestCase):
    def test_live_nearby_goal_lacks_forward_approach(self):
        ev = assess_shoulder_goal(CURRENT, (-152.562, -103.434, -1.5713))
        self.assertFalse(ev['eligible'])
        self.assertEqual(ev['reason'], 'GOAL_NOT_FAR_ENOUGH_FORWARD')

    def test_behind_ego_goal_rejected(self):
        ev = assess_shoulder_goal(CURRENT, (-152.56, -85.81, -1.57))
        self.assertLess(ev['forward_m'], 0)
        self.assertFalse(ev['eligible'])

    def test_opposite_direction_rejected_even_when_far_ahead(self):
        ev = assess_shoulder_goal(CURRENT, (-149.0, -125.0, math.pi / 2))
        self.assertEqual(ev['reason'], 'GOAL_HEADING_INCOMPATIBLE')

    def test_far_left_intersection_shoulder_rejected(self):
        ev = assess_shoulder_goal(CURRENT, (-131.0, -138.0, -0.80))
        self.assertEqual(ev['reason'], 'GOAL_LEFT_OF_FORWARD_CORRIDOR')

    def test_usable_forward_right_goal_retained(self):
        ev = assess_shoulder_goal(CURRENT, (-152.6, -125.0, -math.pi / 2))
        self.assertTrue(ev['eligible'])
        self.assertGreater(ev['forward_m'], 20)
        self.assertGreater(ev['right_lateral_m'], 3)

    def test_bad_policy_cannot_disable_direction_check(self):
        for policy in ({'min_forward_m': -100}, {'max_heading_difference_deg': 180},
                       {'min_right_lateral_m': -30}, {'max_right_lateral_m': 100},
                       {'min_forward_m': float('nan')}, {'unknown': 12}):
            with self.subTest(policy=policy), self.assertRaises(ValueError):
                direction_policy(policy)

    def test_goal_pose_nan_rejected(self):
        with self.assertRaises(ValueError):
            assess_shoulder_goal(CURRENT, (0, float('nan'), 0))

    def test_gui_bounded_order_omits_unsafe_and_keeps_distinct_lanes_first(self):
        fixtures = {
            'BEHIND': fixture('SH-1', (-152.0, -90.0, -math.pi / 2)),
            'A': fixture('SH-2', (-152.0, -117.0, -math.pi / 2)),
            'A__goal1': fixture('SH-2', (-152.0, -125.0, -math.pi / 2)),
            'B': fixture('SH-3', (-151.0, -121.0, -math.pi / 2)),
            'OPPOSITE': fixture('SH-4', (-142.0, -130.0, math.pi / 2)),
            'FAR': fixture('SH-5', (-152.0, -170.0, -math.pi / 2)),
        }
        options, scope = order_gui_shoulder_candidates(
            fixtures, pose(*CURRENT), 45.0, 3,
            direction_constraints=direction_policy())
        self.assertEqual(len(options), 3)
        self.assertEqual({options[0][0], options[1][0]}, {'A', 'B'})
        self.assertEqual(options[2][0], 'A__goal1')
        self.assertEqual(scope['total_proposals'], 6)
        self.assertEqual(scope['within_euclidean_prefilter'], 5)
        self.assertEqual(scope['directionally_eligible_within_prefilter'], 3)
        self.assertEqual(scope['directional_exclusions']['GOAL_NOT_FAR_ENOUGH_FORWARD'], 1)
        self.assertEqual(scope['directional_exclusions']['GOAL_HEADING_INCOMPATIBLE'], 1)
        self.assertEqual(scope['unchecked_within_prefilter'], 0)

    def test_legacy_gui_order_without_direction_is_unmodified(self):
        fixtures = {'A': fixture('SH-1', (-152, -90, -math.pi/2))}
        options, scope = order_gui_shoulder_candidates(fixtures, pose(*CURRENT), 45, 12)
        self.assertEqual(len(options), 1)
        self.assertIsNone(scope['directional_policy'])


class FakeMap:
    def __init__(self):
        self.rows = {str(i): {'polygon': [(-300, -300), (300, -300), (300, 300), (-300, 300)],
                              'legal_permission': 'UNKNOWN'} for i in range(1,6)}
        self.goals = {
            'SH-1': [( -152.0, -100.0, -math.pi/2)],  # nearby but behind
            'SH-2': [( -152.0, -118.0, -math.pi/2), (-152.0, -125.0, -math.pi/2),
                     (-152.0, -130.0, -math.pi/2)],
            'SH-3': [( -142.0, -125.0, math.pi/2)],  # facing traffic
            'SH-4': [( -151.0, -121.0, -math.pi/2)],
            'SH-5': [( -132.0, -125.0, -math.pi/2)],  # far left
        }

    def goal_options(self, cid, *args, **kwargs):
        return [fixture(cid, goal) for goal in self.goals[cid]]

    def placement_options(self, cid):
        return []


class GeneratorTests(unittest.TestCase):
    def make_selector(self):
        selector = AutomaticShoulderSelector.__new__(AutomaticShoulderSelector)
        selector.map = FakeMap()
        selector.coverage = [
            dict(segment_id='SEG-1', lanelet_ids=json.dumps(['1','2','3','4','5']),
                 live_success='False', planner_validated='False',
                 parking_geometry_found='True', live_success_candidates='[]',
                 validated_candidates='[]')
        ]
        selector.historical_state = lambda row, lid: 'GEOMETRY_VALID'
        return selector

    def test_generator_promotes_forward_candidates_before_segment_limit(self):
        selector = self.make_selector()
        generated, statuses = selector.proposals(
            pose(*CURRENT), weather_direction_policy=direction_policy())
        self.assertEqual(set(generated), {'SH-2', 'SH-2__goal1', 'SH-2__goal2', 'SH-4'})
        self.assertEqual(statuses[0]['proposal_count'], 4)
        self.assertGreaterEqual(sum(statuses[0]['direction_rejections'].values()), 3)
        for item in generated.values():
            self.assertTrue(item['gui_direction_evidence']['eligible'])

    def test_non_gui_legacy_proposals_not_directionally_filtered(self):
        selector = self.make_selector()
        generated, statuses = selector.proposals(pose(*CURRENT))
        self.assertIn('SH-1', generated)
        self.assertNotIn('gui_direction_evidence', generated['SH-1'])
        self.assertEqual(statuses[0]['direction_rejections'], {})

    def test_bbox_prefilter_skips_only_goals_provably_beyond_distance(self):
        class NearAndFarMap:
            rows={'1':{'polygon':[(90,90),(110,90),(110,110),(90,110)],'legal_permission':'UNKNOWN'},
                  '2':{'polygon':[(-155,-125),(-145,-125),(-145,-115),(-155,-115)],'legal_permission':'UNKNOWN'}}
            def goal_options(self,cid,*args,**kwargs):
                if cid=='SH-1':raise AssertionError('far shoulder geometry must not be evaluated')
                return [fixture(cid,(-149,-120,-math.pi/2))]
            def placement_options(self,cid):return []
        selector=AutomaticShoulderSelector.__new__(AutomaticShoulderSelector)
        selector.map=NearAndFarMap()
        selector.coverage=[dict(segment_id='SEG-1',lanelet_ids=json.dumps(['1','2']),
          live_success='False',planner_validated='False',parking_geometry_found='True',
          live_success_candidates='[]',validated_candidates='[]')]
        selector.historical_state=lambda row,lid:'GEOMETRY_VALID'
        goals,status=selector.proposals(pose(-149,-102,-math.pi/2),
          weather_direction_policy=direction_policy(),max_goal_distance_m=45.)
        self.assertEqual(set(goals),{'SH-2'})
        self.assertEqual(status[0]['spatial_prefilter_exclusions'],1)

    def test_bbox_distance_is_a_lower_bound_not_a_reachability_claim(self):
        polygon=[(0,0),(2,0),(2,3),(0,3)]
        self.assertEqual(polygon_bounds_distance((-3,1),polygon),3.)
        self.assertEqual(polygon_bounds_distance((1,2),polygon),0.)


if __name__ == '__main__':
    unittest.main()
