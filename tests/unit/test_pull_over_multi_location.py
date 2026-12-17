import time
import unittest
from dataclasses import replace
from pull_over.manager import Candidate, PlannerEvidence, PullOverManager, Request, RequestType


def candidate(id='a', road=1, x=5., **kw):
    return replace(Candidate(id, str(road), (str(road+100),), x, 0., 0., 3.5, 50., road, -2,
                             junction_distance=30., footprint_clear=True, approach_valid=True,
                             crosswalk_distance=30.), **kw)


def evidence(c, **kw):
    return replace(PlannerEvidence(c.id,'map','vehicle','path','native-output',(0.,0.),(c.x,0.,0.),True), **kw)


def request(id='r', **kw):
    return replace(Request(id,RequestType.WEATHER_MRM,(0.,0.),100.,current_pose=(0.,0.)), **kw)


class MultiLocationTests(unittest.TestCase):
    def manager(self, candidates, evidence_items=()):
        return PullOverManager(candidates,map_sha256='map',vehicle_sha256='vehicle',planner_evidence=evidence_items)

    def test_search_multiple_distinct_spaces(self):
        r=self.manager([candidate(),candidate('b',2,10)]).prepare(request())
        self.assertEqual(r['distinct_alternatives'],2)
        self.assertEqual(r['candidate_id'],'a')

    def test_split_lanelets_are_one_space(self):
        r=self.manager([candidate(),candidate('split',1,8),candidate('other',2,15)]).prepare(request())
        self.assertEqual(r['distinct_alternatives'],2)

    def test_vehicle_footprint_and_boundary_policy(self):
        for c in (candidate(footprint_clear=False),candidate(width=2.5)):
            r=self.manager([c],[evidence(c)]).prepare(request(require_planner=True))
            self.assertEqual(r['state'],'UNAVAILABLE')

    def test_unreachable_route_and_approach(self):
        for c,req in ((candidate(approach_valid=False),request()),
                      (candidate(),request(route_lanelets=('999',)))):
            self.assertEqual(self.manager([c]).prepare(req)['state'],'UNAVAILABLE')

    def test_verified_planner_preferred_over_distance(self):
        a,b=candidate(),candidate('b',2,20)
        r=self.manager([a,b],[evidence(b)]).prepare(request())
        self.assertEqual(r['candidate_id'],'b')
        self.assertTrue(r['historical_planner_valid'])
        self.assertFalse(r['planner_valid'])
        self.assertTrue(r['replanning_required'])

    def test_unknown_regulation_not_passenger_permission(self):
        r=self.manager([candidate()]).prepare(request(request_type=RequestType.PASSENGER_PICKUP))
        self.assertEqual(r['reason'],'REGULATION_UNKNOWN')

    def test_missing_and_stale_obstacles(self):
        for c in (candidate(),candidate(obstacle_clear=True,obstacle_context='scene',obstacle_checked_at=time.monotonic()-5)):
            r=self.manager([c]).prepare(request(require_obstacles=True,obstacle_context='scene'))
            self.assertEqual(r['reason'],'OBSTACLE_CHECK_UNAVAILABLE')

    def test_fresh_obstacles_do_not_authorize_execution(self):
        c=candidate(obstacle_clear=True,obstacle_context='scene',obstacle_checked_at=time.monotonic())
        r=self.manager([c]).prepare(request(require_obstacles=True,obstacle_context='scene'))
        self.assertEqual(r['state'],'CANDIDATE_SELECTED')
        self.assertFalse(r['execution_authorized'])

    def test_empty_inventory(self):
        self.assertEqual(self.manager([]).prepare(request())['reason'],'NO_VALID_SHOULDER')

    def test_purpose_and_unsafe_weather_travel(self):
        c=candidate(legal_permission=True,passenger_access=True)
        self.assertEqual(self.manager([c]).prepare(request(request_type=RequestType.PASSENGER_DROPOFF))['state'],'CANDIDATE_SELECTED')
        self.assertEqual(self.manager([c]).prepare(request(travel_safe=False))['state'],'UNAVAILABLE')

    def test_map_and_vehicle_invalidate_evidence_and_cache(self):
        c=candidate();m=self.manager([c],[evidence(c)])
        req=request(require_planner=True)
        self.assertTrue(m.prepare(req)['historical_planner_valid'])
        m.update_context(map_sha256='changed',vehicle_sha256='vehicle')
        self.assertEqual(m.prepare(req)['state'],'UNAVAILABLE')
        m.update_context(map_sha256='map',vehicle_sha256='different')
        self.assertEqual(m.prepare(req)['state'],'UNAVAILABLE')

    def test_duplicate_request_conflict(self):
        m=self.manager([candidate()]);r=request()
        self.assertIs(m.prepare(r),m.prepare(r))
        with self.assertRaises(ValueError):m.prepare(replace(r,route_token='new-route'))

    def test_candidate_change_never_reuses_other_path(self):
        a,b=candidate(),candidate('b',2,10);m=self.manager([a],[evidence(a)])
        self.assertTrue(m.prepare(request())['historical_planner_valid'])
        m.update_context(map_sha256='map',vehicle_sha256='vehicle',candidates=[b])
        result=m.prepare(request())
        self.assertFalse(result['historical_planner_valid'])
        self.assertNotIn('planner_path_sha256',result)

    def test_current_weather_location_radius(self):
        c=candidate(x=50)
        r=self.manager([c]).prepare(request(target_pose=(50.,0.),current_pose=(-100.,0.),search_radius=20))
        self.assertEqual(r['state'],'UNAVAILABLE')


if __name__=='__main__':unittest.main()
