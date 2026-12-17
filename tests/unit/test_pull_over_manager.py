import unittest
from dataclasses import replace
from pathlib import Path
from pull_over.manager import Candidate, PlannerEvidence, PullOverManager, Request, RequestType, reject_reason, load_candidates

ROOT=Path(__file__).resolve().parents[2]
def candidate(**kw):
    c=Candidate('a','1',('2',),1.,2.,0.,2.5,20.,1,-2,junction_distance=25.)
    return replace(c,**kw)
def request(kind=RequestType.WEATHER_MRM,id='r',radius=50):
    return Request(id,kind,(0.,0.),radius)

class PullOverTests(unittest.TestCase):
    def test_narrow_native_placement_keeps_body_margin_and_no_drive_authority(self):
        c=candidate(footprint_clear=True)
        e=PlannerEvidence(c.id,'map','vehicle','path','native',(0.,0.),(c.x,c.y,c.yaw),True)
        req=replace(request(),require_planner=True)
        def prepare(e,c=c):return PullOverManager([c],map_sha256='map',vehicle_sha256='vehicle',planner_evidence=[e]).prepare(req)
        self.assertEqual(prepare(e)['reason'],'SHOULDER_TOO_NARROW_FOR_BOUNDARY_POLICY')
        measured=replace(e,goal_boundary_margin_m=.28621994)
        result=prepare(measured)
        self.assertEqual(result['result'],'CANDIDATE_PREPARED')
        self.assertFalse(result['execution_authorized'])
        self.assertEqual(prepare(measured,replace(c,width=2.1))['result'],'PULL_OVER_UNAVAILABLE')
        self.assertEqual(prepare(measured,replace(c,footprint_clear=False))['reason'],'FOOTPRINT_CONSTRAINT')

    def test_bad_or_stale_placement_evidence_cannot_admit_narrow_candidate(self):
        c=candidate(footprint_clear=True)
        e=PlannerEvidence(c.id,'map','vehicle','path','native',(0.,0.),(c.x,c.y,c.yaw),True,.28621994)
        for bad in (replace(e,goal_boundary_margin_m=.149),replace(e,goal_boundary_margin_m=float('nan')),replace(e,map_sha256='old'),replace(e,static_checks_passed=False)):
            result=PullOverManager([c],map_sha256='map',vehicle_sha256='vehicle',planner_evidence=[bad]).prepare(replace(request(),require_planner=True))
            self.assertEqual(result['result'],'PULL_OVER_UNAVAILABLE')
    def test_load_real_town03_shoulders(self):
        c=load_candidates(ROOT/'maps/Town03_corrected_v2/lanelet2_map.osm',ROOT/'config/maps/town03_parking_lanes.json')
        self.assertGreater(len(c),0); self.assertTrue(any(x.road_lanelets for x in c))
    def test_candidate_search(self):
        r=PullOverManager([candidate()]).prepare(request());self.assertEqual(r['state'],'CANDIDATE_SELECTED');self.assertFalse(r['execution_authorized'])
    def test_vehicle_size(self):
        self.assertEqual(reject_reason(candidate(width=2.0)),'SHOULDER_TOO_NARROW');self.assertEqual(reject_reason(candidate(length=7)),'INSUFFICIENT_LENGTH')
    def test_junction(self):
        self.assertEqual(reject_reason(candidate(junction_distance=10)),'INTERSECTION_CONSTRAINT');self.assertEqual(reject_reason(candidate(junction_distance=None)),'JUNCTION_DISTANCE_UNKNOWN')
    def test_unavailable(self):
        self.assertEqual(PullOverManager([]).prepare(request())['result'],'PULL_OVER_UNAVAILABLE')
    def test_purpose_policy(self):
        c=candidate(); self.assertEqual(PullOverManager([c]).prepare(request(RequestType.PASSENGER_PICKUP))['state'],'UNAVAILABLE'); self.assertEqual(PullOverManager([c]).prepare(request())['state'],'CANDIDATE_SELECTED')
    def test_duplicate(self):
        m=PullOverManager([candidate()]); self.assertIs(m.prepare(request()),m.prepare(request()))
        with self.assertRaises(ValueError):m.prepare(request(RequestType.PASSENGER_PICKUP))
    def test_map_coordinates_and_id(self):
        c=load_candidates(ROOT/'maps/Town03_corrected_v2/lanelet2_map.osm',ROOT/'config/maps/town03_parking_lanes.json')[0]
        self.assertTrue(c.lanelet_id.isdigit());self.assertTrue(-1000<c.x<1000 and -1000<c.y<1000)
        with self.assertRaises(ValueError):PullOverManager([]).prepare(Request('bad',RequestType.WEATHER_MRM,(float('nan'),0),10))
if __name__=='__main__':unittest.main()
