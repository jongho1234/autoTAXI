import csv
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from pull_over.location_evidence import group_locations, load_evidence, load_baseline_evidence, sha256
from pull_over_evidence import unpack
from pull_over.manager import load_candidates, apply_waypoint_audit, apply_detailed_audit, PullOverManager, Request, RequestType

ROOT=Path(__file__).resolve().parents[2]
MAP=ROOT/'maps/Town03_corrected_v2/lanelet2_map.osm'
VEHICLE=ROOT/'config/vehicles/ford_crown/vehicle_info.param.yaml'


class EvidenceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        temp=tempfile.TemporaryDirectory();cls.addClassCleanup(temp.cleanup)
        cls.results=unpack(temp.name)

    def test_real_native_results_and_multi_location_selection(self):
        evidence=[load_evidence(self.results/'phase6'/cid, MAP, VEHICLE)
                  for cid in ('SH-10205097','SH-10208319','SH-10211877')]
        evidence.append(load_baseline_evidence(self.results/'phase4',self.results/'phase5',MAP,VEHICLE))
        cs=apply_detailed_audit(apply_waypoint_audit(load_candidates(MAP,ROOT/'config/maps/town03_parking_lanes.json'),
              self.results/'shoulder_candidates.csv'),self.results/'shoulder_candidates_detailed.csv')
        m=PullOverManager(group_locations(cs,MAP),map_sha256=sha256(MAP),vehicle_sha256=sha256(VEHICLE),planner_evidence=evidence)
        for e in evidence:
            r=m.prepare(Request(e.candidate_id,RequestType.WEATHER_MRM,e.goal_pose[:2],20.,
                                current_pose=e.start_pose,require_planner=True))
            # Radius includes both current and target. Wider search for long baseline.
            if r['state']=='UNAVAILABLE':
                r=m.prepare(Request(e.candidate_id+'-wide',RequestType.WEATHER_MRM,e.goal_pose[:2],45.,
                                    current_pose=e.start_pose,require_planner=True))
            self.assertEqual(r['candidate_id'],e.candidate_id)
            self.assertTrue(r['historical_planner_valid'])
            self.assertFalse(r['execution_authorized'])

    def test_hash_mismatch_is_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            changed=Path(d)/'map.osm';changed.write_text('not the validated map')
            with self.assertRaises(ValueError):load_evidence(self.results/'phase6/SH-10205097',changed,VEHICLE)

    def test_failed_footprint_is_not_planner_validated(self):
        with self.assertRaises(ValueError):load_evidence(self.results/'phase6/SH-10206757',MAP,VEHICLE)

    def test_actual_geometry_deduplicates_same_space(self):
        cs=load_candidates(MAP,ROOT/'config/maps/town03_parking_lanes.json')
        c=next(c for c in cs if c.id=='SH-10204921')
        grouped=group_locations([c,replace(c,id='same-physical-space')],MAP)
        self.assertEqual(grouped[0].physical_location_id,grouped[1].physical_location_id)


if __name__=='__main__':unittest.main()
