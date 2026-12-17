import unittest,tempfile,json
from pathlib import Path
from pull_over.integration import prepare_execution
class IntegrationTest(unittest.TestCase):
 def test_disabled_real_bundle(self):
  root=Path(__file__).resolve().parents[2]
  p=prepare_execution('p',root/'tests/fixtures/pull_over_evidence/phase4',root/'maps/Town03_corrected_v2/lanelet2_map.osm',root/'config/vehicles/ford_crown/vehicle_info.param.yaml')
  self.assertFalse(p['execution_authorized']);self.assertEqual(p['state'],'PREPARED_DISABLED')
 def test_reject_unvalidated(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d);(p/'manager_result.json').write_text(json.dumps({'candidate_id':'bad','status':'UNKNOWN'}));(p/'footprint_validation.json').write_text(json.dumps({'wide_selected_output':{'validation_from_initial_pose':{}}}))
   with self.assertRaises(ValueError):prepare_execution('p',p,p/'none',p/'none')
