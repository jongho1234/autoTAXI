import math,tempfile,unittest,xml.etree.ElementTree as ET
from pathlib import Path
from pull_over.shoulder_segments import ShoulderMap,location_for
from pull_over.geometry import contained,footprint
ROOT=Path(__file__).resolve().parents[2]
class SegmentTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  cls.tmp=tempfile.TemporaryDirectory();cls.path=Path(cls.tmp.name)/'map.osm'
  r=ET.parse(ROOT/'maps/Town03_corrected_v2/lanelet2_map.osm')
  keep={'10208573','2812','10206433','2139','10204921','10214533','10205097','10208319','10207223','1647','1675','2700','2369','10208477','2749','9183'}
  for e in list(r.getroot().findall('relation')):
   if e.get('id')not in keep:r.getroot().remove(e)
  r.write(cls.path);cls.m=ShoulderMap(cls.path)
 @classmethod
 def tearDownClass(cls):cls.tmp.cleanup()
 def test_connected_roads_not_independent_parking_segments(self):
  self.assertEqual(self.m.rows['10204921']['segment_id'],self.m.rows['10205097']['segment_id'])
  self.assertNotEqual(self.m.rows['10204921']['segment_id'],self.m.rows['10208319']['segment_id'])
 def test_generated_goals_full_margin_and_forward(self):
  for cid in ('SH-10204921','SH-10205097','SH-10208319'):
   f=self.m.goal(cid);p=f['goal_pose'];q=p['orientation'];yaw=2*math.atan2(q['z'],q['w'])
   self.assertTrue(contained(footprint(p['position']['x'],p['position']['y'],yaw),self.m.rows[cid[3:]]['polygon']))
   self.assertGreaterEqual(f['approach_m'],20);self.assertEqual(f['planner_status'],'NOT_TESTED')
 def test_wrong_direction_and_no_shoulder_fail_closed(self):
  f=self.m.goal('SH-10204921');p=f['start_pose'];q=p['orientation'];yaw=2*math.atan2(q['z'],q['w'])
  with self.assertRaises(ValueError):self.m.goal('SH-10204921',(p['position']['x'],p['position']['y'],yaw+math.pi))
  self.assertEqual(self.m.nearby((9999,9999,0))['result'],'NO_AVAILABLE_SHOULDER')
 def test_goal_cache_keeps_pose_direction_and_approach_context(self):
  f=self.m.goal('SH-10204921');p=f['start_pose'];q=p['orientation']
  pose=(p['position']['x'],p['position']['y'],2*math.atan2(q['z'],q['w']))
  self.m.goal('SH-10204921',pose,approach_m=15.)
  with self.assertRaises(ValueError):self.m.goal('SH-10204921',(*pose[:2],pose[2]+math.pi),approach_m=15.)
  with self.assertRaises(ValueError):self.m.goal('SH-10204921',pose,approach_m=10000.)
 def test_dense_placement_samples_middle_and_end_without_margin_change(self):
  mid=self.m.placement_options('SH-10204921',minimum_spacing_m=.5,goal_fraction=.5)
  end=self.m.placement_options('SH-10204921',minimum_spacing_m=.5,goal_fraction=.85)
  self.assertTrue(mid and end);self.assertNotEqual(mid[0]['goal_pose'],end[0]['goal_pose'])
  for f in mid+end:
   p=f['goal_pose'];q=p['orientation'];yaw=2*math.atan2(q['z'],q['w'])
   self.assertTrue(contained(footprint(p['position']['x'],p['position']['y'],yaw),self.m.rows['10204921']['polygon']))
  with self.assertRaises(ValueError):self.m.placement_options('SH-10204921',minimum_spacing_m=0)
  with self.assertRaises(ValueError):self.m.placement_options('SH-10204921',goal_fraction=1)
 def test_current_pose_discovers_segment_without_fixed_id(self):
  f=self.m.goal('SH-10204921');p=f['start_pose'];q=p['orientation']
  result=self.m.nearby((p['position']['x'],p['position']['y'],2*math.atan2(q['z'],q['w'])))
  self.assertEqual(result['result'],'GOALS_PREPARED')
  self.assertIn('SH-10204921',[p['candidate_id']for p in result['proposals']])
  self.assertEqual(len(result['proposals']),len({p['segment_id']for p in result['proposals']}))
  self.assertFalse(result['execution_authorized'])
 def test_location_not_fixed_trial_registry(self):
  self.assertEqual(location_for('SH-10208319',self.path)[:2],(2700,10208319))
  with self.assertRaises(ValueError):location_for('SH-1647',self.path)
 def test_centred_experiment_preserves_footprint_and_restricts_inward_goals(self):
  wide=self.m.centred_goal_profile('SH-10204921',self.m.goal('SH-10204921'))
  narrow=self.m.centred_goal_profile('SH-10207223',self.m.goal('SH-10207223'))
  self.assertEqual(wide['goal_planner.goal_search.margin_from_boundary'],.75)
  self.assertGreaterEqual(narrow['goal_planner.goal_search.margin_from_boundary'],.15)
  self.assertLess(narrow['goal_planner.goal_search.margin_from_boundary'],.75)
  self.assertEqual(narrow['goal_planner.goal_search.max_lateral_offset'],0)
  self.assertTrue(narrow['requires_native_revalidation'])
 def test_manager_rejects_map_or_vehicle_context_change(self):
  from pull_over.manager import PullOverManager
  manager=PullOverManager([],map_sha256='wrong',vehicle_sha256=self.m.vehicle_sha256)
  self.assertEqual(manager.prepare_local_shoulder_goals(self.path,(9999,9999,0))['reason'],'MAP_VERSION_MISMATCH')
  manager.map_sha256=self.m.sha256;manager.vehicle_sha256='wrong'
  self.assertEqual(manager.prepare_local_shoulder_goals(self.path,(9999,9999,0))['reason'],'VEHICLE_VERSION_MISMATCH')
 def test_alternative_goals_are_distinct_and_padded_inside(self):
  options=self.m.goal_options('SH-10204921')
  self.assertGreater(len(options),1)
  self.assertEqual(options[0]['goal_pose'],self.m.goal('SH-10204921')['goal_pose'])
  for f in options:
   p=f['goal_pose'];q=p['orientation']
   self.assertTrue(contained(footprint(p['position']['x'],p['position']['y'],2*math.atan2(q['z'],q['w'])),self.m.rows['10204921']['polygon']))
   self.assertFalse(f['execution_authorized']);self.assertEqual(f['planner_status'],'NOT_TESTED')
 def test_curved_placement_fallback_fits_real_body_and_grants_no_route(self):
  self.assertFalse(self.m.rows['10208573']['valid_indices'])
  options=self.m.placement_options('SH-10208573')
  self.assertTrue(options)
  for f in options:
   p=f['goal_pose'];q=p['orientation']
   self.assertTrue(contained(footprint(p['position']['x'],p['position']['y'],2*math.atan2(q['z'],q['w'])),self.m.rows['10208573']['polygon']))
   self.assertFalse(f['execution_authorized']);self.assertEqual(f['approach_status'],'NOT_TESTED')
   self.assertNotIn('start_pose',f)
 def test_lateral_search_restriction_preserves_boundary_policy(self):
  p=self.m.bounded_lateral_goal_profile('SH-10204921')
  self.assertEqual(p['goal_planner.goal_search.margin_from_boundary'],.75)
  self.assertLess(p['goal_planner.goal_search.max_lateral_offset'],1.)
  self.assertGreaterEqual(p['goal_planner.goal_search.max_lateral_offset'],.5)
  with self.assertRaisesRegex(ValueError,'BOUNDARY_POLICY_INCOMPATIBLE'):
   self.m.bounded_lateral_goal_profile('SH-10207223')
 def test_refined_longitudinal_search_keeps_real_padded_geometry(self):
  coarse=self.m.goal_options('SH-10206433')
  refined=self.m.goal_options('SH-10206433',longitudinal_spacing_m=8.)
  self.assertGreater(len(refined),len(coarse))
  for f in refined:
   p=f['goal_pose'];q=p['orientation']
   self.assertTrue(contained(footprint(p['position']['x'],p['position']['y'],2*math.atan2(q['z'],q['w'])),self.m.rows['10206433']['polygon']))
   self.assertFalse(f['execution_authorized'])
 def test_native_predecessor_is_legal_and_does_not_reuse_old_validation(self):
  try:import lanelet2
  except ImportError:self.skipTest('requires installed native Lanelet2; run in Autoware container')
  f=self.m.goal_options('SH-10208477',approach_m=4)[0]
  f['planner_status']='PLANNER_VALIDATED'
  g=self.m.with_predecessor_approach(f,30,predecessor_choices=(9183,))
  self.assertEqual(g['approach_lanelets'],[9183,2749])
  self.assertEqual(g['planner_status'],'NOT_TESTED');self.assertFalse(g['execution_authorized'])
  with self.assertRaisesRegex(ValueError,'PREDECESSOR_NOT_LEGAL'):
   self.m.with_predecessor_approach(f,30,predecessor_choices=(1647,))
if __name__=='__main__':unittest.main()

class NarrowPlacementProposalTests(unittest.TestCase):
 def test_nonzero_search_preserves_padding_and_has_no_drive_authority(self):
  SegmentTests.setUpClass()
  try:
   m=SegmentTests.m;f=m.goal('SH-10207223');p=m.adaptive_target_profile('SH-10207223',f)
   self.assertGreaterEqual(p['goal_planner.goal_search.margin_from_boundary'],.15)
   self.assertGreater(p['goal_planner.goal_search.max_lateral_offset'],0)
   self.assertLessEqual(p['goal_planner.goal_search.max_lateral_offset'],.05)
   self.assertEqual(p['footprint_margin_m'],.15);self.assertFalse(p['execution_authorized'])
  finally:SegmentTests.tearDownClass()

class SweptShiftProposalTests(unittest.TestCase):
 def test_constructor_proposal_cannot_override_safety_or_context(self):
  SegmentTests.setUpClass()
  try:
   m=SegmentTests.m;f=m.goal('SH-10207223');p=m.swept_shift_profile('SH-10207223',f)
   self.assertFalse(p['execution_authorized']);self.assertTrue(p['requires_native_revalidation'])
   self.assertEqual(p['footprint_margin_m'],.15)
   forbidden=('collision','safety','departure','vehicle','drivable')
   self.assertFalse(any(any(word in k for word in forbidden) for k in p if k.startswith('goal_planner.')))
   wrong=dict(f,map_sha256='stale-map')
   with self.assertRaisesRegex(ValueError,'GOAL_CONTEXT_MISMATCH'):m.swept_shift_profile('SH-10207223',wrong)
   wrong=dict(f,candidate_id='another')
   with self.assertRaisesRegex(ValueError,'GOAL_CONTEXT_MISMATCH'):m.swept_shift_profile('SH-10207223',wrong)
  finally:SegmentTests.tearDownClass()

class GeometryWindowTests(unittest.TestCase):
 def test_search_window_uses_remaining_space_without_changing_margins(self):
  SegmentTests.setUpClass()
  try:
   m=SegmentTests.m;cid='SH-10207223';f=m.goal(cid)
   old=m.swept_shift_profile(cid,f);new=m.geometry_window_shift_profile(cid,f)
   offset=old['goal_planner.goal_search.margin_from_boundary']
   self.assertEqual(new['goal_planner.goal_search.margin_from_boundary'],offset)
   self.assertGreater(new['goal_planner.goal_search.max_lateral_offset'],old['goal_planner.goal_search.max_lateral_offset'])
   self.assertLessEqual(new['goal_planner.goal_search.max_lateral_offset'],m.rows[cid[3:]]['min_width_m']-1.896-offset-.15)
   self.assertEqual(new['footprint_margin_m'],.15);self.assertFalse(new['execution_authorized']);self.assertTrue(new['requires_native_revalidation'])
   with self.assertRaisesRegex(ValueError,'GOAL_CONTEXT_MISMATCH'):m.geometry_window_shift_profile(cid,dict(f,map_sha256='changed'))
  finally:SegmentTests.tearDownClass()

class GoalNeighborhoodTests(unittest.TestCase):
 def test_local_search_preserves_boundary_and_requires_native_validation(self):
  SegmentTests.setUpClass()
  try:
   m=SegmentTests.m;cid='SH-10207223';f=m.goal(cid)
   baseline=m.adaptive_target_profile(cid,f);p=m.goal_neighborhood_profile(cid,f)
   self.assertEqual(p['goal_planner.goal_search.margin_from_boundary'],baseline['goal_planner.goal_search.margin_from_boundary'])
   self.assertEqual(p['footprint_margin_m'],.15);self.assertFalse(p['execution_authorized']);self.assertTrue(p['requires_native_revalidation'])
   self.assertEqual(p['goal_planner.goal_search.forward_goal_search_length'],1.)
   self.assertGreaterEqual(p['goal_planner.pull_over.minimum_request_length'],40.)
   self.assertFalse(any('shift_parking' in k or 'lane_departure' in k for k in p))
   for radius in (0,-1,float('nan'),21):
    with self.assertRaises(ValueError):m.goal_neighborhood_profile(cid,f,radius)
   with self.assertRaisesRegex(ValueError,'GOAL_CONTEXT_MISMATCH'):m.goal_neighborhood_profile(cid,dict(f,map_sha256='different'))
  finally:SegmentTests.tearDownClass()
