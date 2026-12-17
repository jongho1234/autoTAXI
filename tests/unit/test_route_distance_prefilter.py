import unittest
from pull_over.automatic_selection import route_distance_prefilter

def pose(x,y):return {'position':{'x':x,'y':y,'z':0},'orientation':{'x':0,'y':0,'z':0,'w':1}}
class MovingPrefilterTests(unittest.TestCase):
 def test_lower_bound_only_and_live_start(self):
  fs={'far':{'candidate_id':'far','goal_pose':pose(8,0),'start_pose':pose(99,99)},'near':{'candidate_id':'near','goal_pose':pose(3,4),'start_pose':pose(99,99)}}
  kept,rows=route_distance_prefilter(fs,pose(0,0),5)
  self.assertEqual(list(kept),['near']);self.assertEqual(kept['near']['start_pose'],pose(0,0))
  self.assertTrue(rows[1]['requires_native_route'])
  self.assertNotIn('route_distance_m',rows[1])
  self.assertEqual(fs['near']['start_pose'],pose(99,99))
  kept,_=route_distance_prefilter(fs,pose(9,0),5)
  self.assertEqual(list(kept),['far'])
 def test_invalid_limit_rejected(self):
  for limit in (0,-1,float('nan'),float('inf')):
   with self.assertRaises(ValueError):route_distance_prefilter({},pose(0,0),limit)
