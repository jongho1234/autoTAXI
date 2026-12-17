import copy,unittest
from types import SimpleNamespace as S
from pull_over.rightmost_lane import RightmostLaneDetector
from pull_over.rightmost_validation import validate_rightmost_resume_scope

def pose(x,y=0):return S(position=S(x=x,y=y),orientation=S(x=0,y=0,z=0,w=1))
class ResumeScopeTests(unittest.TestCase):
 def setUp(self):
  lane=S(id=2,leftBound=[S(x=0,y=2),S(x=100,y=2)],rightBound=[S(x=0,y=-2),S(x=100,y=-2)])
  self.det=RightmostLaneDetector(S(lanelets={2:lane},lines={2:[(0,0,0),(100,0,0)]},routing=S(right=lambda l:None,adjacentRight=lambda l:None)))
  self.s=dict(epoch=4,state='HOLD',confirmed=True,final_stop=True,last_stop_ok=True,pending={},weather_mission=dict(mission_id='m',epoch=4,phase='WEATHER_HOLD',stop_strategy='RIGHTMOST_LANE_STOP',destination=[24.5,0,0],rightmost_stop_evidence=dict(ego_id=5,lanelet=2,rear=[20,0,0],body_margin015=True,stationary_sim_seconds=2.,hold_sim_seconds=5.)))
 def validate(self,s=None,goal=None,actor=5):return validate_rightmost_resume_scope(s or self.s,'m',4,pose(20),goal or pose(24.5),self.det,actor)
 def test_short_stationary_same_lane_original_goal(self):
  r=self.validate();self.assertEqual(r['remaining_distance_m'],4.5);self.assertFalse(r['moving_reroute_policy_changed'])
 def test_user_stop_pause_pending_and_passenger_hold_block(self):
  for changes in [dict(epoch=5),dict(state='ERROR'),dict(confirmed=False),dict(pending={'x':{}}),dict(drive_inhibit={'reason':'STOP'}),dict(passenger_mission={'holds':['BOARDING']}),dict(passenger_mission={'holds':['ALIGHTING']}),dict(weather_route_pending={'id':'old'}),dict(passenger_route_pending={'id':'old'})]:
   s=copy.deepcopy(self.s);s.update(changes)
   with self.assertRaises(ValueError):self.validate(s)
 def test_destination_or_actor_changed_or_hold_evidence_missing(self):
  with self.assertRaises(ValueError):self.validate(goal=pose(25))
  with self.assertRaises(ValueError):self.validate(actor=6)
  for key,val in [('hold_sim_seconds',4.9),('stationary_sim_seconds',1.9),('body_margin015',False),('rear',[19,0,0])]:
   s=copy.deepcopy(self.s);s['weather_mission']['rightmost_stop_evidence'][key]=val
   with self.assertRaises(ValueError):self.validate(s)
 def test_behind_or_arrival_proximity_goal_is_not_new_drive(self):
  for x in (19,21.5):
   s=copy.deepcopy(self.s);s['weather_mission']['destination']=[x,0,0]
   with self.assertRaises(ValueError):self.validate(s,pose(x))
