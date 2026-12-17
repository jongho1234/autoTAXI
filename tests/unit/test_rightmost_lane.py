import math,unittest
from types import SimpleNamespace as S
from pull_over.rightmost_lane import RightmostLaneDetector
from pull_over.manager import PullOverManager
from pull_over.lane_change_adapter import LaneChangeAdapter

class RightmostTests(unittest.TestCase):
 def setUp(self):
  def lane(i,y):return S(id=i,leftBound=[S(x=0,y=y+2),S(x=100,y=y+2)],rightBound=[S(x=0,y=y-2),S(x=100,y=y-2)])
  self.g=S(lanelets={1:lane(1,4),2:lane(2,0)},lines={1:[(0,4,0),(100,4,0)],2:[(0,0,0),(100,0,0)]},routing=S(right=lambda l:None if l.id==2 else lane(2,0),adjacentRight=lambda l:None))
  self.d=RightmostLaneDetector(self.g)
 def test_rightmost_and_forward_goal(self):
  self.assertTrue(self.d.detect((20,0,0))['already_rightmost'])
  self.assertEqual(self.d.stop_goal((20,0,0),.5)['goal_pose'],[30.,0.,0.])
  self.assertEqual(self.d.detect((20,4,0))['right_chain'],[1,2])
 def test_invalid_braking_parameters_rejected(self):
  for kw in ({'deceleration':float('nan')},{'deceleration':0},{'minimum_distance':-1}):
   with self.assertRaises(ValueError):self.d.stop_goal((20,0,0),1,**kw)
 def test_heading_and_boundary_and_short_lane_rejected(self):
  for p in [(20,0,math.pi),(20,2,0),(99,0,0)]:
   with self.assertRaises(ValueError):self.d.stop_goal(p,0)
 def prepare(self,selection,purpose='WEATHER',pose=(20,0,0)):
  return PullOverManager.prepare_automatic_stop(selection,detector=self.d,purpose=purpose,request_id='r',mission_id='m',pose=pose,speed=0,epoch=1,now=10,pose_observed_at=10)
 def test_shoulder_priority_and_passenger_exclusion(self):
  self.assertEqual(self.prepare({'result':'SHOULDER_PLAN_SELECTED'})['stop_strategy'],'SHOULDER_STOP')
  self.assertEqual(self.prepare({'result':'NO_AVAILABLE_SHOULDER'},'PICKUP')['fallback'],'DEFER_PASSENGER_REQUEST')
 def test_missing_executor_does_not_move_or_fake_completion(self):
  p=self.prepare({'result':'NO_AVAILABLE_SHOULDER'},pose=(20,4,0))
  self.assertEqual(p['state'],'LANE_CHANGE_NOT_AVAILABLE');self.assertFalse(p['execution_authorized'])
 def test_completion_requires_actual_pose_and_epoch_and_id(self):
  sent=[];a=LaneChangeAdapter(sent.append);p=a.request('r','m',2,1,10)
  e={k:p[k] for k in ('request_id','mission_id','target_lanelet','epoch')};e['state']='ACCEPTED'
  a.update(e,epoch=1,now=10.1,pose=(20,4,0),pose_observed_at=10.1,detector=self.d)
  e['state']='COMPLETED'
  r=a.update(e,epoch=1,now=10.2,pose=(20,4,0),pose_observed_at=10.2,detector=self.d)
  self.assertEqual(r['state'],'AWAITING_ACTUAL_TARGET_LANE')
  r=a.update(e,epoch=1,now=10.3,pose=(20,0,0),pose_observed_at=10.3,detector=self.d)
  self.assertEqual(r['state'],'COMPLETED');self.assertFalse(r['execution_authorized'])
  with self.assertRaises(ValueError):a.request('r','m',2,1,11)
  a.request('r2','m',2,1,11)
  self.assertEqual(a.update(e,epoch=2,now=11.1,pose=(20,0,0),pose_observed_at=11.1,detector=self.d)['state'],'CANCELLED')
 def test_solid_boundary_not_misidentified_as_rightmost(self):
  self.g.routing.right=lambda l:None
  self.g.routing.adjacentRight=lambda l:self.g.lanelets[2] if l.id==1 else None
  self.assertFalse(self.d.detect((20,4,0))['already_rightmost'])
  self.assertEqual(self.prepare({'result':'NO_AVAILABLE_SHOULDER'},pose=(20,4,0))['reason'],'NO_LEGAL_RIGHT_LANE_CHANGE')

 def test_team_contract_and_cancel_response(self):
  sent=[];a=LaneChangeAdapter(sent.append)
  p=a.request('new','m',2,1,10,current_lanelet=1)
  self.assertEqual(sent[0]['direction'],'RIGHT')
  self.assertEqual(sent[0]['purpose'],'RIGHTMOST_LANE_STOP')
  self.assertEqual(sent[0]['current_lanelet'],1)
  e={k:p[k] for k in ('request_id','mission_id','target_lanelet','epoch')}
  for state in ('REQUEST_ACCEPTED','IN_PROGRESS','CANCELLED'):
   e['state']=state
   r=a.update(e,epoch=1,now=10.2,pose=(20,4,0),pose_observed_at=10.2,detector=self.d)
   self.assertEqual(r['state'],state)
  self.assertIsNone(a.pending)

 def test_scene_rejected_near_goal_searches_forward_without_reducing_margin(self):
  attempted=[]
  def scene(p):
   attempted.append(p)
   if p[0]<34:raise ValueError('JUNCTION_OR_CROSSWALK_TOO_CLOSE')
   return {'junction_distance_m':20}
  p=PullOverManager.prepare_automatic_stop({'result':'NO_AVAILABLE_SHOULDER'},detector=self.d,purpose='WEATHER',request_id='scene',mission_id='m',pose=(20,0,0),speed=.5,epoch=1,now=10,pose_observed_at=10,goal_validator=scene)
  self.assertEqual(p['plan']['goal_pose'],[34.,0.,0.])
  self.assertEqual(len(attempted),3)
  self.assertEqual(p['plan']['footprint_margin_m'],.15)

 def test_moving_native_minimum_is_kept_not_reduced(self):
  p=PullOverManager.prepare_automatic_stop({'result':'NO_AVAILABLE_SHOULDER'},detector=self.d,purpose='WEATHER',request_id='native-min',mission_id='m',pose=(20,0,0),speed=.5,epoch=1,now=10,pose_observed_at=10,minimum_stop_distance=32.)
  self.assertEqual(p['plan']['goal_pose'],[52.,0.,0.])
  self.assertFalse(p['execution_authorized'])
