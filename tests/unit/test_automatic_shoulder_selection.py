import unittest
from types import SimpleNamespace as NS
from pull_over.automatic_selection import native_route_distance,AutomaticShoulderSelector

def p(x,y=0):return {'position':{'x':x,'y':y,'z':0},'orientation':{'x':0,'y':0,'z':0,'w':1}}
def route(ids,start,goal):return {'segments':[{'preferred_primitive':{'id':i}}for i in ids],'start_pose':start,'goal_pose':goal}
class AutoSelectionTests(unittest.TestCase):
 def setUp(self):
  self.graph=NS(lines={1:[(0,0,0),(10,0,0)],2:[(10,0,0),(10,20,0)]},lanelets={1:1,2:2},routing=NS(following=lambda x:[NS(id=2)]if x==1 else []))
  self.selector=object.__new__(AutomaticShoulderSelector);self.selector.limit=None
 def test_native_route_clipped_turn_distance_not_straight_distance(self):
  r=route([1,2],p(3),p(10,15));self.assertAlmostEqual(native_route_distance(r,self.graph,p(3))['route_distance_m'],22)
 def test_old_start_and_wrong_direction_rejected(self):
  with self.assertRaisesRegex(ValueError,'START_MISMATCH'):native_route_distance(route([1],p(1),p(9)),self.graph,p(2))
  wrong=p(2);wrong['orientation'].update(z=1,w=0)
  with self.assertRaisesRegex(ValueError,'DIRECTION'):native_route_distance(route([1],wrong,p(9)),self.graph,wrong)
 def test_lane_change_distance_not_faked(self):
  self.graph.routing.following=lambda _:[]
  with self.assertRaisesRegex(ValueError,'LANE_CHANGE_DISTANCE'):native_route_distance(route([1,2],p(1),p(10,5)),self.graph,p(1))
 def test_route_failures_and_limit_excluded(self):
  self.selector.limit=5;fs={'a':{'segment_id':'s'},'b':{'segment_id':'t'}}
  ranked,rows=self.selector.rank(fs,[{'candidate_id':'a','response':{'status':{'success':True}},'route':route([1],p(1),p(9))},{'candidate_id':'b','response':{'status':{'success':False}}}],self.graph,p(1))
  self.assertFalse(ranked);self.assertEqual(rows[0]['reason'],'MAX_SHOULDER_ROUTE_DISTANCE');self.assertEqual(rows[1]['reason'],'NATIVE_ROUTE_REJECTED')
 def test_planner_failure_falls_through_and_does_not_grant_drive(self):
  ranked=[(5,'a',{}, {'route_distance_m':5}),(9,'b',{}, {'route_distance_m':9})];seen=[]
  def check(cid,r):
   seen.append(cid);return {'status':'PARTIAL'}if cid=='a'else {'status':'STATIC_ROUTE_REPLAY_VALIDATED','outside_map':0,'outside_native':0,'final_shoulder_with_margin015':True}
  x=self.selector.select(ranked,check);self.assertEqual(seen,['a','b']);self.assertEqual(x['candidate_id'],'b');self.assertFalse(x['execution_authorized'])
 def test_no_shoulder_purpose_fallback_no_rightmost_success(self):
  self.assertEqual(self.selector.select([],None)['fallback'],'REQUEST_MINIMUM_RISK_STOP')
  x=self.selector.select([],None,'PICKUP');self.assertEqual(x['fallback'],'DEFER_PASSENGER_REQUEST');self.assertEqual(x['rightmost_lane_stop'],'NOT_APPLICABLE')
 def test_second_goal_keeps_shoulder_identity_and_native_distance(self):
  fs={'SH-1':{'candidate_id':'SH-1','segment_id':'s'},'SH-1__goal1':{'candidate_id':'SH-1','segment_id':'s'}}
  rs=[{'candidate_id':'SH-1','response':{'status':{'success':False}}},{'candidate_id':'SH-1__goal1','response':{'status':{'success':True}},'route':route([1],p(1),p(9))}]
  ranked,rows=self.selector.rank(fs,rs,self.graph,p(1))
  seen=[]
  def check(key,r):
   seen.append(key);return {'status':'STATIC_ROUTE_REPLAY_VALIDATED','outside_map':0,'outside_native':0,'final_shoulder_with_margin015':True}
  result=self.selector.select(ranked,check)
  self.assertEqual(seen,['SH-1__goal1']);self.assertEqual(result['candidate_id'],'SH-1');self.assertEqual(result['request_key'],'SH-1__goal1');self.assertEqual(result['route_distance_m'],8);self.assertFalse(result['execution_authorized'])
 def test_goal_alternatives_keep_actual_start_and_passenger_radius(self):
  self.selector.coverage=[{'lanelet_ids':'["1"]','segment_id':'s','live_success':'False','planner_validated':'False','parking_geometry_found':'True','live_success_candidates':'[]','validated_candidates':'[]'}];self.selector.lanelet_history={}
  def options(*a,**kw):return [{'candidate_id':'SH-1','segment_id':'s','goal_pose':p(x),'start_pose':p(999)}for x in(20,30)]
  self.selector.map=NS(goal_options=options,rows={'1':{'polygon':[(0,-5),(50,-5),(50,5),(0,5)],'geometry_valid':True,'legal_permission':'ALLOWED'}})
  fixtures,_=self.selector.proposals(p(1));self.assertEqual(len(fixtures),2);self.assertTrue(all(f['start_pose']==p(1)and not f['execution_authorized']for f in fixtures.values()))
  fixtures,_=self.selector.proposals(p(1),'PICKUP',(30,0,0),5.)
  self.assertEqual(len(fixtures),1);self.assertEqual(next(iter(fixtures.values()))['goal_pose'],p(30))

class FallbackIntegrationTests(unittest.TestCase):
 def test_existing_weather_stop_intent_and_passenger_deferral(self):
  from pull_over.manager import PullOverManager
  from pull_over.weather_workflow import WeatherWorkflow,WeatherState
  w=WeatherWorkflow('m',(1,2,0),epoch=1);w.weather(True,now=0,safe_to_plan=True,deceleration_cap=.8)
  self.assertEqual(w.state,WeatherState.PLANNING)
  x=PullOverManager.handle_no_automatic_shoulder({'result':'NO_AVAILABLE_SHOULDER'},purpose='WEATHER',weather_workflow=w)
  self.assertEqual(w.state,WeatherState.FALLBACK);self.assertEqual(x['intent'],'MINIMUM_RISK_STOP')
  self.assertEqual(PullOverManager.handle_no_automatic_shoulder({'result':'NO_AVAILABLE_SHOULDER'},purpose='PICKUP')['intent'],'DEFER_PASSENGER_REQUEST')

class LaneletEvidenceTests(unittest.TestCase):
 def test_success_is_not_inherited_by_other_lanelets_in_segment(self):
  s=object.__new__(AutomaticShoulderSelector);s.lanelet_history={};s.map=NS(rows={'1':{'geometry_valid':True},'2':{'geometry_valid':True}})
  segment={'live_success_candidates':'["SH-1"]','validated_candidates':'["SH-1"]'}
  self.assertEqual(s.historical_state(segment,'1'),'LIVE_VALIDATED')
  self.assertEqual(s.historical_state(segment,'2'),'GEOMETRY_VALID')
 def test_new_lanelet_evidence_does_not_grant_current_planner_or_drive(self):
  s=object.__new__(AutomaticShoulderSelector);s.lanelet_history={'2':{'support_state':'PLANNER_VALIDATED'}};s.map=NS(rows={'2':{'geometry_valid':True}})
  self.assertEqual(s.historical_state({'live_success_candidates':'[]','validated_candidates':'[]'},'2'),'PLANNER_VALIDATED')
  result=s.select([(10,'SH-2',{}, {'route_distance_m':10})],lambda *_:{'status':'PARTIAL'})
  self.assertEqual(result['result'],'NO_AVAILABLE_SHOULDER');self.assertFalse(result['execution_authorized'])
