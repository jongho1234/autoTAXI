import sys,unittest,tempfile,json
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'scripts/run'))
from pull_over.weather_workflow import WeatherWorkflow,WeatherState,Readiness
from drive_stop_coordinator import Coordinator
from simulation_pause_barrier import record_unconfirmed_pause
class WeatherRightmostTests(unittest.TestCase):
 def test_rightmost_hold_and_user_stop_resume_priority(self):
  w=WeatherWorkflow('m',(1,2,0),epoch=4);w.weather(True,now=0,deceleration_cap=.6)
  goal=(10,0,0);e=Readiness(w.context,'route',True,True,True,True,True,0,goal)
  p=dict(result='RIGHTMOST_LANE_STOP',state='VALIDATE_STOP_ROUTE',plan=dict(goal_pose=goal),detection=dict(target_lanelet=2))
  self.assertTrue(w.rightmost_planning_result(p,e,context=w.context,now=.1,pending_requests=0,normal_mission_suspended=True,route_replacement_confirmed=True,actual_target_lane_confirmed=True))
  kw=dict(context=w.context,epoch=4,pending_requests=0,coordinator_hold=True,mode_stop=True,telemetry_fresh=True,ros_speed=0,carla_speed=0,position_drift=0,stable_seconds=2,inside_selected_shoulder=False)
  self.assertFalse(w.observe_hold(**kw))
  self.assertTrue(w.observe_hold(**kw,inside_selected_rightmost_lane=True))
  self.assertEqual(w.state,WeatherState.HOLD);self.assertEqual(w.destination,(1,2,0))
  w.user_stop(epoch=5);w.weather(False,now=1)
  self.assertFalse(w.recover(e,now=10,pending_requests=0,coordinator_hold=True,epoch=5))
 def test_pause_revokes_admission_without_discarding_pending(self):
  with tempfile.TemporaryDirectory()as d:
   c=Coordinator(d)
   with c.locked()as s:
    s.update(state='DRIVING',confirmed=False,pending={'old':{'kind':'drive','epoch':0}});c.write(s)
   Path(d,'mode-coordinator.enabled').write_text('{}')
   s=record_unconfirmed_pause(d,'test')
   self.assertEqual(s['state'],'ERROR');self.assertFalse(s['confirmed']);self.assertIn('old',s['pending'])
   self.assertFalse(Path(d,'mode-coordinator.enabled').exists())
   with self.assertRaises(RuntimeError):c.submit('drive',lambda:None,ticket=s['epoch'],explicit=True)
