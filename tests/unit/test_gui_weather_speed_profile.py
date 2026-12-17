import sys,tempfile,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock,patch
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'scripts/run'))
from gui_weather_executor import Executor
from drive_stop_coordinator import Coordinator
from pull_over.weather_execution import WeatherTransactions
class Done:
 def __init__(self,value):self.value=value
 def done(self):return True
 def result(self):return self.value
class NativeParams:
 def __init__(self):self.values={'max_vel':16.666666666666668,'engage_acceleration':.3,'engage_velocity':.5,'normal.max_acc':1.,'normal.max_jerk':1.};self.writes=0
 def create_client(self,typ,path):
  def call(req):
   if hasattr(req,'names'):return Done(SimpleNamespace(values=[SimpleNamespace(double_value=self.values[k])for k in req.names]))
   self.writes+=1
   for p in req.parameters:self.values[p.name]=p.value.double_value
   return Done(SimpleNamespace(result=SimpleNamespace(successful=True)))
  return SimpleNamespace(wait_for_service=lambda **kw:True,call_async=call)
 def destroy_client(self,_):pass
class ProfileTests(unittest.TestCase):
 def setUp(self):
  self.t=tempfile.TemporaryDirectory();self.addCleanup(self.t.cleanup);self.e=Executor.__new__(Executor)
  self.e.n=NativeParams();self.e.co=Coordinator(self.t.name);self.e.co.confirm_hold(True);self.e.epoch=0;self.e.mission='m';self.e.out=Path(self.t.name);self.e.original_speed_settings=None;self.e.stop_strategy=None;self.e.original_native_route=None;self.e.event=Mock();self.e.tx=WeatherTransactions(self.e.co,'m',[1,2,0]);self.e.tx.start(0)
 def test_all_native_settings_restore_exactly(self):
  # speed_profile no longer overrides max_vel (see its docstring); it lowers engage_velocity instead.
  before=dict(self.e.n.values);self.e.speed_profile();self.assertEqual(self.e.n.values['max_vel'],before['max_vel']);self.assertEqual(self.e.n.values['engage_velocity'],.25);self.assertEqual(self.e.n.values['engage_acceleration'],.5);self.assertEqual(self.e.n.values['normal.max_acc'],.5);self.assertEqual(self.e.n.values['normal.max_jerk'],.5);self.e.speed_profile(restore=True);self.assertEqual(self.e.n.values,before);self.assertEqual(self.e.co.snapshot()['state'],'HOLD')
 def test_moving_state_never_mutates_parameters(self):
  with self.e.co.locked() as s:s['state']='DRIVING';self.e.co.write(s)
  with self.assertRaises(RuntimeError):self.e.speed_profile()
  self.assertEqual(self.e.n.writes,0)
 def test_wait_never_uses_stale_samples_for_predicate(self):
  samples=iter([False,False,True]);self.e.pump=lambda:setattr(self.e,'observations_fresh',next(samples));predicate=Mock(return_value=True)
  self.e.wait(predicate,1);predicate.assert_called_once()
 def test_recovery_requests_original_route_after_old_path_cleared(self):
  from nav_msgs.msg import Odometry
  from autoware_perception_msgs.msg import PredictedObjects
  from builtin_interfaces.msg import Time
  with self.e.co.locked() as s:
   s['weather_mission']['phase']='WEATHER_HOLD';s['last_stop_source']={'epoch':0,'source':'weather_workflow'};self.e.co.write(s)
  self.e.context={'valid':True};self.e.observations_fresh=True;self.e.physical={'sim_time':100.};self.e.clear_weather=lambda:True
  self.e.recovery_profile=Mock()
  odom=Odometry();odom.pose.pose.orientation.w=1.
  self.e.obs={'odom':(odom,0),'objects':(PredictedObjects(),0)} # no previous Path
  self.e.n.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(to_msg=Time))
  sent=[];self.e.route=SimpleNamespace(wait_for_service=lambda **kw:True,call_async=lambda req:sent.append(req) or Done(SimpleNamespace(status=SimpleNamespace(success=True,message=''))))
  self.e.wait=lambda predicate,seconds:predicate()
  goal={'position':{'x':1.,'y':2.,'z':0.},'orientation':{'x':0.,'y':0.,'z':0.,'w':1.}}
  with patch('gui_weather_executor.scene_clear',return_value=(True,[])):
   self.e.set_route(goal,resume=True)
  self.assertEqual(len(sent),1);self.assertEqual(sent[0].goal_pose.position.x,1.)
  self.assertFalse(self.e.co.snapshot().get('weather_route_pending'))
  self.e.recovery_profile.assert_called_once_with()
if __name__=='__main__':unittest.main()
