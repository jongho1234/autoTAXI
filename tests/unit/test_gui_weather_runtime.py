import json,sys,tempfile,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock,patch
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'scripts/run'))
from gui_weather_runtime import GuiWeatherRuntime
class RuntimeTests(unittest.TestCase):
 def setUp(self):
  self.t=tempfile.TemporaryDirectory();self.addCleanup(self.t.cleanup);self.root=Path(self.t.name)
  (self.root/'mode-coordinator.enabled').write_text(json.dumps({'scope':'interactive_gui'}))
  self.state=dict(epoch=9,state='DRIVING',pending={})
  self.m=SimpleNamespace(log_dir=self.root,mode_coordinator=SimpleNamespace(snapshot=lambda:self.state),count_publishers=lambda _:1,log=Mock())
  self.runtime=GuiWeatherRuntime(self.m)
 def test_rain_event_launches_real_executor_once(self):
  with patch('coordinator_deployment.verify_permit',return_value=True),patch('gui_weather_runtime.subprocess.Popen') as start:
   start.return_value.poll.return_value=None
   self.assertTrue(self.runtime.tick(True));self.assertTrue(self.runtime.tick(True))
   self.assertEqual(start.call_count,1)
   self.assertIn('/project/scripts/run/gui_weather_executor.py',start.call_args.args[0])
 def test_stopped_vehicle_and_passenger_hold_do_not_auto_depart(self):
  for update in ({'state':'HOLD'},{'drive_inhibit':{'reason':'user STOP'}},{'passenger_mission':{'holds':['BOARDING']}},{'pending':{'request':{}}}):
   old=dict(self.state);self.state.update(update)
   with patch('gui_weather_runtime.subprocess.Popen') as start:
    self.runtime.tick(True);start.assert_not_called()
   self.state=old
 def test_dry_event_does_not_start_executor(self):
  with patch('gui_weather_runtime.subprocess.Popen') as start:self.runtime.tick(False);start.assert_not_called()
 def test_unverified_drive_cannot_start_weather_motion(self):
  with patch('coordinator_deployment.verify_permit',return_value=False),patch('gui_weather_runtime.subprocess.Popen') as start:
   self.runtime.tick(True);start.assert_not_called()
 def test_control_fault_latch_stops_normal_mission_without_retry(self):
  (self.root/'gui-weather-execution-blocked.json').write_text('{}')
  self.m.change_stop=Mock()
  with patch.dict(sys.modules,{'autoware_adapi_v1_msgs.srv':SimpleNamespace(ChangeOperationMode=Mock())}),patch('gui_weather_runtime.subprocess.Popen') as start:
   self.runtime.tick(True);start.assert_not_called()
  self.m.change_stop.call_async.assert_called_once()
if __name__=='__main__':unittest.main()
