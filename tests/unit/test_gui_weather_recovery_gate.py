import tempfile, unittest, sys
from pathlib import Path
sys.path[:0]=[str(Path(__file__).resolve().parents[2]/'scripts/run'),str(Path(__file__).resolve().parents[2]/'src')]
from drive_stop_coordinator import Coordinator
from pull_over.weather_execution import WeatherTransactions

class GateTests(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
  self.co=Coordinator(self.tmp.name);self.tx=WeatherTransactions(self.co,'mission',[1.,2.,0.])
  with self.co.locked() as s:
   s.update(epoch=4,state='HOLD',confirmed=True,pending={},last_stop_source={'epoch':4,'source':'weather_workflow'},weather_mission={'mission_id':'mission','destination':[1.,2.,0.],'phase':'WEATHER_HOLD'})
   self.co.write(s)
 def check(self,**changes):
  values=dict(weather_clear=True,simulation_advancing=True,observations_fresh=True,route_valid=True,obstacles_clear=True);values.update(changes)
  return self.tx.authorize_gui_recovery(4,**values)
 def test_requires_route_regeneration(self):self.assertTrue(self.check()['route_regeneration_required'])
 def test_stale_and_paused_block(self):
  for condition in ('weather_clear','simulation_advancing','observations_fresh','route_valid','obstacles_clear'):
   with self.assertRaises(RuntimeError):self.check(**{condition:False})
 def test_user_stop_or_passenger_hold_block(self):
  for update in ({'last_stop_source':{'epoch':4,'source':'user_or_unspecified'}},{'passenger_mission':{'holds':['BOARDING']}}):
   with self.co.locked() as s:s.update(update);self.co.write(s)
   with self.assertRaises(RuntimeError):self.check()
   with self.co.locked() as s:s.update(last_stop_source={'epoch':4,'source':'weather_workflow'},passenger_mission={});self.co.write(s)
 def test_route_request_is_journaled_and_duplicate_rejected(self):
  sent=[]
  kwargs=dict(weather_clear=True,simulation_advancing=True,observations_fresh=True,route_valid=True,obstacles_clear=True)
  token,result=self.tx.gui_recovery_route(lambda:sent.append('route') or 'future',4,**kwargs)
  self.assertEqual(result,'future');self.assertEqual(sent,['route'])
  self.assertEqual(self.co.snapshot()['weather_route_pending']['id'],token)
  with self.assertRaises(RuntimeError):self.tx.gui_recovery_route(lambda:sent.append('duplicate'),4,**kwargs)
  self.assertEqual(sent,['route'])
 def test_route_request_blocked_after_user_stop(self):
  self.co.fail('user STOP')
  sent=[]
  with self.assertRaises(RuntimeError):
   self.tx.gui_recovery_route(lambda:sent.append('route'),4,weather_clear=True,simulation_advancing=True,observations_fresh=True,route_valid=True,obstacles_clear=True)
  self.assertEqual(sent,[])
 def test_native_arrival_requires_verified_adoption(self):
  with self.co.locked() as s:s['last_stop_source']={'epoch':4,'source':'route_arrival'};self.co.write(s)
  with self.assertRaises(RuntimeError):self.check()
  self.assertEqual(self.tx.arrival_stop_epoch(3,True),4)
  self.assertTrue(self.check()['route_regeneration_required'])
  with self.co.locked() as s:s['last_stop_source']={'epoch':4,'source':'user_or_unspecified'};self.co.write(s)
  with self.assertRaises(RuntimeError):self.check()
 def test_stale_owned_stop_never_submits(self):
  sent=[]
  with self.assertRaises(RuntimeError):self.co.submit('stop',lambda:sent.append('sent'),ticket=3,source='weather_workflow')
  self.assertEqual(sent,[]);self.assertEqual(self.co.ticket(),4)
 def test_user_stop_remains_unconditional(self):
  sent=[];ident,_=self.co.submit('stop',lambda:sent.append('sent'),source='user_or_unspecified')
  self.assertEqual(sent,['sent']);self.assertEqual(self.co.ticket(),5)
if __name__=='__main__':unittest.main()
