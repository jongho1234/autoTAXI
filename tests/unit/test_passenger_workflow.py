import tempfile,unittest
from drive_stop_coordinator import Coordinator
from pull_over.passenger_workflow import PassengerWorkflow
from pull_over.manager import Candidate,PullOverManager,Request,RequestType
class PassengerTests(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup);self.c=Coordinator(self.tmp.name)
  with self.c.locked()as s:s.update(confirmed=True,last_stop_ok=True,final_stop=True);self.c.write(s)
  self.w=PassengerWorkflow(self.c);self.r=dict(mission_id='m',request_id='r',request_type='PICKUP',target_pose=[194.,10.5,3.12],next_destination=[175.,5.8586,3.12]);self.m=self.w.request(self.r);self.e=self.m['epoch'];self.w.weather(True)
 def boarded_hold(self):
  with self.c.locked()as s:s['passenger_mission']['phase']='PICKUP_MOVING';s['passenger_mission']['holds']=[];self.c.write(s)
  self.w.arrived(self.e,physical_confirmed=True,inside_shoulder=True)
 def event(self):return dict(mission_id='m',request_id='r',event_id='board1',event='BOARDING_COMPLETE')
 def test_duplicate_request_no_epoch_change(self):
  self.assertEqual(self.w.request(self.r)['epoch'],self.e)
  with self.assertRaises(ValueError):self.w.request(dict(self.r,target_pose=[1,2,3]))
 def test_old_request_does_not_restart_after_another_mission(self):
  self.w.close();new=dict(self.r,mission_id='next',request_id='next-r');self.w.request(new);self.w.close()
  with self.assertRaises(ValueError):self.w.request(self.r)
 def test_old_executor_cannot_close_or_clear_new_mission_hold(self):
  self.w.close();other=PassengerWorkflow(self.c)
  other.request(dict(self.r,mission_id='next',request_id='next-r'));other.weather(False)
  self.w.weather(True);self.w.close(completed=True)
  self.assertEqual(other.snapshot()['phase'],'PLANNING')
  self.assertIn('WEATHER',other.snapshot()['holds'])
  self.assertEqual(self.c.snapshot()['drive_inhibit']['mission_id'],'next')
 def test_no_fake_arrival(self):
  with self.assertRaises(RuntimeError):self.w.arrived(self.e,physical_confirmed=False,inside_shoulder=True)
 def test_boarding_blocks_common_drive_and_weather_clear(self):
  self.boarded_hold();self.w.weather(False);self.w.weather(True)
  self.assertIn('BOARDING',self.w.snapshot()['holds'])
  with self.assertRaises(RuntimeError):self.c.submit('drive',lambda:None,self.e,True)
 def test_boarding_done_during_rain_waits(self):
  self.boarded_hold();self.w.weather(False);self.w.completion_event(self.event(),self.e)
  self.assertFalse(self.w.departure_ready(self.e));self.w.weather(True);self.assertTrue(self.w.departure_ready(self.e))
 def test_duplicate_completion_and_wrong_mission(self):
  self.boarded_hold();self.assertEqual(self.w.completion_event(self.event(),self.e),'ACCEPTED');self.assertEqual(self.w.completion_event(self.event(),self.e),'DUPLICATE')
  with self.assertRaises(ValueError):self.w.completion_event(dict(self.event(),mission_id='old'),self.e)
 def test_user_stop_revokes_event_and_resume(self):
  self.boarded_hold();self.c.submit('stop',lambda:None,source='user')
  with self.assertRaises(RuntimeError):self.w.completion_event(self.event(),self.e)
  with self.assertRaises(RuntimeError):self.w.departure_ready(self.e)
 def test_unknown_weather_blocks_departure(self):
  self.boarded_hold();self.w.completion_event(self.event(),self.e);self.w.weather(True,fresh=False);self.assertFalse(self.w.departure_ready(self.e))
 def test_no_completion_before_stop(self):
  with self.assertRaises(RuntimeError):self.w.completion_event(self.event(),self.e)
 def admission(self):
  self.c.fail('formal preflight')
  ident,_=self.c.submit('stop',lambda:None);self.c.complete(ident,True);self.c.confirm_hold(True)
  return dict(epoch=self.c.ticket(),passenger_scenario=dict(mission_id='m',request_id='r',kind='pickup'))
 def test_only_exact_formal_stop_pair_releases_hold(self):
  receipt=self.admission();self.assertEqual(self.w.release_admitted_drive(self.e,receipt),self.e+2)
  self.assertNotIn('drive_inhibit',self.c.snapshot())
  with self.assertRaises(RuntimeError):self.w.release_admitted_drive(self.e,receipt)
 def test_concurrent_stop_or_rain_during_admission_blocks_release(self):
  receipt=self.admission();self.w.weather(False)
  with self.assertRaises(RuntimeError):self.w.release_admitted_drive(self.e,receipt)
  self.w.weather(True);self.c.submit('stop',lambda:None,source='user')
  with self.assertRaises(RuntimeError):self.w.release_admitted_drive(self.e,receipt)
 def test_dropoff_completion_never_departure(self):
  with self.c.locked()as s:s['passenger_mission']['request']['request_type']='DROPOFF';s['passenger_mission']['phase']='PICKUP_MOVING';self.c.write(s)
  self.w.arrived(self.e,physical_confirmed=True,inside_shoulder=True)
  self.assertEqual(self.w.snapshot()['phase'],'ALIGHTING_HOLD')
  self.w.completion_event(dict(self.event(),event='ALIGHTING_COMPLETE'),self.e)
  self.assertEqual(self.w.snapshot()['phase'],'COMPLETED');self.assertFalse(self.w.departure_ready(self.e))
 def test_production_unknown_regulation_stays_rejected(self):
  c=Candidate('c','1',('2',),1,2,0,3.5,40,6,-3,junction_distance=30,footprint_clear=True,approach_valid=True)
  r=Request('r',RequestType.PASSENGER_PICKUP,(1,2),10)
  self.assertEqual(PullOverManager([c]).prepare(r)['reason'],'REGULATION_UNKNOWN')
  from dataclasses import replace
  test=replace(r,controlled_test_site='c')
  self.assertEqual(PullOverManager([c]).prepare(test)['reason'],'REGULATION_UNKNOWN')
  out=PullOverManager([c],test_site_ids=['c']).prepare(test)
  self.assertEqual(out['regulation'],'UNKNOWN');self.assertFalse(out['automatic_site_search_validated'])
 def test_known_prohibition_not_overridden_by_test_site(self):
  c=Candidate('c','1',('2',),1,2,0,3.5,40,6,-3,junction_distance=30,legal_permission=False)
  r=Request('r',RequestType.PASSENGER_PICKUP,(1,2),10,controlled_test_site='c')
  self.assertEqual(PullOverManager([c],test_site_ids=['c']).prepare(r)['result'],'PULL_OVER_UNAVAILABLE')
if __name__=='__main__':unittest.main()
