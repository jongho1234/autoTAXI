import tempfile,unittest
from drive_stop_coordinator import Coordinator
from pull_over.weather_execution import WeatherTransactions
from odd_monitor.weather import weather_reasons

class Transactions(unittest.TestCase):
 def test_stop_supersedes_inflight_route_without_resuming(self):
  with tempfile.TemporaryDirectory()as d:
   c=Coordinator(d);c.confirm_hold(True);t=WeatherTransactions(c,'m',[1,2,0]);t.start(0)
   ident,_=c.submit('drive',lambda:None,0,True);c.complete(ident,True);t.suspend(0)
   r,_=t.route(lambda:None,0,[3,4,0]);stop,_=c.submit('stop',lambda:None);c.complete(stop,True)
   with self.assertRaises(RuntimeError):t.route_done(r,0,True)
   self.assertEqual(c.snapshot()['state'],'STOPPING');self.assertFalse(c.snapshot().get('weather_route_pending'))
 def test_uncertain_route_is_never_retried(self):
  with tempfile.TemporaryDirectory()as d:
   c=Coordinator(d);c.confirm_hold(True);t=WeatherTransactions(c,'m',[1,2,0]);t.start(0)
   i,_=c.submit('drive',lambda:None,0,True);c.complete(i,True);t.suspend(0)
   with self.assertRaises(ZeroDivisionError):t.route(lambda:1/0,0,[3,4,0])
   with self.assertRaises(RuntimeError):t.route(lambda:None,0,[3,4,0])
   self.assertTrue(c.snapshot()['weather_route_pending'])
 def test_resume_exact_original_destination_only(self):
  with tempfile.TemporaryDirectory()as d:
   c=Coordinator(d);c.confirm_hold(True);t=WeatherTransactions(c,'m',[1,2,0]);t.start(0)
   with self.assertRaises(RuntimeError):t.route(lambda:None,0,[8,9,0],True)
   token,_=t.route(lambda:None,0,[1,2,0],True);self.assertTrue(t.route_done(token,0,True))
 def test_weather_threshold_preserved(self):
  limits=dict(min_sun_altitude_deg=10,max_cloudiness=20,max_precipitation=0,max_wetness=0,max_fog_density=5)
  obs=dict(sun_altitude_deg=45,cloudiness=5,precipitation=0,wetness=0,fog_density=2)
  self.assertEqual(weather_reasons(obs,limits),[])
  obs.update(cloudiness=80,precipitation=60,wetness=80)
  self.assertEqual({r['code']for r in weather_reasons(obs,limits)},{'WEATHER_CLOUDINESS','WEATHER_PRECIPITATION','WEATHER_WETNESS'})
if __name__=='__main__':unittest.main()

class SceneGeometry(unittest.TestCase):
 def obj(self):
  return {'header':{'frame_id':'map'},'objects':[{'shape':{'type':0,'dimensions':{'x':1.,'y':1.}},'kinematics':{'initial_pose_with_covariance':{'pose':{'position':{'x':30.,'y':0.}}},'predicted_paths':[{'path':[{'position':{'x':30.,'y':0.}}]}]}}]}
 def test_remote_object_is_not_path_collision(self):
  from pull_over.weather_execution import scene_clear
  self.assertTrue(scene_clear(self.obj(),[(0.,0.),(10.,0.)])[0])
 def test_crossing_predicted_segment_blocks_even_when_endpoints_clear(self):
  from pull_over.weather_execution import scene_clear
  obj=self.obj();obj['objects'][0]['kinematics']['predicted_paths'][0]['path']=[{'position':{'x':5.,'y':20.}},{'position':{'x':5.,'y':-20.}}]
  self.assertFalse(scene_clear(obj,[(0.,0.),(10.,0.)])[0])
 def test_two_point_hull_enclosed_without_ignoring_object(self):
  from pull_over.weather_execution import scene_clear
  obj=self.obj();obj['objects'][0]['shape']={'type':2,'dimensions':{'x':0,'y':0},'footprint':{'points':[{'x':-1.,'y':0.},{'x':1.,'y':0.}]}}
  self.assertTrue(scene_clear(obj,[(0.,0.),(10.,0.)])[0])
  self.assertFalse(scene_clear(obj,[(20.,0.),(30.,0.)])[0])
  obj['objects'][0]['shape']['footprint']['points']=[]
  with self.assertRaises(ValueError):scene_clear(obj,[(0.,0.),(10.,0.)])

class StopOwnership(unittest.TestCase):
 def test_arrival_stop_adopted_but_user_stop_never_adopted(self):
  for source,allowed in [('route_arrival',True),('hold_supervisor',True),(None,False),('weather_workflow',False),('passenger_hold',False)]:
   with tempfile.TemporaryDirectory()as d:
    c=Coordinator(d);c.confirm_hold(True);t=WeatherTransactions(c,'m',[1,2,0]);t.start(0)
    ident,_=c.submit('stop',lambda:None,source=source);c.complete(ident,True)
    if allowed:self.assertEqual(t.arrival_stop_epoch(0,True),1)
    else:
     with self.assertRaises(RuntimeError):t.arrival_stop_epoch(0,True)
 def test_user_stop_then_arrival_is_not_swallowed(self):
  with tempfile.TemporaryDirectory()as d:
   c=Coordinator(d);c.confirm_hold(True);t=WeatherTransactions(c,'m',[1,2,0]);t.start(0)
   for source in (None,'hold_supervisor'):
    ident,_=c.submit('stop',lambda:None,source=source);c.complete(ident,True)
   with self.assertRaises(RuntimeError):t.arrival_stop_epoch(0,True)

class ArrivedRouteClear(unittest.TestCase):
 def test_clear_requires_weather_hold_and_stop_invalidates_late_reply(self):
  with tempfile.TemporaryDirectory()as d:
   c=Coordinator(d);c.confirm_hold(True);t=WeatherTransactions(c,'m',[1,2,0]);t.start(0)
   with self.assertRaises(RuntimeError):t.clear_arrived_route(lambda:None,0)
   with c.locked()as s:
    s['weather_mission']['phase']='WEATHER_HOLD';c.write(s)
   token,_=t.clear_arrived_route(lambda:None,0)
   with self.assertRaises(RuntimeError):t.route(lambda:None,0,[1,2,0],True)
   ident,_=c.submit('stop',lambda:None);c.complete(ident,True)
   with self.assertRaises(RuntimeError):t.route_done(token,0,True)
   self.assertEqual(c.snapshot()['weather_mission']['destination'],[1,2,0])
