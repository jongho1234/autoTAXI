"""Isolated policy and real shared-journal boundary tests; no ROS/CARLA."""
import importlib.util
from pathlib import Path
from dataclasses import replace
import tempfile
import unittest
from pull_over.weather_workflow import WeatherWorkflow as Flow, WeatherState as S, Readiness
from pull_over.manager import PullOverManager, Request, RequestType, RouteEvidence
from test_pull_over_multi_location import candidate,evidence
spec=importlib.util.spec_from_file_location('weather_coordinator',Path(__file__).resolve().parents[2]/'scripts/run/drive_stop_coordinator.py')
cmod=importlib.util.module_from_spec(spec);spec.loader.exec_module(cmod)

class WeatherTests(unittest.TestCase):
    def setUp(self):self.w=Flow('mission',(1.,2.,0.),epoch=4)
    def rain(self):self.w.weather(True,now=0.,deceleration_cap=1.2)
    def ready(self,now=1.,goal=(5.,0.,0.)):
        return Readiness(self.w.context,'new-route',True,True,True,True,True,now,goal)
    def plan(self,**kw):
        e=self.ready();p={'result':'CANDIDATE_PREPARED','candidate_id':'a','reachability':'NATIVE_ROUTE_ACCEPTED_FOR_OBSERVATION','accepted_route_uuid':'new-route','goal_map':dict(x=5.,y=0.,yaw=0.)}
        args=dict(context=self.w.context,now=1.,pending_requests=0,normal_mission_suspended=True,route_replacement_confirmed=True);args.update(kw)
        return self.w.planning_result(p,e,**args)
    def hold(self,**kw):
        args=dict(context=self.w.context,epoch=self.w.epoch,pending_requests=0,coordinator_hold=True,mode_stop=True,telemetry_fresh=True,ros_speed=0.,carla_speed=0.,position_drift=.01,stable_seconds=2.1,inside_selected_shoulder=True);args.update(kw)
        return self.w.observe_hold(**args)
    def parked(self):self.rain();self.assertTrue(self.plan());self.assertTrue(self.hold())
    def recover(self,**kw):
        args=dict(now=8.,pending_requests=0,coordinator_hold=True,epoch=self.w.epoch);args.update(kw)
        return self.w.recover(self.ready(now=8.,goal=self.w.destination),**args)
    def test_normal(self):
        self.w.weather(False,now=0);self.assertTrue(self.w.normal_drive_allowed());self.assertFalse(self.w.intents)
    def test_rain_preserves_goal_and_suspends(self):
        self.rain();self.assertFalse(self.w.normal_drive_allowed());self.assertEqual(self.w.destination,(1.,2.,0.));self.assertEqual(self.w.intents[0]['kind'],'SUSPEND_NORMAL_MISSION')
    def test_no_mandatory_stop_for_safe_plan(self):
        self.rain();self.assertTrue(self.plan());self.assertNotIn('MINIMUM_RISK_STOP',[x['kind'] for x in self.w.intents]);self.assertEqual(self.w.state,S.DRIVING)
    def test_no_fixed_speed_safety_assumption(self):
        self.w.weather(True,now=0);self.assertEqual(self.w.state,S.FALLBACK)
    def test_route_failure_falls_back(self):
        self.rain();self.assertFalse(self.plan(route_replacement_confirmed=False));self.assertEqual(self.w.state,S.FALLBACK);self.assertFalse(self.w.normal_drive_allowed())
    def test_original_mission_must_be_suspended(self):
        self.rain();self.assertFalse(self.plan(normal_mission_suspended=False))
    def test_pending_drive_blocks_plan(self):
        self.rain();self.assertFalse(self.plan(pending_requests=1))
    def test_planning_timeout(self):
        self.rain();self.w.tick(now=4);self.assertEqual(self.w.state,S.FALLBACK)
    def test_dry_during_planning_no_original_drive(self):
        self.rain();self.w.weather(False,now=1);self.assertEqual(self.w.state,S.PLANNING);self.assertFalse(self.w.normal_drive_allowed())
    def test_dry_during_pull_over_no_resume(self):
        self.rain();self.plan();self.w.weather(False,now=2);self.assertFalse(self.recover());self.assertEqual(self.w.state,S.DRIVING)
    def test_travel_safety_lost(self):
        self.rain();self.plan();self.w.weather(True,now=2,safe_to_plan=False);self.assertEqual(self.w.state,S.FALLBACK)
    def test_physical_hold_requires_all_observations(self):
        self.rain();self.plan()
        for kw in [dict(pending_requests=1),dict(mode_stop=False),dict(carla_speed=.2),dict(ros_speed=.2),dict(stable_seconds=1),dict(position_drift=.1),dict(telemetry_fresh=False),dict(inside_selected_shoulder=False),dict(coordinator_hold=False)]:
            self.assertFalse(self.hold(**kw),kw)
        self.assertTrue(self.hold())
    def test_weather_hold_no_rain_resume(self):
        self.parked();self.assertFalse(self.recover());self.assertFalse(self.w.normal_drive_allowed())
    def test_stable_recovery_preserves_destination(self):
        self.parked();self.w.weather(False,now=2);self.assertTrue(self.recover());self.assertEqual(self.w.intents[-1]['destination'],(1.,2.,0.));self.assertEqual(self.w.state,S.RESUMING);self.assertFalse(self.w.normal_drive_allowed())
    def test_unsafe_recovery_stays_held(self):
        self.parked();self.w.weather(False,now=2)
        for field in ['route_accepted','planner_valid','obstacles_clear','vehicle_healthy','travel_safe']:
            e=replace(self.ready(now=8.,goal=self.w.destination),**{field:False})
            self.assertFalse(self.w.recover(e,now=8.,pending_requests=0,coordinator_hold=True,epoch=4))
    def test_resume_wrong_goal_rejected(self):
        self.parked();self.w.weather(False,now=2);self.assertFalse(self.w.recover(self.ready(now=8.),now=8.,pending_requests=0,coordinator_hold=True,epoch=4))
    def test_pending_requests_block_recovery(self):
        self.parked();self.w.weather(False,now=2);self.assertFalse(self.recover(pending_requests=1))
    def test_user_stop_during_pull_over(self):
        self.rain();self.plan();self.w.user_stop(epoch=5);self.w.weather(False,now=2);self.assertFalse(self.recover(epoch=5));self.assertEqual(self.w.state,S.USER_HOLD)
    def test_user_stop_during_hold(self):
        self.parked();self.w.user_stop(epoch=5);self.w.weather(False,now=2);self.assertFalse(self.recover(epoch=5))
    def test_late_resume_after_stop(self):
        self.parked();self.w.weather(False,now=2);self.recover();context=self.w.context;self.w.user_stop(epoch=5)
        self.assertFalse(self.w.resume_result(context=context,epoch=4,success=True,server_autonomous=True,pending_requests=0));self.assertEqual(self.w.state,S.USER_HOLD)
    def test_weather_flapping_resets_stability(self):
        self.parked();self.w.weather(False,now=2);self.w.weather(True,now=6);self.w.weather(False,now=7);self.assertFalse(self.recover())
    def test_rain_during_resume_requests_stop(self):
        self.parked();self.w.weather(False,now=2);self.recover();self.w.weather(True,now=9);self.assertEqual(self.w.state,S.FALLBACK)
    def test_old_mission_cannot_resume(self):
        self.parked();context=self.w.context;self.w.new_mission('next',(10,20,0),epoch=5);self.w.weather(False,now=2);self.assertFalse(self.recover());self.assertNotEqual(context,self.w.context)
    def test_success_requires_server_confirmation(self):
        self.parked();self.w.weather(False,now=2);self.recover()
        self.assertFalse(self.w.resume_result(context=self.w.context,epoch=4,success=True,server_autonomous=True,pending_requests=1))
        self.assertTrue(self.w.resume_result(context=self.w.context,epoch=4,success=True,server_autonomous=True,pending_requests=0));self.assertTrue(self.w.normal_drive_allowed())
    def test_execution_always_disabled(self):
        self.parked();self.w.weather(False,now=2);self.recover();self.assertFalse(self.w.execution_enabled);self.assertTrue(all(x['execution_enabled'] is False for x in self.w.intents))
    def test_existing_odd_schema_weather_request(self):
        self.w.observe_odd({'schema_version':1,'config_sha256':'cfg','reasons':[{'severity':'STOP','code':'WEATHER_PRECIPITATION'}]},expected_config_sha256='cfg',received_at=0,now=.1,safe_to_plan=True,deceleration_cap=1.)
        self.assertEqual(self.w.state,S.PLANNING);self.assertFalse(self.w.normal_drive_allowed())
    def test_stale_odd_fails_closed(self):
        self.w.observe_odd({'schema_version':1,'config_sha256':'cfg'},expected_config_sha256='cfg',received_at=0,now=2.,safe_to_plan=True,deceleration_cap=1.)
        self.assertEqual(self.w.state,S.FALLBACK)
    def test_non_weather_stop_has_priority(self):
        self.w.observe_odd({'schema_version':1,'config_sha256':'cfg','reasons':[{'severity':'STOP','code':'LOCALIZATION_INVALID'}]},expected_config_sha256='cfg',received_at=0,now=.1,safe_to_plan=True,deceleration_cap=1.)
        self.assertEqual(self.w.state,S.FALLBACK);self.assertFalse(self.w.weather_owned)
    def test_odd_latch_not_cleared_by_weather_workflow(self):
        self.parked();self.w.observe_odd({'schema_version':1,'config_sha256':'cfg','state':'STOPPED','reasons':[]},expected_config_sha256='cfg',received_at=2,now=2.1,safe_to_plan=True,deceleration_cap=1.)
        self.assertIsNone(self.w.dry_since);self.assertFalse(self.recover())
    def test_shared_boundary_no_original_drive_retry(self):
        with tempfile.TemporaryDirectory() as d:
            c=cmod.Coordinator(d);c.confirm_hold(True);old=c.ticket();sent=[]
            drive,_=c.submit('drive',lambda:sent.append('original'),old,True)
            c.inhibit_drive('WEATHER_ODD','mission')
            for ticket in [old,c.ticket()]:
                with self.assertRaises(RuntimeError):cmod.Coordinator(d).submit('drive',lambda:sent.append('original-retry'),ticket,True)
            stop,_=c.submit('stop',lambda:sent.append('stop'));c.complete(stop,True)
            self.assertFalse(c.confirm_hold(True));self.assertFalse(c.complete(drive,True))
            self.assertFalse(c.confirm_hold(True));final,_=c.submit('stop',lambda:sent.append('final-stop'));c.complete(final,True);self.assertTrue(c.confirm_hold(True))
            with self.assertRaises(RuntimeError):c.submit('drive',lambda:sent.append('auto-resume'),c.ticket(),True)
            self.assertEqual(sent,['original','stop','final-stop'])
    def test_real_manager_unavailable_requests_fallback(self):
        self.rain();m=PullOverManager([candidate()],map_sha256='map',vehicle_sha256='vehicle')
        p=self.w.prepare_pull_over(m,current_pose=(0.,0.),observation_token='fresh',search_radius=50.,route_evidence=[],obstacle_context='scene',travel_safe=True,now=1.)
        self.assertEqual(p['state'],'UNAVAILABLE');self.assertEqual(self.w.state,S.FALLBACK)
        self.assertEqual(self.w.intents[-1]['kind'],'MINIMUM_RISK_STOP')

class ReachabilityTests(unittest.TestCase):
    def setUp(self):
        self.a=candidate();self.b=candidate('b',2,20.)
        self.m=PullOverManager([self.a,self.b],map_sha256='map',vehicle_sha256='vehicle',planner_evidence=[evidence(self.a),evidence(self.b)])
        self.r=Request('r',RequestType.WEATHER_MRM,(0.,0.),100.,current_pose=(0.,0.),route_token='observation',require_planner=True,travel_safe=True)
    def ev(self,c):return RouteEvidence(c.id,'map','vehicle',(0.,0.),'observation',(c.x,c.y,c.yaw),True,c.road_lanelets,'uuid-'+c.id,10.,approach_valid=True,route_distance_m=30.)
    def test_native_route_required(self):self.assertEqual(self.m.prepare_reachable(self.r,[],now=10.)['reason'],'ROUTE_UNAVAILABLE')
    def test_reachable_candidate_selected_over_nearer(self):self.assertEqual(self.m.prepare_reachable(self.r,[self.ev(self.b)],now=10.)['candidate_id'],'b')
    def test_no_silent_graph_membership_acceptance(self):
        r=replace(self.r,route_lanelets=self.a.road_lanelets);self.assertEqual(self.m.prepare_reachable(r,[],now=10.)['state'],'UNAVAILABLE')
    def test_native_route_behind_ego_not_accessible(self):
        self.assertEqual(self.m.prepare_reachable(self.r,[replace(self.ev(self.a),approach_valid=False)],now=10.)['reason'],'NO_ACCESSIBLE_SHOULDER')
    def test_short_euclidean_distance_does_not_allow_long_weather_detour(self):
        self.assertEqual(self.m.prepare_reachable(self.r,[replace(self.ev(self.a),route_distance_m=1090.)],now=10.)['reason'],'NO_ACCESSIBLE_SHOULDER')
    def test_route_rejections_context_and_staleness(self):
        for change in [dict(accepted=False),dict(map_sha256='old'),dict(vehicle_sha256='other'),dict(current_pose=(2.,0.)),dict(observation_token='old'),dict(goal_pose=(99.,0.,0.)),dict(route_uuid=''),dict(checked_at=8.),dict(road_lanelets=('999',)),dict(source='graph_only')]:
            self.assertEqual(self.m.prepare_reachable(self.r,[replace(self.ev(self.a),**change)],now=10.)['state'],'UNAVAILABLE',change)
    def test_duplicate_id_does_not_replay_expired_route(self):
        self.assertEqual(self.m.prepare_reachable(self.r,[self.ev(self.a)],now=10.)['state'],'CANDIDATE_SELECTED')
        self.assertEqual(self.m.prepare_reachable(self.r,[self.ev(self.a)],now=12.)['state'],'UNAVAILABLE')
    def test_route_acceptance_not_planner_or_safety(self):
        x=self.m.prepare_reachable(self.r,[self.ev(self.a)],now=10.);self.assertFalse(x['planner_valid']);self.assertFalse(x['execution_authorized']);self.assertTrue(x['replanning_required'])
    def test_obstacles_still_required(self):
        r=replace(self.r,require_obstacles=True);self.assertEqual(self.m.prepare_reachable(r,[self.ev(self.a)],now=10.)['state'],'UNAVAILABLE')
    def test_passenger_rules_still_apply(self):
        r=replace(self.r,request_type=RequestType.PASSENGER_PICKUP);self.assertEqual(self.m.prepare_reachable(r,[self.ev(self.a)],now=10.)['reason'],'REGULATION_UNKNOWN')

if __name__=='__main__':unittest.main()
