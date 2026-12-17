"""Non-driving integration and race regressions; no ROS installation needed."""
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import subprocess
import time
import unittest
from contextlib import contextmanager
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/run')]
from front_vehicle_response.live_inputs import (LiveInputs, same_pose,
    parse_bpp_lane_change_collision_parameters, planner_evidence,
    route_reference_speed, trajectory_speed_at_ego)
from front_vehicle_response.policy import (FrontVehicleResponseMachine,
    PreferredLaneChangeMachine, classify_front_scene)
from front_vehicle_response.ros_adapter import FrontVehicleRosAdapter
from drive_stop_coordinator import Coordinator
from front_vehicle_admission import check_front_vehicle_receipt
from front_vehicle_response.native_worker import NativeWorker
from front_vehicle_response.native_evidence import NativeEvidence


def pose(x=0,y=0,angle=0):
    return NS(position=NS(x=x,y=y,z=0),orientation=NS(x=0,y=0,z=math.sin(angle/2),w=math.cos(angle/2)))


def header(stamp=10,frame='map'):
    return NS(stamp=NS(sec=int(stamp),nanosec=int((stamp%1)*1e9)),frame_id=frame)


def ready_cache():
    cache=LiveInputs()
    validator=NS(stamp=header().stamp,is_valid_relative_angle=True,is_valid_curvature=True,
                 get_fields_and_field_types=lambda:dict(is_valid_relative_angle='boolean',is_valid_curvature='boolean'))
    items=dict(behavior=NS(header=header(),points=[NS(lane_ids=[2])]),
        trajectory=NS(header=header(),points=[NS(pose=pose(0),longitudinal_velocity_mps=1),
                                             NS(pose=pose(1),longitudinal_velocity_mps=1)]),
        validator=validator,rtc_right=NS(stamp=header(1793989595).stamp,statuses=[NS(safe=True,stamp=header().stamp)]),
        candidate_right=NS(header=header(),points=[NS(pose=pose())]))
    for key,value in items.items():cache.receive(key,value,20.)
    return cache


class InputAndPlannerTests(unittest.TestCase):
    def test_bpp_safety_parameters_require_both_all_predictions_and_unknown_obstacles(self):
        valid=parse_bpp_lane_change_collision_parameters([
            NS(type=1,bool_value=True),NS(type=1,bool_value=True),NS(type=1,bool_value=True)])
        self.assertEqual(valid,{'use_all_predicted_paths':True,
                                'unknown_is_collision_target':True,
                                'check_current_lane_objects':True})
        disabled=parse_bpp_lane_change_collision_parameters([
            NS(type=1,bool_value=True),NS(type=1,bool_value=False),NS(type=1,bool_value=True)])
        self.assertFalse(disabled['unknown_is_collision_target'])
        self.assertIsNone(parse_bpp_lane_change_collision_parameters([
            NS(type=1,bool_value=True),NS(type=2,bool_value=True),NS(type=1,bool_value=True)]))

    def test_route_reference_speed_uses_active_route_bpp_point_not_final_trajectory(self):
        path=NS(header=header(frame='map'),points=[
            NS(point=NS(pose=pose(20,0),longitudinal_velocity_mps=4.0),lane_ids=[8]),
            NS(point=NS(pose=pose(0.2,0),longitudinal_velocity_mps=13.5),lane_ids=[7])])
        result=route_reference_speed(path,ego_xy=(0,0),route_lane_ids={7},max_distance_m=2)
        self.assertTrue(result['valid'])
        self.assertAlmostEqual(result['speed_mps'],13.5)
        stale_route=route_reference_speed(path,ego_xy=(0,0),route_lane_ids={99})
        self.assertFalse(stale_route['valid'])
        wrong_frame=NS(header=header(frame='odom'),points=path.points)
        self.assertFalse(route_reference_speed(wrong_frame,ego_xy=(0,0),route_lane_ids={7})['valid'])
        final=NS(header=header(frame='map'),points=[
            NS(pose=pose(0.1,0),longitudinal_velocity_mps=1.2)])
        capped=trajectory_speed_at_ego(final,ego_xy=(0,0))
        self.assertTrue(capped['valid'])
        self.assertAlmostEqual(capped['speed_mps'],1.2)

    def evidence(self,cache,**extra):
        args=dict(now=20.1,ros_now=10.1,after=19.,side='right',target_lane=2,ego_xy=(0,0))
        args.update(extra)
        return planner_evidence(cache,**args)

    def test_requires_all_post_route_evidence(self):
        cache=ready_cache()
        self.assertTrue(self.evidence(cache)[0])
        for key in cache.values:
            copy=ready_cache();del copy.values[key]
            self.assertFalse(self.evidence(copy)[0],key)

    def test_old_receipt_future_stamp_and_pre_route_data_rejected(self):
        cache=ready_cache()
        self.assertFalse(self.evidence(cache,now=21)[0])
        self.assertFalse(self.evidence(cache,ros_now=9)[0])
        self.assertFalse(self.evidence(cache,after=20.01)[0])

    def test_rtc_validator_and_wrong_target_rejected(self):
        cache=ready_cache();cache.values['rtc_right'][0].statuses[0].safe=False
        self.assertFalse(self.evidence(cache)[0])
        cache=ready_cache();cache.values['validator'][0].is_valid_curvature=False
        self.assertFalse(self.evidence(cache)[0])
        self.assertFalse(self.evidence(ready_cache(),target_lane=3)[0])

    def test_execution_requires_side_specific_requested_rtc_and_auto_or_activate(self):
        cache=ready_cache()
        cache.values['rtc_right'][0].statuses=[NS(
            safe=True,requested=True,auto_mode=True,command_status=NS(type=0),
            module=NS(type=2),state=NS(type=1),stamp=header().stamp)]
        self.assertTrue(self.evidence(cache,require_rtc_execution=True)[0])
        cache.values['rtc_right'][0].statuses[0].module.type=1
        self.assertFalse(self.evidence(cache,require_rtc_execution=True)[0])
        cache.values['rtc_right'][0].statuses[0].module.type=2
        cache.values['rtc_right'][0].statuses[0].requested=False
        self.assertTrue(self.evidence(cache,require_rtc_execution=True)[0])
        cache.values['rtc_right'][0].statuses[0].auto_mode=False
        self.assertFalse(self.evidence(cache,require_rtc_execution=True)[0])

    def test_moving_execution_uses_active_bpp_path_when_candidate_preview_is_empty(self):
        cache=ready_cache()
        cache.values['candidate_right'][0].points=[]
        cache.values['rtc_right'][0].statuses=[NS(
            safe=True,requested=True,auto_mode=True,command_status=NS(type=0),
            module=NS(type=2),state=NS(type=1),stamp=header().stamp)]
        self.assertTrue(self.evidence(cache,require_rtc_execution=True)[0])

    def test_trajectory_time_and_frame_must_match(self):
        cache=ready_cache();cache.values['validator'][0].stamp=header(9.8).stamp
        self.assertFalse(self.evidence(cache)[0])

    def test_rtc_uses_inner_ros_stamp_not_wall_clock_envelope(self):
        cache=ready_cache()
        self.assertTrue(self.evidence(cache)[0])
        cache.values['rtc_right'][0].statuses[0].stamp=header(8).stamp
        self.assertFalse(self.evidence(cache)[0])
        cache=ready_cache();cache.values['trajectory'][0].header.frame_id='odom'
        self.assertFalse(self.evidence(cache)[0])

    def test_nonfinite_path_and_remote_path_rejected(self):
        cache=ready_cache();cache.values['trajectory'][0].points[0].longitudinal_velocity_mps=math.nan
        self.assertFalse(self.evidence(cache)[0])
        self.assertFalse(self.evidence(ready_cache(),ego_xy=(100,100))[0])

    def test_pose_direction_and_quaternion_sign(self):
        self.assertFalse(same_pose(pose(),pose(angle=math.pi)))
        a=pose(angle=.5);b=pose(angle=.5)
        b.orientation.z*=-1;b.orientation.w*=-1
        self.assertTrue(same_pose(a,b))


class OwnershipAndIntegrationTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.directory=Path(self.temp.name);self.c=Coordinator(self.directory)

    def feature_hold(self):
        ident,_=self.c.submit('stop',lambda:None,ticket=0,source='front_vehicle_response')
        self.c.complete(ident,True);self.assertTrue(self.c.confirm_hold(True))

    def receipt(self):
        goal={'valid':True,'iteration':1,'goal_generation':2,'selected_goal':{'x':1,'y':2}}
        (self.directory/'selected-goal-pose.json').write_text(json.dumps(goal))
        (self.directory/'route-response.json').write_text(json.dumps(dict(success=True,iteration=1,goal_generation=2)))
        path=self.directory/'map.osm';path.write_text('map')
        receipt=dict(epoch=1,goal_context=goal,route_uuid='abc',map_sha256=hashlib.sha256(b'map').hexdigest(),
                     map_path=str(path),created_monotonic=10,attempt='unique',planner_checks_passed=True)
        (self.directory/'front-vehicle-drive-receipt.json').write_text(json.dumps(receipt))
        return receipt

    def test_owned_hold_receipt_passes_but_user_stop_revokes(self):
        self.feature_hold();self.receipt()
        self.assertEqual(check_front_vehicle_receipt(self.directory,1,self.c,now=11)['epoch'],1)
        self.c.submit('stop',lambda:None,source='user')
        with self.assertRaises(RuntimeError):check_front_vehicle_receipt(self.directory,1,self.c,now=11)

    def test_changed_map_goal_and_expired_receipt_rejected(self):
        self.feature_hold();self.receipt()
        with self.assertRaises(RuntimeError):check_front_vehicle_receipt(self.directory,1,self.c,now=41)
        (self.directory/'map.osm').write_text('different')
        with self.assertRaises(RuntimeError):check_front_vehicle_receipt(self.directory,1,self.c,now=11)
        self.receipt()
        data=json.loads((self.directory/'selected-goal-pose.json').read_text());data['goal_generation']=3
        (self.directory/'selected-goal-pose.json').write_text(json.dumps(data))
        with self.assertRaises(RuntimeError):check_front_vehicle_receipt(self.directory,1,self.c,now=11)

    def test_coordinator_atomically_rejects_resume_under_user_owned_hold(self):
        ident,_=self.c.submit('stop',lambda:None,source='explicit RViz STOP')
        self.c.complete(ident,True);self.c.confirm_hold(True)
        send=Mock()
        with self.assertRaises(RuntimeError):self.c.submit('drive',send,ticket=1,explicit=True,source='front_vehicle_response')
        send.assert_not_called()

    def test_coordinator_accepts_only_current_feature_owned_epoch(self):
        self.feature_hold();send=Mock()
        self.c.submit('drive',send,ticket=1,explicit=True,source='front_vehicle_response')
        send.assert_called_once()

    def test_busy_route_does_not_send_clear(self):
        adapter=FrontVehicleRosAdapter.__new__(FrontVehicleRosAdapter)
        self.feature_hold()
        adapter.manager=NS(mode_coordinator=self.c,route_transition_inflight=True,route_outcome_unknown=False,
                           clear_route=Mock(),set_route=Mock())
        adapter.machine=NS(stop_epoch=1);adapter.cancelled=lambda:False
        with self.assertRaises(RuntimeError):adapter._request_route({})
        adapter.manager.clear_route.call_async.assert_not_called()

    def test_preferred_lane_dispatch_is_direction_only_and_route_fenced(self):
        class Lock:
            @contextmanager
            def locked(self):
                yield {'state':'DRIVING','pending':{},'drive_inhibit':False,'epoch':9}
        class Request:
            LEFT=0;RIGHT=1;AUTO=2
            def __init__(self):self.lane_change_direction=None
        fake_srv=NS(SetPreferredLane=NS(Request=Request))
        adapter=FrontVehicleRosAdapter.__new__(FrontVehicleRosAdapter)
        route=NS(uuid=NS(uuid=bytes.fromhex('0011')),segments=[NS(
            preferred_primitive=NS(id=11),primitives=[NS(id=10),NS(id=11),NS(id=22)])])
        adapter.manager=NS(mode_coordinator=Lock(),route_transition_inflight=False,
            route_outcome_unknown=False,log=Mock(),log_dir=self.directory)
        adapter.cache=NS(values={'route':(route,0.)})
        adapter.token=lambda:(3,4);adapter.bpp_lane_token=(3,4)
        adapter._goal_matches_selected=lambda route,goal:True
        adapter.preferred_lane_request={'route_uuid':'0011','goal_generation':4,
            'source_lane':11,'target_lane':22}
        adapter.preferred_lane_service=Mock()
        adapter.preferred_lane_service.service_is_ready.return_value=True
        with patch.dict(sys.modules,{'tier4_external_api_msgs':NS(srv=fake_srv),
                                     'tier4_external_api_msgs.srv':fake_srv}):
            adapter._send_preferred_lane(side='right',source_lane=11,target_lane=22,
                route_uuid='0011',goal_generation=4,coordinator={'state':'DRIVING'},goal={'valid':True})
        request=adapter.preferred_lane_service.call_async.call_args.args[0]
        self.assertEqual(request.lane_change_direction,Request.RIGHT)
        self.assertEqual(adapter.preferred_lane_request['route_uuid'],'0011')

    def test_preferred_lane_dispatch_refuses_stop_or_missing_route_alternative(self):
        class Lock:
            @contextmanager
            def locked(self):
                yield {'state':'HOLD','pending':{},'drive_inhibit':False,'epoch':9}
        adapter=FrontVehicleRosAdapter.__new__(FrontVehicleRosAdapter)
        adapter.manager=NS(mode_coordinator=Lock(),route_transition_inflight=False,
            route_outcome_unknown=False,log_dir=self.directory)
        adapter.token=lambda:(3,4);adapter.bpp_lane_token=(3,4)
        adapter.cache=NS(values={'route':(object(),0.)})
        adapter._goal_matches_selected=lambda route,goal:True
        adapter._route_supports_shift=lambda route,source,target,side:True
        adapter.preferred_lane_request={'route_uuid':'0011','goal_generation':4}
        adapter.preferred_lane_service=Mock()
        with self.assertRaisesRegex(RuntimeError,'OWNERSHIP_OR_GOAL_CHANGED'):
            fake_srv=NS(SetPreferredLane=object())
            with patch.dict(sys.modules,{'tier4_external_api_msgs':NS(srv=fake_srv),
                                         'tier4_external_api_msgs.srv':fake_srv}):
                adapter._send_preferred_lane(side='right',source_lane=11,target_lane=22,
                    route_uuid='0011',goal_generation=4,coordinator={},goal={})
        adapter.preferred_lane_service.call_async.assert_not_called()

    def test_preferred_lane_route_fence_requires_immediate_supported_shift(self):
        route=NS(segments=[NS(preferred_primitive=NS(id=11),
            primitives=[NS(id=10),NS(id=11),NS(id=22)])])
        self.assertTrue(FrontVehicleRosAdapter._route_supports_shift(route,11,22,'right'))
        self.assertFalse(FrontVehicleRosAdapter._route_supports_shift(route,11,10,'right'))
        self.assertFalse(FrontVehicleRosAdapter._route_supports_shift(route,10,22,'right'))
        route.segments[0].preferred_primitive.id=10
        self.assertFalse(FrontVehicleRosAdapter._route_supports_shift(route,11,22,'right'))
        route.segments[0].preferred_primitive.id=22
        self.assertTrue(FrontVehicleRosAdapter._route_prefers_target(route,11,22))

    def test_new_goal_and_stop_latch_cancel_token(self):
        adapter=FrontVehicleRosAdapter.__new__(FrontVehicleRosAdapter)
        adapter.manager=NS(log_dir=self.directory,goal_generation=2,iteration_state=lambda:{'iteration':1})
        adapter.closed=False;adapter.native_token=(1,2)
        self.assertFalse(adapter.cancelled())
        adapter.manager.goal_generation=3
        self.assertTrue(adapter.cancelled())
        adapter.manager.goal_generation=2;(self.directory/'drive-stop-latch').touch()
        self.assertTrue(adapter.cancelled())

    def test_mode_process_retains_ticket_and_normal_interactive_boundary(self):
        adapter=FrontVehicleRosAdapter.__new__(FrontVehicleRosAdapter)
        adapter.manager=NS(log_dir=self.directory);adapter.root=ROOT;adapter.attempt='test';adapter.process=None
        with patch('front_vehicle_response.ros_adapter.subprocess.Popen') as popen:
            adapter._run_mode('drive',7)
            args=popen.call_args.args[0]
            self.assertIn('--interactive',args)
            self.assertEqual(args[args.index('--ticket')+1],'7')
            self.assertEqual(args[args.index('--source')+1],'front_vehicle_response')
        adapter.process_log.close()

    def test_old_goal_cancellation_does_not_overwrite_new_goal_reply(self):
        self.feature_hold()
        adapter=FrontVehicleRosAdapter.__new__(FrontVehicleRosAdapter)
        adapter.manager=NS(mode_coordinator=self.c,route_transition_inflight=True,
                           route_outcome_unknown=False,write_json=Mock())
        adapter.attempt='old-attempt';adapter.drive_result=None;adapter.machine=Mock()
        adapter.route_phase='set';adapter.native_token=(1,2);adapter.token=lambda:(1,3)
        adapter._close_process=Mock();adapter._close_trace=Mock();adapter.report=Mock()
        adapter.approach_limit = None
        adapter.cancel('NEW_GOAL')
        self.assertTrue(adapter.manager.route_transition_inflight)
        self.assertEqual(adapter.manager.write_json.call_args.args[0],
                         'old-attempt-cancelled-route.json')

    def test_clear_watchdog_runs_before_any_perception_read(self):
        adapter=FrontVehicleRosAdapter.__new__(FrontVehicleRosAdapter)
        adapter.manager=NS(get_clock=lambda:NS(now=lambda:NS(nanoseconds=10**9)))
        adapter.approach_limit = None
        adapter.route_phase='clear';adapter.route_started=time.monotonic()-9
        adapter.config={'route_response_timeout_s':8}
        with self.assertRaisesRegex(TimeoutError,'CLEAR_UNKNOWN_TIMEOUT'):
            adapter._tick()


class PolicyRecoveryTests(unittest.TestCase):
    def test_nan_negative_age_never_acts(self):
        for age in (math.nan,math.inf,-.01):
            machine=FrontVehicleResponseMachine(enabled=True)
            result=machine.tick(now=1,route_uuid='a',goal_generation=1,
                perception_age=age,odometry_age=0,front_scene={'classification':'STOPPED_LEAD'})
            self.assertIsNone(result['action']);self.assertEqual(result['state'],'WAITING_FOR_FRESH_DATA')


class PreferredLaneExecutionPolicyTests(unittest.TestCase):
    def setUp(self):
        self.machine=PreferredLaneChangeMachine(enabled=True)
        self.key=(4,)
        self.assessment={'eligible':True,'reason':'PERSISTENT_SPEED_DEFICIT'}
        self.candidates=[dict(side='right',source_lane=11,target_lane=22,route_distance_m=80.,
            same_direction=True,native_change_allowed=True,outside_forbidden_zone=True,
            space_sufficient=True,goal_reachable=True,footprint_safe=True,
            adjacent_safe=True,waypoint_valid=True)]
        self.coordinator={'state':'DRIVING','pending':{},'drive_inhibit':False,'epoch':8}

    def tick(self,**kwargs):
        args=dict(now=1.,key=self.key,route_uuid='same-route-uuid',lead_id='track-a',assessment=self.assessment,
            candidates=self.candidates,coordinator=self.coordinator,
            predicted_paths_enabled=True,unknown_objects_checked=True,
            current_lane_objects_checked=True)
        args.update(kwargs)
        return self.machine.tick(**args)

    def test_request_is_one_shot_and_never_uses_stop_route_drive(self):
        first=self.tick()
        self.assertEqual(first['action'],'REQUEST_PREFERRED_LANE')
        self.assertEqual(first['side'],'right')
        pending=self.tick(now=1.1)
        self.assertIsNone(pending['action'])
        self.assertEqual(pending['reason'],'SERVICE_PENDING')
        accepted=self.tick(now=1.2,service_result={'success':True})
        self.assertEqual(accepted['state'],'WAITING_FOR_ROUTE')
        self.assertIsNone(accepted['action'])

    def test_prediction_rtc_path_and_validator_gates_are_required(self):
        self.assertEqual(self.tick(predicted_paths_enabled=False)['reason'],
                         'BPP_ALL_PREDICTED_PATH_COLLISION_CHECK_REQUIRED')
        self.machine.reset(self.key)
        self.tick()
        self.tick(now=1.1,service_result={'success':True})
        self.assertEqual(self.tick(now=1.2,route_preference_confirmed=True,
                                   planner_safe=False)['state'],'WAITING_FOR_BPP')
        self.assertEqual(self.tick(now=1.3,route_preference_confirmed=True,
                                   planner_safe=True)['state'],'EXECUTING')
        self.assertEqual(self.tick(now=1.4,route_preference_confirmed=True,
                                   planner_safe=True,lane_change_completed=True)['state'],'COMPLETE')

    def test_full_preferred_lane_to_bpp_rtc_validator_completion_sequence(self):
        request=self.tick(now=20.0)
        self.assertEqual(request['action'],'REQUEST_PREFERRED_LANE')
        self.assertEqual((request['route_uuid'],request['goal_generation']),
                         ('same-route-uuid',4))
        accepted=self.tick(now=20.1,service_result={'success':True})
        self.assertEqual(accepted['state'],'WAITING_FOR_ROUTE')
        route_applied=self.tick(now=20.2,service_result={'success':True},
                                route_preference_confirmed=True)
        self.assertEqual(route_applied['state'],'WAITING_FOR_BPP')
        cache=ready_cache()
        for key,(message,_) in list(cache.values.items()):
            cache.receive(key,message,20.05)
        cache.values['behavior'][0].points[0].lane_ids=[22]
        cache.values['rtc_right'][0].statuses=[NS(
            safe=True,requested=True,auto_mode=True,command_status=NS(type=0),
            module=NS(type=2),state=NS(type=1),stamp=header(10.1).stamp)]
        safe,reason=planner_evidence(cache,now=20.1,ros_now=10.1,after=20.0,
            side='right',target_lane=22,ego_xy=(0,0),require_rtc_execution=True)
        self.assertTrue(safe,reason)
        executing=self.tick(now=20.3,route_preference_confirmed=True,planner_safe=safe)
        self.assertEqual(executing['state'],'EXECUTING')
        completed=self.tick(now=20.4,route_preference_confirmed=True,planner_safe=True,
                            lane_change_completed=True)
        self.assertEqual(completed['state'],'COMPLETE')

    def test_unknown_objects_must_remain_bpp_collision_targets(self):
        result=self.tick(unknown_objects_checked=False)
        self.assertEqual(result['state'],'BLOCKED')
        self.assertEqual(result['reason'],'BPP_UNKNOWN_OBJECT_COLLISION_CHECK_REQUIRED')
        self.assertIsNone(result['action'])

    def test_current_lane_objects_must_be_in_bpp_collision_set(self):
        result=self.tick(current_lane_objects_checked=False)
        self.assertEqual(result['state'],'BLOCKED')
        self.assertEqual(result['reason'],'BPP_CURRENT_LANE_COLLISION_CHECK_REQUIRED')
        self.assertIsNone(result['action'])

    def test_hold_or_goal_change_aborts_without_resume(self):
        self.tick()
        stopped={**self.coordinator,'state':'HOLD'}
        result=self.tick(now=1.1,coordinator=stopped)
        self.assertEqual(result['state'],'ABORTED')
        self.assertEqual(result['reason'],'STOP_HOLD_OR_COORDINATOR_STATE_CHANGED')
        self.assertIsNone(result['action'])
        self.machine.reset(self.key);self.tick()
        changed=self.tick(now=1.2,goal_unchanged=False)
        self.assertEqual(changed['state'],'ABORTED')
        self.assertIsNone(changed['action'])

    def test_new_track_on_same_goal_cannot_trigger_opposite_request(self):
        first=self.tick()
        self.assertEqual(first['side'],'right')
        changed=self.tick(now=1.1,lead_id='track-b')
        self.assertEqual(changed['state'],'ABORTED')
        self.assertEqual(changed['reason'],'LEAD_TRACK_CHANGED_DURING_MANEUVER')
        self.assertIsNone(changed['action'])

    def test_route_replacement_during_attempt_aborts_and_does_not_retry_same_goal(self):
        self.assertEqual(self.tick()['action'],'REQUEST_PREFERRED_LANE')
        changed=self.tick(now=1.1,route_uuid='unexpected-route')
        self.assertEqual(changed['reason'],'ROUTE_UUID_CHANGED_DURING_MANEUVER')
        self.assertIsNone(changed['action'])
        again=self.tick(now=1.2,route_uuid='unexpected-route')
        self.assertEqual(again['state'],'ABORTED')
        self.assertIsNone(again['action'])

    def test_congestion_can_clear_without_resetting_goal(self):
        machine=FrontVehicleResponseMachine(enabled=True)
        common=dict(route_uuid='a',goal_generation=1,perception_age=.1,odometry_age=.1)
        machine.tick(now=1,front_scene={'classification':'CONGESTION'},**common)
        result=machine.tick(now=2,front_scene={'classification':'CLEAR'},**common)
        self.assertEqual(result['state'],'IDLE')

    def test_own_returned_route_does_not_abort_as_external_replacement(self):
        machine=FrontVehicleResponseMachine(enabled=True)
        machine.reset_for_route('old',1)
        machine.state='REQUESTING_ROUTE'
        result=machine.tick(now=1,route_uuid='new',goal_generation=1,perception_age=.1,odometry_age=.1,
            front_scene={'classification':'STOPPED_LEAD'},
            route_result={'success':True,'goal_matches':True,'route_uuid':'new'})
        self.assertEqual(result['state'],'VALIDATING_ROUTE')

    def test_configured_observation_threshold_used(self):
        scene=classify_front_scene(front_vehicles=[dict(speed_mps=.1)],stopped_duration_s=4,
            traffic_signal=[],traffic_factors=[],stopped_vehicle_count=1,
            signal_age_s=.1,factor_age_s=.1,traffic_context_valid=True,observation_s=6)
        self.assertEqual(scene['classification'],'OBSERVING')


class WorkerProtocolTests(unittest.TestCase):
    def test_large_snapshot_is_pumped_without_blocking_or_partial_json(self):
        worker=NativeWorker.__new__(NativeWorker)
        worker.process=subprocess.Popen([sys.executable,'-c',
            'import sys,json\nfor row in sys.stdin: print(json.dumps({"result":json.loads(row)}),flush=True)'],
            stdin=subprocess.PIPE,stdout=subprocess.PIPE)
        worker.log=None;worker.reply=None;worker.busy=False;worker.buffer=b''
        os.set_blocking(worker.process.stdout.fileno(),False)
        snapshot={'objects':['x'*500 for _ in range(100)]}
        try:
            start=time.monotonic();worker.submit(snapshot)
            self.assertLess(time.monotonic()-start,.1)
            deadline=time.monotonic()+3
            while not worker.done() and time.monotonic()<deadline:
                pass
            self.assertEqual(worker.result(),snapshot)
        finally:
            worker.close();worker.process.wait(timeout=3)


class RoadAssociationTests(unittest.TestCase):
    def association(self, junction=False, different_road=False):
        native=NativeEvidence.__new__(NativeEvidence)
        native.carla_map=NS(get_waypoint=lambda loc,**kw:NS(is_junction=junction,
            road_id=12 if different_road and loc.y<-1 else 11,section_id=0,
            transform=NS(location=NS(x=loc.x,y=loc.y,z=0),rotation=NS(yaw=0))))
        source=NS(centerline=[NS(x=0,y=0,z=0),NS(x=50,y=0,z=0)],attributes={})
        target=NS(centerline=[NS(x=0,y=3.5,z=0),NS(x=50,y=3.5,z=0)],attributes={})
        fake_carla=NS(Location=lambda **kw:NS(**kw),LaneType=NS(Driving=1))
        with patch.dict(sys.modules,carla=fake_carla):
            return native.same_nonjunction_road(source,target)

    def test_road_osm_without_carla_tags_uses_read_only_static_map_match(self):
        self.assertTrue(self.association())

    def test_junction_and_different_roads_are_not_bypass_sections(self):
        self.assertFalse(self.association(junction=True))
        self.assertFalse(self.association(different_road=True))


if __name__=='__main__':unittest.main()
