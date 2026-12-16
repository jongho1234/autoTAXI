"""Opt-in live ROS adapter; all mode changes use the existing admission code.

No CARLA actor commands, raw DRIVE calls, force shifts or Planner parameter
changes. Missing Native/Planner/coverage evidence means HOLD, not bypass.
"""
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

from .lane_return import LaneReturnManager, route_layout, stopping_speed_limit
from .live_inputs import (LiveInputs, parse_bpp_lane_change_collision_parameters,
                         planner_evidence, route_id,
                         route_reference_speed, same_pose, stamp_seconds,
                         trajectory_speed_at_ego, yaw)
from .policy import (machine_from_config, normalize_predicted_objects,
                     normalize_traffic_context, detect_front_vehicles,
                     detect_front_nonvehicles, classify_front_scene,
                     assess_moving_lead_need, coordinator_stop_owner,
                     PreferredLaneChangeMachine)


class FrontVehicleRosAdapter:
    def __init__(self, manager, config):
        from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
        from rclpy.clock import Clock, ClockType
        from autoware_planning_msgs.msg import LaneletRoute, Path as AutowarePath
        from autoware_internal_planning_msgs.msg import PathWithLaneId, PlanningFactorArray
        from autoware_perception_msgs.msg import PredictedObjects, TrafficLightGroupArray
        from autoware_planning_validator.msg import PlanningValidatorStatus
        from tier4_rtc_msgs.msg import CooperateStatusArray
        from tier4_external_api_msgs.srv import SetPreferredLane
        from rcl_interfaces.srv import GetParameters
        self.manager, self.config = manager, config
        self.machine = machine_from_config(config)
        self.bpp_lane_change_enabled = (config.get('enabled') is True and
                                        config.get('enable_bpp_lane_change') is True)
        self.preferred_lane_machine = PreferredLaneChangeMachine(
            enabled=self.bpp_lane_change_enabled,
            request_timeout_s=float(config.get('preferred_lane_request_timeout_s', 8.0)),
            execution_timeout_s=float(config.get('preferred_lane_execution_timeout_s', 60.0)),
            retry_cooldown_s=float(config.get('same_goal_retry_cooldown_s', 30.0)))
        self.preferred_lane_future = None
        self.preferred_lane_request = None
        self.preferred_lane_requested_at = None
        self.preferred_lane_response = None
        self.bpp_lane_token = None
        self.preferred_lane_service = None
        self.bpp_parameter_client = None
        self.predicted_paths_future = None
        self.bpp_collision_settings = None
        self.predicted_paths_last_query = 0.0
        if self.bpp_lane_change_enabled:
            self.preferred_lane_service = manager.create_client(
                SetPreferredLane,
                '/planning/mission_planning/manual_lane_change_handler/set_preferred_lane')
            self.bpp_parameter_client = manager.create_client(
                GetParameters,
                '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/get_parameters')
        self.lane_return = None
        self.return_requested = False
        self.approach_limit = None
        self.approach_evidence_at = None
        self.cache = LiveInputs()
        self.root = Path(__file__).resolve().parents[2]
        self.map_hash = hashlib.sha256(Path(manager.args.map_path).read_bytes()).hexdigest()
        from .native_worker import NativeWorker
        worker_config={**config,'carla_host':manager.args.host,'carla_port':manager.args.port}
        self.pool = NativeWorker(manager.args.map_path,self.root,worker_config,
                                 log_path=manager.log_dir/'front-native-worker.log')
        self.worker = None
        self.native = None
        self.native_result = None
        self.native_submitted = 0.
        self.native_token = None
        self.process = None
        self.process_log = None
        self.trace = None
        self.trace_log = None
        self.attempt = None
        self.goal_pose = None
        self.goal_context = None
        self.route_future = None
        self.route_phase = None
        self.route_started = None
        self.route_reply = None
        self.route_before = None
        self.planner_after = math.inf
        self.drive_result = None
        self.start_xy = None
        self.observed_since = None
        self.lead_track_since = None
        self.lead_observation_key = None
        self.lead_evidence_at = None
        self.target_occupied_since = None
        self.last_report = None
        self.closed = False
        self.faulted = False
        self._retired=[]
        self._retired_since={}
        self.inventory_at=0.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # Drop queued old predictions when the policy executor falls behind.
        latest_prediction_qos = QoSProfile(
            depth=1, history=qos_profile_sensor_data.history,
            reliability=qos_profile_sensor_data.reliability,
            durability=qos_profile_sensor_data.durability)
        bpp='/planning/scenario_planning/lane_driving/behavior_planning/'
        specs=[('route','/planning/mission_planning/route',LaneletRoute,latched),
            ('objects','/perception/object_recognition/objects',PredictedObjects,latest_prediction_qos),
            ('signals','/perception/traffic_light_recognition/traffic_signals',TrafficLightGroupArray,qos_profile_sensor_data),
            ('traffic_factor','/planning/planning_factors/traffic_light',PlanningFactorArray,qos_profile_sensor_data),
            ('stop_factor','/planning/planning_factors/stop_line',PlanningFactorArray,qos_profile_sensor_data),
            ('obstacle_cruise','/planning/planning_factors/obstacle_cruise',PlanningFactorArray,qos_profile_sensor_data),
            ('motion_factor','/planning/planning_factors/motion_velocity_planner',PlanningFactorArray,qos_profile_sensor_data),
            ('behavior',bpp+'path_with_lane_id',PathWithLaneId,qos_profile_sensor_data),
            ('validator','/planning/planning_validator/validation_status',PlanningValidatorStatus,qos_profile_sensor_data)]
        for side in ('left','right'):
            specs.extend([('candidate_'+side,'/planning/path_candidate/lane_change_'+side,AutowarePath,qos_profile_sensor_data),
                          ('rtc_'+side,'/planning/cooperate_status/lane_change_'+side,CooperateStatusArray,qos_profile_sensor_data)])
        self.subscriptions=[manager.create_subscription(cls,topic,
            lambda msg,key=key:self.cache.receive(key,msg,time.monotonic()),qos)
            for key,topic,cls,qos in specs]
        self.specs = specs
        self.timer=manager.create_timer(.025 if self.bpp_lane_change_enabled else .2,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.report({'state':'STARTING','map_sha256':self.map_hash,'enabled':True})

    def _poll_predicted_path_setting(self, now):
        """Read, never change, the active BPP safety parameter asynchronously."""
        if not self.bpp_lane_change_enabled:
            return None
        if self.predicted_paths_future is not None and self.predicted_paths_future.done():
            future, self.predicted_paths_future = self.predicted_paths_future, None
            try:
                self.bpp_collision_settings = parse_bpp_lane_change_collision_parameters(
                    future.result().values)
            except Exception as error:
                self.bpp_collision_settings = None
                self.report({'state':'BPP_SAFETY_CONFIG_UNAVAILABLE',
                             'reason':type(error).__name__+':'+str(error)})
        if (self.predicted_paths_future is None and
                now-self.predicted_paths_last_query >= 2.0 and
                self.bpp_parameter_client.service_is_ready()):
            from rcl_interfaces.srv import GetParameters
            request=GetParameters.Request()
            request.names=[
                'lane_change.collision_check.use_all_predicted_paths',
                'lane_change.target_object.unknown',
                'lane_change.collision_check.check_current_lanes']
            self.predicted_paths_future=self.bpp_parameter_client.call_async(request)
            self.predicted_paths_last_query=now
        return self.bpp_collision_settings

    @staticmethod
    def _route_prefers_target(route, source_lane, target_lane):
        return bool(route and source_lane is not None and target_lane is not None and any(
            int(segment.preferred_primitive.id)==int(target_lane) and
            any(int(p.id)==int(source_lane) for p in segment.primitives)
            for segment in route.segments))

    @staticmethod
    def _route_supports_shift(route, source_lane, target_lane, side):
        if route is None or source_lane is None or target_lane is None:
            return False
        for segment in route.segments:
            ids=[int(p.id) for p in segment.primitives]
            if int(source_lane) not in ids:
                continue
            if int(segment.preferred_primitive.id)!=int(source_lane):
                return False
            index=ids.index(int(source_lane))
            target_index=index-1 if side=='left' else index+1
            return 0<=target_index<len(ids) and ids[target_index]==int(target_lane)
        return False

    @staticmethod
    def _goal_matches_selected(route, goal):
        """Fence the preferred-lane request to the GUI's unchanged Goal."""
        try:
            selected=goal['selected_goal']
            if selected.get('frame_id') != 'map': return False
            q=selected['quaternion']
            from geometry_msgs.msg import Pose
            requested=Pose()
            requested.position.x=float(selected['x'])
            requested.position.y=float(selected['y'])
            requested.position.z=float(selected.get('z',0.0))
            requested.orientation.x=float(q.get('x',0.0));requested.orientation.y=float(q.get('y',0.0))
            requested.orientation.z=float(q['z']);requested.orientation.w=float(q['w'])
            return same_pose(route.goal_pose,requested,tolerance=1e-3)
        except (KeyError,TypeError,ValueError,AttributeError):
            return False

    def _send_preferred_lane(self, *, side, source_lane, target_lane, route_uuid, goal_generation,
                             coordinator, goal):
        """Submit one direction-only request through the installed Autoware API."""
        from tier4_external_api_msgs.srv import SetPreferredLane
        with self.manager.mode_coordinator.locked() as state:
            if (state.get('state')!='DRIVING' or state.get('pending') or
                    state.get('drive_inhibit') or self.bpp_lane_token!=self.token() or
                    (self.manager.log_dir/'drive-stop-latch').exists() or
                    getattr(self.manager,'route_transition_inflight',False) or
                    getattr(self.manager,'route_outcome_unknown',False) or
                    route_uuid != self.preferred_lane_request['route_uuid'] or
                    goal_generation != self.token()[1] or
                    not self._goal_matches_selected(self.cache.values['route'][0],goal) or
                    not self._route_supports_shift(self.cache.values['route'][0],
                        source_lane,target_lane,side)):
                raise RuntimeError('PREFERRED_LANE_REQUEST_OWNERSHIP_OR_GOAL_CHANGED')
            if not self.preferred_lane_service.service_is_ready():
                raise RuntimeError('PREFERRED_LANE_SERVICE_UNAVAILABLE')
            request=SetPreferredLane.Request()
            request.lane_change_direction=(SetPreferredLane.Request.LEFT if side=='left'
                                           else SetPreferredLane.Request.RIGHT)
            from route_ownership import send_route
            self.preferred_lane_future=send_route(self.manager.mode_coordinator,'preferred',
                lambda:self.preferred_lane_service.call_async(request),state=state,
                generation=goal_generation,goal=getattr(self.cache.values['route'][0],'goal_pose',goal),
                action='preferred',request=request,directory=self.manager.log_dir,
                source_uuid=self.cache.values['route'][0].uuid.uuid)
            self.preferred_lane_requested_at=time.monotonic()
            self.preferred_lane_response=None
            self.manager.log('front_vehicle_preferred_lane_dispatched',
                route_uuid=route_uuid,goal_generation=goal_generation,side=side,
                target_lane=target_lane,source='front_vehicle_response')

    def _poll_preferred_lane_response(self):
        if self.preferred_lane_future is None or not self.preferred_lane_future.done():
            return None
        future,self.preferred_lane_future=self.preferred_lane_future,None
        try:
            status=future.result().status
            self.preferred_lane_response={'success':bool(status.success),
                'reason':str(status.message),'code':int(status.code)}
        except Exception as error:
            self.preferred_lane_response={'success':False,
                'reason':type(error).__name__+':'+str(error)}
        self.manager.log('front_vehicle_preferred_lane_response',
            route_uuid=(self.preferred_lane_request or {}).get('route_uuid'),
            response=self.preferred_lane_response)
        return self.preferred_lane_response

    def _set_approach_limit(self, speed):
        if self.approach_limit == speed:
            return
        from autoware_internal_planning_msgs.msg import VelocityLimit, VelocityLimitClearCommand
        stamp = self.manager.get_clock().now().to_msg()
        sender = 'front_vehicle_approach'
        if speed is None:
            self.manager.rain_velocity_clear.publish(VelocityLimitClearCommand(
                stamp=stamp, command=True, sender=sender))
        else:
            self.manager.rain_velocity_limit.publish(VelocityLimit(
                stamp=stamp, max_velocity=speed, sender=sender))
        self.approach_limit = speed

    def _update_approach_limit(self, *, now, scene, lead, ego, coordinator):
        if (not lead or scene['classification'] not in ('OBSERVING', 'STOPPED_LEAD')
                or coordinator['state'] != 'DRIVING' or coordinator.get('pending')
                or (self.manager.log_dir/'drive-stop-latch').exists()):
            self._set_approach_limit(None)
            return
        self.approach_evidence_at = now
        cap = stopping_speed_limit(
            lead['gap_m'], reaction_s=self.config['stop_reaction_time_s'],
            deceleration=self.config['comfortable_deceleration_mps2'],
            margin_m=self.config['minimum_standstill_margin_m'])
        if self.approach_limit is not None or ego['speed_mps'] > cap:
            self._set_approach_limit(math.floor(cap * 10) / 10)

    def _route_lane_change_idle(self, now, ros_now):
        for side in ('left', 'right'):
            item = self.cache.values.get('rtc_' + side)
            if item is None or not 0 <= now-item[1] <= .5:
                return False
            if any(not 0 <= ros_now-stamp_seconds(status.stamp) <= .5
                   or status.requested or int(status.state.type) in (0, 1)
                   for status in item[0].statuses):
                return False
        return True

    def _tick_bpp_lane_change(self, *, now, now_ros, route, route_item, goal,
                              coordinator, scene, lead, speed_assessment,
                              candidates, evidence, ego, route_uuid, return_target):
        """Request one in-motion preferred-lane shift; BPP remains the executor."""
        goal_generation=self.token()[1]
        goal_unchanged=(route_uuid == (self.preferred_lane_request or {}).get('route_uuid',route_uuid)
                        and self._goal_matches_selected(route,goal))
        if lead and scene.get('classification') == 'STOPPED_LEAD':
            assessment={'eligible':True,'reason':'PERSISTENT_STOPPED_LEAD',
                        'same_track_duration_s':self.observed_since is not None and
                            now-self.observed_since or 0.0}
        elif lead and scene.get('classification') == 'SLOW_MOVING_LEAD':
            assessment=speed_assessment
        else:
            assessment={'eligible':False,'reason':scene.get('reason','LEAD_NOT_ELIGIBLE')}
        lead_id=lead.get('track_id') if lead else None
        returning = self.return_requested
        return_candidates = [
            item for item in candidates if return_target is not None
            and item['target_lane'] == return_target['target_lane']]
        if (not returning and self.lane_return is not None
                and self.preferred_lane_machine.state == 'COMPLETE'
                and return_candidates and self._route_lane_change_idle(now, now_ros)
                and scene['classification'] == 'CLEAR'
                and coordinator.get('state') == 'DRIVING' and not coordinator.get('pending')):
            returning = True
            self.return_requested = True
            self.preferred_lane_machine.cooldown_until = 0.0
        if not returning:
            candidates = [item for item in candidates if self._route_supports_shift(
                route, item['source_lane'], item['target_lane'], item['side'])]
        if returning:
            candidates = (return_candidates if scene['classification'] == 'CLEAR'
                          and self._route_lane_change_idle(now, ros_now) else [])
            lead_id = self.lane_return.obstacle_id
            assessment = {'eligible': bool(candidates), 'reason': 'ORIGINAL_LANE_RETURN'}
        request_key=(goal_generation, 'return' if returning else 'bypass')
        response=self._poll_preferred_lane_response()
        target=(self.preferred_lane_request or {}).get('target_lane')
        source=(self.preferred_lane_request or {}).get('source_lane')
        route_confirmed=bool(self.preferred_lane_request and
            route_uuid==self.preferred_lane_request['route_uuid'] and
            goal_generation==self.preferred_lane_request['goal_generation'] and
            self._route_prefers_target(route,source,target) and self._goal_matches_selected(route,goal))
        planner_safe=False
        planner_reason='PREFERRED_LANE_REQUEST_NOT_CONFIRMED'
        if route_confirmed and self.preferred_lane_requested_at is not None:
            side=self.preferred_lane_request['side']
            planner_safe,planner_reason=planner_evidence(self.cache,now=now,ros_now=now_ros,
                after=self.preferred_lane_requested_at,side=side,target_lane=target,
                ego_xy=(ego['x'],ego['y']),require_rtc_execution=True)
        current_lane=int(evidence.get('lane_id',-1))
        on_target=bool(self.preferred_lane_request and target is not None and
                       current_lane==int(target) and
                       evidence.get('footprint_inside_current_lane') is True)
        if on_target:
            if self.preferred_lane_machine.completion_since is None:
                self.preferred_lane_machine.completion_since=now
        else:
            self.preferred_lane_machine.completion_since=None
        completed=bool(on_target and self.preferred_lane_machine.completion_since is not None and
                       now-self.preferred_lane_machine.completion_since>=1.0)
        collision_settings=self._poll_predicted_path_setting(now) or {}
        result=self.preferred_lane_machine.tick(now=now,key=request_key,route_uuid=route_uuid,
            lead_id=lead_id,
            assessment=assessment,candidates=candidates,coordinator=coordinator,
            predicted_paths_enabled=collision_settings.get('use_all_predicted_paths') is True,
            unknown_objects_checked=collision_settings.get('unknown_is_collision_target') is True,
            current_lane_objects_checked=collision_settings.get('check_current_lane_objects') is True,
            service_result=response,
            route_preference_confirmed=route_confirmed,planner_safe=planner_safe,
            lane_change_completed=completed,goal_unchanged=goal_unchanged)
        self.report({**result,'maneuver':'return' if returning else 'bypass',
            'approach_limit_mps':self.approach_limit,'scene':scene.get('classification'),
            'moving_lead_speed_assessment':speed_assessment,
            'target_lane':target,'candidate_count':len(candidates),
            'bpp_collision_settings':collision_settings or None,
            'planner_reason':planner_reason,
            'route_uuid':route_uuid,'goal_generation':goal_generation,
            'route_goal_unchanged':goal_unchanged,
            'coordinator_state':coordinator.get('state') if coordinator else None})
        if result.get('action')=='REQUEST_PREFERRED_LANE':
            if returning and not self._route_lane_change_idle(now, now_ros):
                self.preferred_lane_machine.reset(request_key)
                return
            if returning:
                self.return_requested = True
            elif lead and scene['classification'] == 'STOPPED_LEAD':
                self.lane_return = LaneReturnManager(
                    self.token(), coordinator['epoch'], route_uuid,
                    int(result['source_lane']), int(result['target_lane']),
                    lead_id, route_layout(route))

            if self.preferred_lane_future is not None:
                raise RuntimeError('PREFERRED_LANE_REQUEST_ALREADY_PENDING')
            self.preferred_lane_request={
                'route_uuid':route_uuid,'goal_generation':goal_generation,
                'side':result['side'],'source_lane':int(result['source_lane']),
                'target_lane':int(result['target_lane']),
                'lead_id':lead_id,'requested_at':now}
            self.bpp_lane_token=self.token()
            self.preferred_lane_requested_at=now
            try:
                self._send_preferred_lane(side=result['side'],source_lane=result['source_lane'],
                    target_lane=result['target_lane'],
                    route_uuid=route_uuid,goal_generation=goal_generation,
                    coordinator=coordinator,goal=goal)
            except Exception as error:
                self.preferred_lane_response={'success':False,
                    'reason':type(error).__name__+':'+str(error)}
                self.preferred_lane_machine.state='FAILED'
                self.preferred_lane_machine.failure_reason=self.preferred_lane_response['reason']
                self.preferred_lane_machine.cooldown_until=now+self.preferred_lane_machine.retry_cooldown_s

    def report(self, record):
        record={**record,'map_sha256':self.map_hash,'attempt':self.attempt}
        if record != self.last_report:
            self.manager.log('front_vehicle_response',**record)
            self.manager.write_json('front-vehicle-response-status.json',record)
            self.last_report=record

    def token(self):
        state=self.manager.iteration_state()
        return state.get('iteration'),self.manager.goal_generation

    def cancelled(self):
        return (self.closed or self.token()!=self.native_token or
                (self.manager.log_dir/'drive-stop-latch').exists())

    def stop_owner_valid(self):
        state=self.manager.mode_coordinator.snapshot()
        if (state.get('drive_inhibit') or state.get('weather_route_pending') or
                state.get('passenger_route_pending') or
                state.get('weather_mission',{}).get('phase') not in (None,'COMPLETED','CANCELLED') or
                state.get('passenger_mission',{}).get('holds')):
            if self.attempt:raise RuntimeError('OTHER_SAFETY_MISSION_OWNS_EXECUTION')
            self.report({'state':'WAITING_FOR_OTHER_MISSION'});return
        owner,epoch=coordinator_stop_owner(state)
        return (owner=='front_vehicle_response' and epoch==state['epoch'] and
                state['epoch']==self.machine.stop_epoch and state['state']=='HOLD' and
                state['confirmed'] is True and not state['pending'] and not self.cancelled())

    def cancel(self, reason):
        self._set_approach_limit(None)
        # Only stop motion owned by this feature. A later user STOP/new epoch
        # must never be overwritten by this cleanup path.
        state=self.manager.mode_coordinator.snapshot()
        owner,epoch=coordinator_stop_owner(state)
        if (self.attempt and self.drive_result and state['state']=='DRIVING' and
                epoch==self.machine.stop_epoch==state['epoch'] and owner=='front_vehicle_response'):
            from mode_command import GuardedClient
            from autoware_adapi_v1_msgs.srv import ChangeOperationMode
            GuardedClient(self.manager.change_stop.client,self.manager.mode_coordinator,
                'stop',ticket=epoch,source='front_vehicle_response_failure').call_async(ChangeOperationMode.Request())
        if self.attempt:
            self.machine.abort(reason,time.monotonic())
        # Never signal ROS service futures as if this undid remote submission.
        # A late response is fenced by token/epoch, while route uncertainty
        # stays visible in the manager until its normal recovery clears it.
        if self.route_phase:
            self.manager.route_outcome_unknown=True
            current_token=self.token()==self.native_token
            if current_token:self.manager.route_transition_inflight=False
            destination='route-response.json' if current_token else self.attempt+'-cancelled-route.json'
            self.manager.write_json(destination,dict(success=False,code=-1,
                message=reason,outcome='UNKNOWN_FRONT_ROUTE_CANCELLED',
                iteration=self.native_token[0],goal_generation=self.native_token[1]))
        self.route_phase=None
        self._close_process()
        self._close_trace()
        self.report({'state':'CANCELLED','reason':reason})

    def _close_process(self):
        if self.process is not None:
            if self.process.poll() is None:
                state=self.manager.mode_coordinator.snapshot()
                drain=(getattr(self,'process_action',None)=='drive' and
                       any(value['kind']=='drive' for value in state['pending'].values()))
                if drain:
                    # Let the existing mode adapter resolve a submitted service
                    # reply under STOP fencing; killing it would lose that reply.
                    self._retired_since[self.process.pid]=time.monotonic()+35
                else:self.process.send_signal(signal.SIGINT)
                # Reaping is delegated to the timer; never block ROS callbacks.
                self._retired.append(self.process)
            self.process=None
        if self.process_log:
            self.process_log.close(); self.process_log=None

    def _close_trace(self):
        if self.trace is not None:
            if self.trace.poll() is None:
                self.trace.send_signal(signal.SIGINT)
                self._retired.append(self.trace)
            self.trace=None
        if self.trace_log:
            self.trace_log.close();self.trace_log=None

    def _run_mode(self, action, epoch):
        if self.process is not None:
            raise RuntimeError('FEATURE_MODE_REQUEST_ALREADY_RUNNING')
        self.process_log=(self.manager.log_dir/(self.attempt+'-'+action+'.log')).open('a')
        args=[sys.executable,str(self.root/'scripts/run/mode_command.py'),action,
              '--log-dir',str(self.manager.log_dir),'--ticket',str(epoch),
              '--source','front_vehicle_response']
        if action=='drive':args.append('--interactive')
        self.process=subprocess.Popen(args,stdout=self.process_log,stderr=subprocess.STDOUT)
        self.process_action=action
        self.process_started=time.monotonic()

    def _request_route(self, candidate):
        # The coordinator lock serializes submission with user STOP. It is
        # held only for the nonblocking transport call, never while waiting.
        with self.manager.mode_coordinator.locked() as state:
            owner,epoch=coordinator_stop_owner(state)
            if not (owner=='front_vehicle_response' and epoch==self.machine.stop_epoch and
                    epoch==state['epoch'] and state['confirmed'] and state['state']=='HOLD' and
                    not state['pending'] and not self.cancelled()):
                raise RuntimeError('FEATURE_ROUTE_OWNERSHIP_REVOKED')
            if self.manager.route_transition_inflight or self.manager.route_outcome_unknown:
                raise RuntimeError('OTHER_ROUTE_REQUEST_OR_UNKNOWN_OUTCOME')
            if not self.manager.clear_route.service_is_ready() or not self.manager.set_route.service_is_ready():
                raise RuntimeError('ROUTE_SERVICES_NOT_READY')
            from autoware_adapi_v1_msgs.srv import ClearRoute
            from route_ownership import send_route
            self.route_future=send_route(self.manager.mode_coordinator,'gui',lambda:self.manager.clear_route.call_async(ClearRoute.Request()),action='clear',state=state)
        self.manager.route_transition_inflight=True
        self.route_phase='clear'
        self.route_started=time.monotonic()
        self.manager.write_json(self.attempt+'-route-request.json',dict(
            service='/api/routing/set_route_points',allow_goal_modification=False,
            goal=self.goal_context['selected_goal'],waypoints=[candidate['waypoint']],
            iteration=self.native_token[0],goal_generation=self.native_token[1],
            original_route_uuid=self.route_before,source='front_vehicle_response'))
        self.manager.log('front_route_clear_dispatched',attempt=self.attempt,
                         goal_generation=self.native_token[1],candidate=candidate)
        self.manager.write_json('route-response.json',dict(success=False,code=-1,
            message='front-vehicle clear_route pending',iteration=self.native_token[0],
            goal_generation=self.native_token[1]))

    def _poll_route(self, now, route):
        from autoware_adapi_v1_msgs.srv import SetRoutePoints
        from geometry_msgs.msg import Pose
        from .policy import make_set_route_points_request
        if not self.route_phase:
            return
        if not self.stop_owner_valid():
            raise RuntimeError('FEATURE_ROUTE_CANCELLED_BY_STOP_OR_MISSION')
        if now-self.route_started > self.config['route_response_timeout_s']:
            raise TimeoutError('FRONT_'+self.route_phase.upper()+'_UNKNOWN_TIMEOUT')
        if self.route_phase=='await_route':
            if route is None or route_id(route)==self.route_before:
                return
            if not same_pose(route.goal_pose,self.goal_pose):
                raise RuntimeError('RETURNED_ROUTE_GOAL_CHANGED')
            target=self.machine.selected_candidate['target_lane']
            if not any(target in [int(p.id) for p in s.primitives] for s in route.segments):
                raise RuntimeError('RETURNED_ROUTE_MISSES_TARGET_LANE')
            self.route_reply=dict(success=True,goal_matches=True,route_uuid=route_id(route))
            self.planner_after=now
            self.route_phase=None
            self.manager.route_transition_inflight=False
            self.manager.write_json('route-response.json',dict(success=True,code=0,
                message='front-vehicle Route confirmed',iteration=self.native_token[0],
                goal_generation=self.native_token[1]))
            return
        if not self.route_future.done():return
        status=self.route_future.result().status
        self.manager.log('front_route_service_response',attempt=self.attempt,phase=self.route_phase,
                         success=bool(status.success),message=str(status.message))
        if not status.success:raise RuntimeError('FRONT_ROUTE_REJECTED:'+str(status.message))
        if self.route_phase=='clear':
            via=Pose();value=self.machine.selected_candidate['waypoint']
            via.position.x=value['x'];via.position.y=value['y'];via.position.z=self.goal_pose.position.z
            via.orientation.z=math.sin(value['yaw_rad']/2);via.orientation.w=math.cos(value['yaw_rad']/2)
            req=make_set_route_points_request(SetRoutePoints.Request,goal_pose=deepcopy(self.goal_pose),
                waypoint_pose=via,stamp=self.manager.get_clock().now().to_msg())
            with self.manager.mode_coordinator.locked() as state:
                owner,epoch=coordinator_stop_owner(state)
                if (owner!='front_vehicle_response' or epoch!=self.machine.stop_epoch or
                        state['epoch']!=epoch or state['state']!='HOLD' or not state['confirmed'] or
                        state['pending'] or self.cancelled()):
                    raise RuntimeError('FEATURE_SET_ROUTE_REVOKED')
                from route_ownership import send_route
                self.route_future=send_route(self.manager.mode_coordinator,'gui',lambda:self.manager.set_route.call_async(req),goal=req.goal,request=req,state=state)
            self.manager.log('front_route_set_dispatched',attempt=self.attempt,
                goal_generation=self.native_token[1],waypoint=value)
            self.route_phase='set'
        else:
            self.route_phase='await_route'

    def _ensure_trace(self):
        if self.trace is None:
            directory=self.manager.log_dir
            self.trace_log=(directory/(self.attempt+'-trace.log')).open('a')
            self.trace=subprocess.Popen([sys.executable,str(self.root/'scripts/run/interactive_drive_trace.py'),
                '--output',str(directory/(self.attempt+'-drive-trace.jsonl')),
                '--events',str(directory/(self.attempt+'-drive-trace-events.jsonl')),
                '--coordinator-dir',str(directory),'--duration','360'],
                stdout=self.trace_log,stderr=subprocess.STDOUT)
            self.trace_started=time.monotonic()
        if self.trace.poll() is not None:raise RuntimeError('FEATURE_TRACE_EXITED')
        output=self.manager.log_dir/(self.attempt+'-drive-trace.jsonl')
        if output.exists():
            with output.open() as stream:
                first=stream.readline()
            if first and json.loads(first).get('kind')=='trace_started':return True
        if time.monotonic()-self.trace_started>10:raise TimeoutError('FEATURE_TRACE_NOT_READY')
        return False

    def tick(self):
        if not hasattr(self,'_retired'):self._retired=[]
        now=time.monotonic()
        for process in self._retired:
            since=self._retired_since.setdefault(process.pid,now)
            if process.poll() is None and now-since>2:process.kill()
        self._retired=[p for p in self._retired if p.poll() is None]
        if self.closed or self.faulted:return
        try:self._tick()
        except Exception as error:
            self.cancel(type(error).__name__+':'+str(error))
            self.faulted=True
            self.pool.close()
            self._retired.append(self.pool.process)

    def _tick(self):
        now=time.monotonic(); ros_now=self.manager.get_clock().now().nanoseconds*1e-9
        if (self.approach_limit is not None and self.approach_evidence_at is not None
                and now-self.approach_evidence_at > self.config['perception_max_age_s']):
            self._set_approach_limit(None)
        # Watchdogs/reaping must run even if perception or Odometry disappears.
        # Otherwise an absent topic can leave clear_route permanently pending.
        if self.route_phase and now-self.route_started>self.config['route_response_timeout_s']:
            raise TimeoutError('FRONT_'+self.route_phase.upper()+'_UNKNOWN_TIMEOUT')
        if self.worker and now-self.native_submitted>self.config['native_worker_timeout_s']:
            self.pool.close();raise TimeoutError('NATIVE_WORKER_TIMEOUT_NO_ACTION')
        if self.process and self.process.poll() is not None:
            code=self.process.returncode;action=self.process_action;self._close_process()
            if code:raise RuntimeError('FEATURE_'+action.upper()+'_FAILED')
            if action=='drive':self.drive_result={'accepted':True}
        if self.process and now-self.process_started>35:raise TimeoutError('FEATURE_MODE_REQUEST_TIMEOUT')
        if now-self.inventory_at>5:
            rows=[]
            for key,topic,cls,qos in self.specs:
                publishers=self.manager.get_publishers_info_by_topic(topic)
                rows.append(dict(key=key,topic=topic,
                    expected_type=cls.__module__.split('.')[0]+'/msg/'+cls.__name__,
                    subscription_qos=dict(reliability=str(qos.reliability),durability=str(qos.durability)),
                    publishers=[dict(node=p.node_namespace+'/'+p.node_name,type=p.topic_type,
                        reliability=str(p.qos_profile.reliability),durability=str(p.qos_profile.durability))
                        for p in publishers],missing=not publishers))
            self.manager.write_json('front-vehicle-topic-inventory.json',dict(wall=time.time(),topics=rows))
            self.inventory_at=now
        self.cache.receive('odom',self.manager.last_odom_message,
                           self.manager.last_odom_received_at or 0)
        if getattr(self.manager,'last_trajectory_message',None) is not None:
            self.cache.receive('trajectory',self.manager.last_trajectory_message,self.manager.last_trajectory_at)
        route_item=self.cache.values.get('route')
        route=route_item[0] if route_item else None
        odom=self.cache.fresh('odom',now,ros_now)
        objects=self.cache.fresh('objects',now,ros_now)
        if self.attempt and self.cancelled():
            self.cancel('MISSION_CHANGED_OR_USER_STOP');self.attempt=None
        state=self.manager.mode_coordinator.snapshot()
        if (state.get('drive_inhibit') or state.get('weather_route_pending') or
                state.get('passenger_route_pending') or
                state.get('weather_mission',{}).get('phase') not in (None,'COMPLETED','CANCELLED') or
                state.get('passenger_mission',{}).get('holds')):
            if self.attempt:raise RuntimeError('OTHER_SAFETY_MISSION_OWNS_EXECUTION')
            self._set_approach_limit(None)
            self.report({'state':'WAITING_FOR_OTHER_MISSION'});return
        if state.get('state') != 'DRIVING' or state.get('pending'):
            self._set_approach_limit(None)
        if self.lane_return and (self.lane_return.token != self.token()
                or self.lane_return.epoch != state['epoch']
                or (route is not None and self.lane_return.route_uuid != route_id(route))):
            self.lane_return = None
            self.return_requested = False
        if self.attempt and self.machine.state not in ('ABORTED','FAILED','ARRIVED','LANE_CHANGE_COMPLETE'):
            owner,epoch=coordinator_stop_owner(state)
            expected=self.machine.stop_epoch or (self.machine.stop_request_epoch+1)
            # Prior to the STOP subprocess dispatch the old DRIVING epoch is
            # still expected. Any user/new-owner epoch after dispatch wins.
            if state['epoch'] not in (self.machine.stop_request_epoch,expected) or (
                    state['epoch']==expected and owner!='front_vehicle_response'):
                raise RuntimeError('USER_STOP_OR_OTHER_OWNER_REVOKED_FEATURE')
        if not route or not odom or not objects:
            if self.attempt and self.drive_result:
                raise RuntimeError('LOST_PERCEPTION_OR_ODOMETRY_DURING_FEATURE_DRIVE')
            self.report({'state':'WAITING_FOR_INPUT','reason':'ROUTE_FRESH_OBJECTS_ODOMETRY_REQUIRED'})
            return
        p=odom.pose.pose; ego=dict(x=p.position.x,y=p.position.y,z=p.position.z,yaw_rad=yaw(p.orientation),
            speed_mps=abs(odom.twist.twist.linear.x),frame_id=odom.header.frame_id,
            length_m=self.config['ego_length_m'],width_m=self.config['ego_width_m'])
        offset=self.config['ego_center_ahead_of_pose_m']
        ego['x']+=offset*math.cos(ego['yaw_rad'])
        ego['y']+=offset*math.sin(ego['yaw_rad'])
        if ego['frame_id']!='map':raise ValueError('ODOMETRY_FRAME_NOT_MAP')
        if len(objects.objects)>self.config['max_objects']:
            raise ValueError('OBJECT_WORK_BUDGET_EXCEEDED')
        normalized=normalize_predicted_objects(objects,ego,now_ros_sec=ros_now,vehicle_labels=None)
        if not normalized['valid']:
            if self.attempt:raise ValueError(normalized['reason'])
            self.report({'state':'WAITING_FOR_INPUT','reason':normalized['reason']});return
        goal=self.manager.read_json('selected-goal-pose.json')
        if not goal.get('valid'):return
        if self.attempt and goal!=self.goal_context:raise RuntimeError('SELECTED_GOAL_CHANGED')
        ids=sorted({int(p.id) for s in route.segments for p in s.primitives})
        detection = dict(max_range_m=self.config['front_detection_range_m'],
                         ego_length_m=ego['length_m'])
        front=detect_front_vehicles(normalized['objects'],ego,**detection)
        # Unknown and positively classified non-vehicle objects are obstacles,
        # not eligible leads. Keep them visible to the bypass policy so they
        # cannot be collapsed into CLEAR/NO_FRONT_VEHICLE.
        front_nonvehicles=detect_front_nonvehicles(
            normalized['objects'],ego,**detection)
        lead=front[0] if front else None
        key=(self.token(),route_id(route),route_layout(route))
        return_target = None
        if self.lane_return:
            return_target = self.lane_return.target(
                token=self.token(), route_uuid=key[1], route=route,
                lane=self.lane_return.passing_lane, epoch=state['epoch'])
        if self.preferred_lane_machine.state != 'COMPLETE' and not self.return_requested:
            return_target = None
        key = (*key, tuple(sorted(return_target.items())) if return_target else None)
        if self.worker and self.worker.done():
            try:
                result=self.worker.result()
                if (self.worker_key==key and now-self.native_submitted+self.native_input_age
                        <=self.config['native_result_max_age_s']):
                    self.native_result=(key,result,self.native_submitted-self.native_input_age)
            finally:self.worker=None
        if self.worker is None and (self.native_result is None or now-self.native_result[2]>.2):
            selected=goal['selected_goal']
            goal_record={**selected,'lanelet_id':goal['validation']['lanelet_id']}
            self.worker_key=key;self.native_submitted=now
            self.native_input_age=max(normalized['age_s'],ros_now-stamp_seconds(odom.header.stamp))
            if len(normalized['objects'])>self.config['max_objects']:
                raise ValueError('OBJECT_WORK_BUDGET_EXCEEDED')
            self.worker=self.pool.submit((deepcopy(ego),deepcopy(normalized['objects']),
                                          ids,goal_record,deepcopy(lead),return_target))
        if not self.native_result or self.native_result[0]!=key or now-self.native_result[2]>.5:
            reason='NATIVE_EVIDENCE_PENDING'
            if self.worker and now-self.native_submitted>self.config['native_worker_timeout_s']:
                self.pool.close()
                raise TimeoutError('NATIVE_WORKER_TIMEOUT_NO_ACTION')
            self.report({'state':'WAITING_FOR_NATIVE','reason':reason});return
        evidence=self.native_result[1]
        if evidence.get('lane_id') is None:
            self.report({'state':'WAITING_FOR_NATIVE','reason':'CURRENT_LANE_AMBIGUOUS'})
            return
        if any(item['map_sha256']!=self.map_hash for item in evidence['candidates']):
            raise RuntimeError('NATIVE_MAP_VERSION_MISMATCH')
        if math.hypot(ego['x']-evidence['ego_xy'][0],ego['y']-evidence['ego_xy'][1])>.5:
            self.native_result=None;return
        allowed_ids={obj['track_id'] for obj in evidence['objects']}
        front=[obj for obj in front if obj['track_id'] in allowed_ids]
        lead=front[0] if front else None
        track=lead['track_id'] if lead else None
        observation_key=(key[0],key[1],track)
        if (observation_key != self.lead_observation_key
                or self.lead_evidence_at is None
                or now-self.lead_evidence_at > self.config['perception_max_age_s']):
            self.lead_observation_key=observation_key
            self.lead_track_since=now if track is not None else None
            self.observed_since=None
        self.lead_evidence_at = now
        if lead and lead['speed_mps'] <= self.config['stopped_lead_speed_mps']:
            if self.observed_since is None:self.observed_since=now
        else:
            self.observed_since=None
        duration=now-(self.observed_since if self.observed_since is not None else now)
        track_duration=now-(self.lead_track_since if self.lead_track_since is not None else now)
        signals=self.cache.fresh('signals',now,ros_now)
        factors=[self.cache.fresh(k,now,ros_now) for k in ('traffic_factor','stop_factor')]
        traffic=normalize_traffic_context(signals,factors,now_ros_sec=ros_now,
            relevant_signal_group_ids=evidence['signals'],route_map_match=True) if signals and all(factors) else {'valid':False}
        if lead:lead['ego_speed_mps']=ego['speed_mps']
        scene=classify_front_scene(front_vehicles=front,stopped_duration_s=duration,
            traffic_signal=traffic.get('traffic_signal'),traffic_factors=traffic.get('traffic_factors'),
            stopped_vehicle_count=sum(obj['speed_mps']<=self.config['stopped_lead_speed_mps'] for obj in front),
            signal_age_s=traffic.get('signal_age_s'),factor_age_s=max(traffic.get('factor_ages_s') or [math.inf]),
            traffic_context_valid=traffic.get('valid') is True,
            stopped_speed_mps=self.config['stopped_lead_speed_mps'],
            observation_s=self.config['stopped_lead_observation_s'],
            front_nonvehicles=front_nonvehicles)
        reference_path=self.cache.fresh('behavior',now,ros_now)
        route_reference=(route_reference_speed(reference_path,
            ego_xy=(ego['x'],ego['y']),route_lane_ids=ids)
            if reference_path else {'valid':False,'reason':'BPP_REFERENCE_PATH_NOT_FRESH'})
        final_path=self.cache.fresh('trajectory',now,ros_now)
        final_speed=trajectory_speed_at_ego(final_path,ego_xy=(ego['x'],ego['y']))
        road_limit=evidence.get('road_speed_limit_mps')
        speed_assessment={'eligible':False,'reason':'NO_MOVING_LEAD'}
        if lead and lead['speed_mps'] > self.config['stopped_lead_speed_mps']:
            reasons=[]
            if scene['classification'] in ('SIGNAL_WAIT','CONGESTION','UNKNOWN'):
                reasons.append(scene['classification'])
            obstacle_factors=self.cache.fresh('obstacle_cruise',now,ros_now)
            lead_id=bytes.fromhex(lead['track_id'])
            obstacle_factor_matches=bool(obstacle_factors and any(
                item.behavior in (2,3) and any(
                    bytes(factor.object_id.uuid)==lead_id
                    for factor in item.safety_factors.factors)
                for item in obstacle_factors.factors))
            if (route_reference.get('valid') and final_speed.get('valid') and
                    final_speed['speed_mps'] < route_reference['speed_mps'] and
                    not obstacle_factor_matches):
                # This can be a curve, traffic, or another downstream cap.
                # Without a matching obstacle factor do not attribute it to
                # the lead and do not declare a bypass need.
                reasons.append('DOWNSTREAM_SPEED_CAP_NOT_ATTRIBUTED_TO_LEAD')
            other_factor_array=self.cache.fresh('motion_factor',now,ros_now)
            if other_factor_array:
                modules=sorted({str(factor.module) for factor in other_factor_array.factors
                    if factor.behavior in (2,3) and factor.module not in
                    ('obstacle_cruise','obstacle_stop','obstacle_slow_down')})
                for module in modules:
                    reasons.append('CURVE_SPEED_LIMIT_ACTIVE' if 'curve' in module.lower()
                                   else 'OTHER_MOTION_PLANNER_FACTOR_ACTIVE:'+module)
            speed_assessment=assess_moving_lead_need(
                lead_speed_mps=lead['speed_mps'],ego_speed_mps=ego['speed_mps'],
                gap_m=lead['gap_m'],road_speed_limit_mps=road_limit,
                route_reference_speed_mps=(route_reference.get('speed_mps')
                                           if route_reference.get('valid') else None),
                same_track_duration_s=track_duration,
                competing_slowdown_reasons=reasons,
                minimum_speed_deficit_mps=self.config.get('moving_lead_min_speed_deficit_mps'),
                minimum_observation_s=self.config.get('moving_lead_observation_s'),
                following_gap_m=self.config.get('moving_lead_max_following_gap_m'))
            if speed_assessment.get('eligible') is True:
                scene['classification']='SLOW_MOVING_LEAD'
                scene['reason']=speed_assessment['reason']
        self._poll_route(now,route)
        candidate=self.machine.selected_candidate
        safe,why=False,'NO_SELECTED_CANDIDATE'
        if candidate:
            safe,why=planner_evidence(self.cache,now=now,ros_now=ros_now,after=self.planner_after,
                side=candidate['side'],target_lane=candidate['target_lane'],ego_xy=(ego['x'],ego['y']))
            if scene['classification']!='STOPPED_LEAD' or not any(
                    item['target_lane']==candidate['target_lane'] and item['side']==candidate['side']
                    for item in evidence['candidates']):
                safe,why=False,'LIVE_LEAD_TRAFFIC_OR_ADJACENT_EVIDENCE_CHANGED'
        on_target=bool(candidate and evidence['lane_id']==candidate['target_lane'] and
                       evidence.get('footprint_inside_current_lane') is True and lead is None)
        if not on_target:self.target_occupied_since=None
        elif self.target_occupied_since is None:self.target_occupied_since=now
        completed=bool(on_target and now-self.target_occupied_since>=1.)
        if self.bpp_lane_change_enabled:
            # Clustering can observe a stopped car without assigning a vehicle label.
            # Use its native same-lane match only for braking; BPP still uses the
            # unchanged vehicle classification, observation and traffic gates.
            unclassified = [
                obj for obj in normalized['objects']
                if obj['track_id'] in allowed_ids and not obj['classification_known']
                and obj['speed_mps'] <= self.config['stopped_lead_speed_mps']
            ]
            braking_obstacles = detect_front_nonvehicles(
                unclassified, ego, **detection, max_heading_error_deg=180.)
            brake_lead, brake_scene = lead, scene
            if braking_obstacles and (lead is None or braking_obstacles[0]['gap_m'] < lead['gap_m']):
                brake_lead = braking_obstacles[0]
                brake_scene = {'classification': 'OBSERVING'}
            self._update_approach_limit(
                now=now, scene=brake_scene, lead=brake_lead, ego=ego, coordinator=state)
            self._tick_bpp_lane_change(now=now,now_ros=ros_now,route=route,
                route_item=route_item,goal=goal,coordinator=state,scene=scene,lead=lead,
                speed_assessment=speed_assessment,candidates=evidence['candidates'],
                evidence=evidence,ego=ego,route_uuid=route_id(route),
                return_target=return_target)
            return
        action=self.machine.tick(now=now,route_uuid=route_id(route),goal_generation=key[0][1],
            mission_id=key[0][0],perception_age=normalized['age_s'],
            odometry_age=ros_now-stamp_seconds(odom.header.stamp),front_scene=scene,
            candidates=evidence['candidates'],coordinator=state,route_result=self.route_reply,
            planner_route_uuid=route_id(route),planner_safe=safe,drive_result=self.drive_result,
            lane_change_completed=completed,route_arrived=self.manager.route_state==3,
            route_progress_m=(math.dist(self.start_xy,(ego['x'],ego['y'])) if self.start_xy else 0),
            ego_speed_mps=ego['speed_mps'])
        self.report({**action,'scene':scene['classification'],'planner_reason':why,
                     'coverage_verified':self.config.get('adjacent_coverage_verified') is True,
                     'moving_lead_speed_assessment':speed_assessment,
                     'route_reference_speed':route_reference,
             'final_trajectory_speed_diagnostic':final_speed,
             'obstacle_cruise_matches_lead':obstacle_factor_matches if lead and lead['speed_mps'] > self.config['stopped_lead_speed_mps'] else False,
                     'road_speed_limit_mps':road_limit,
                     'lead_track_duration_s':track_duration})
        command=action.get('action')
        if command=='REQUEST_COORDINATED_STOP':
            self.native_token=self.token();self.goal_context=deepcopy(goal)
            self.goal_pose=deepcopy(route.goal_pose);self.route_before=route_id(route)
            self.start_xy=(ego['x'],ego['y'])
            self.attempt='front-'+uuid.uuid4().hex
            self._run_mode('stop',action['ticket_epoch'])
        elif command=='REQUEST_AUTOWARE_ROUTE':self._request_route(action['candidate'])
        if self.machine.state=='REQUESTING_COORDINATED_DRIVE' and self.process is None and self.drive_result is None:
            if not self.stop_owner_valid() or not safe:return
            if not self._ensure_trace():return
            self.manager.write_json('front-vehicle-drive-receipt.json',dict(epoch=self.machine.stop_epoch,
                goal_context=self.goal_context,route_uuid=route_id(route),map_sha256=self.map_hash,
                side=candidate['side'],target_lane=candidate['target_lane'],
                map_path=str(self.manager.args.map_path),
                created_monotonic=now,attempt=self.attempt,planner_checks_passed=True))
            self._run_mode('drive',self.machine.stop_epoch)
        if self.machine.state in ('ABORTED','FAILED','ARRIVED','LANE_CHANGE_COMPLETE'):
            if self.machine.state in ('ABORTED','FAILED'):
                self.cancel(self.machine.failure_reason or 'FEATURE_FAILED')
            self._close_trace()

    def close(self):
        self.cancel('MANAGER_SHUTDOWN');self.closed=True
        self.pool.close()
        for process in self._retired+[self.pool.process]:
            try:process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=1)
