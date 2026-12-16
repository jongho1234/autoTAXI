"""Transport/ownership adapter over the EXISTING stationary passenger FSM.

No second mission FSM. No control commands, route planning algorithms or weather
executor instance. ROS transports and existing GUI admission are explicit ports.
"""
from dataclasses import replace
import copy,uuid,threading
from .virtual_service import VirtualScope
from .virtual_meeting_point_selection import RouteAcceptance,CandidateBinding
from .native_manoeuvre import goal_pose
from pull_over.passenger_workflow import PassengerWorkflow
from route_ownership import RouteOwnership


class PassengerExecutionAdapter:
    def __init__(self,service,bindings,selection,*,hold,context,route_transport,gui_drive=None,pickup_approach=False,call_hold=None):
        self.call_hold=call_hold or hold
        self.pickup_approach=pickup_approach
        self.service=service;self.bindings=bindings;self.selection=selection
        self.hold,self.context,self.transport,self.gui_drive=hold,context,route_transport,gui_drive
        self.workflow=PassengerWorkflow(bindings.co);self.lock=threading.RLock()
        self.planning=None;self.inflight_request_id=None;self.seen={};self.paused_weather=False;self.rejected_candidates=set();self.original_goal=None;self.cancelled_requests=set()
    def call(self,data):
        with self.lock:
            if not self.service.settings.enabled:return dict(state='DISABLED')
            if data['request_id']in self.cancelled_requests:return dict(state='CANCELLED')
            if data['request_id']in self.seen:
                if data!=self.seen[data['request_id']]:raise ValueError('REQUEST_ID_PAYLOAD_CONFLICT')
                return self.service.snapshot()
            cfg=RouteOwnership(self.bindings.co).settings()
            if cfg is None:raise RuntimeError('SHARED_ROUTE_FENCE_REQUIRED')
            before=self.bindings.co.snapshot()
            if before.get('weather_mission',{}).get('phase')not in (None,'COMPLETED','CANCELLED'):
                raise RuntimeError('WEATHER_HANDOFF_UNRESOLVED')
            self.inflight_request_id=data['request_id']
            # Existing GUI HOLD must finish; this callback may never fabricate confirmation.
            hold_epoch=self.call_hold()
            if data['request_id']in self.cancelled_requests:return dict(state='CANCELLED')
            ctx=self.context();self.original_goal=copy.deepcopy(ctx['original_goal'])
            if self.pickup_approach and (not isinstance(self.original_goal,dict)or self.original_goal.get('valid')is not True):raise RuntimeError('SET_START_AND_NORMAL_GOAL_B_FIRST')
            import time
            if ctx.get('weather_clear')is not True or not 0<=time.monotonic()-ctx.get('weather_observed_at',0)<1.:
                self.pending_weather_request=copy.deepcopy(data)
                return dict(state='BLOCKED_FRESH_CLEAR_WEATHER_REQUIRED',request_context_preserved=True)
            mission='passenger-'+uuid.uuid4().hex
            legacy=dict(mission_id=mission,request_id=data['request_id'],request_type='PICKUP',
                request_generation=1,target_pose=[data['pickup']['x'],data['pickup']['y'],0.],next_destination=[data['dropoff']['x'],data['dropoff']['y'],0.])
            state=self.workflow.request(legacy,expected_epoch=hold_epoch if self.pickup_approach else None)
            import time
            self.workflow.weather(ctx.get('weather_clear')is True,fresh=0<=time.monotonic()-ctx.get('weather_observed_at',0)<1.)
            with self.bindings.co.locked()as s:
                m=s['passenger_mission'];m.update(flow='PICKUP_APPROACH_ONLY'if self.pickup_approach else'STATIONARY_VIRTUAL',request_generation=1,
                    call_request=copy.deepcopy(data),suspended_normal_goal=self.original_goal,resume_normal_goal=False)
                self.bindings.co.write(s)
            scope=VirtualScope(ctx['session_id'],ctx['world_id'],ctx['ego_id'],mission,data['request_id'],1,state['epoch'],
                               self.bindings.sites.shoulders.sha256,self.bindings.sites.shoulders.vehicle_sha256)
            if self.pickup_approach:
                self.seen[data['request_id']]=copy.deepcopy(data)
                return self.service.request_pickup_approach(data,scope)
            self.service.request(data,scope);self.seen[data['request_id']]=copy.deepcopy(data)
            # Backend scope follows a verified registered HOLD, never a forged confirmed value.
            self.service.npc.backend.epoch=scope.epoch
            return self.service.spawn_waiting()
    def weather_guard(self):
        s=self.bindings.co.snapshot();w=s.get('weather_mission',{})
        if w.get('phase')not in (None,'COMPLETED','CANCELLED') or (s.get('last_stop_source',{}).get('source')=='weather_workflow' and self.service.scope and s['epoch']!=self.service.scope.epoch):
            self.paused_weather=True
            if s['state']not in ('HOLD','STOPPING'):self.hold()
            return dict(state='BLOCKED_WEATHER_HANDOFF',request_context_preserved=True,resume_blocked=True)
        if self.paused_weather:
            return dict(state='BLOCKED_WEATHER_RESUME_HANDOFF',request_context_preserved=True,resume_blocked=True)
        return None
    def plan_leg(self):
        with self.lock:
            if not self.service.settings.enabled:return dict(state='DISABLED')
            paused=self.weather_guard()
            if paused:return paused
            if self.planning:
                self.transport.poll(self.planning['record'])
                return dict(state='NATIVE_REQUEST_PENDING_NO_DUPLICATE')
            phase=self.service.phase
            if phase not in ('NPC_WAITING','PICKUP_APPROACH_PENDING','VIRTUAL_ONBOARD'):raise RuntimeError('NO_PASSENGER_LEG_TO_PLAN')
            kind='PICKUP'if phase in ('NPC_WAITING','PICKUP_APPROACH_PENDING')else'DROPOFF'
            target=self.service.spawn_position if kind=='PICKUP'else tuple(self.service.request_data['dropoff'][k]for k in ('x','y','z'))
            if self.service.scope.request_id in self.cancelled_requests:raise RuntimeError('USER_CANCELLED')
            if not self.workflow.snapshot().get('weather_clear'):raise RuntimeError('FRESH_CLEAR_WEATHER_REQUIRED')
            reference=tuple(self.service.request_data['pickup'if kind=='PICKUP'else'dropoff'][k]for k in ('x','y','z'))
            result=self.selection.prepare(target,self.service.scope,kind=kind,request_reference=reference,excluded_keys={key for leg,key in self.rejected_candidates if leg==kind})
            if not result['candidates']:return result
            candidate=result['candidates'][0]
            binding=CandidateBinding(self.service.scope,kind,candidate,tuple(target))
            token=uuid.uuid4().hex
            # Native planning in HOLD precedes a fully validated VirtualStopPlan.
            # It is NEVER a Drive permission and may be rejected by native APIs.
            if self.service.scope.request_id in self.cancelled_requests:raise RuntimeError('USER_CANCELLED')
            record=self.transport.submit(binding,token,self.workflow)
            self.planning=dict(binding=binding,token=token,record=record)
            return dict(state='NATIVE_PLANNING_REQUESTED',kind=kind,candidate=candidate.key)
    def reject_known_native_candidate(self):
        with self.lock:
            p=self.planning
            if not p or p['record'].get('stage')!='set' or p['record'].get('settled')is not True or p['record'].get('accepted')is not False:
                raise RuntimeError('NATIVE_OUTCOME_NOT_DEFINITIVE')
            self.rejected_candidates.add((p['binding'].kind,p['binding'].candidate.key));self.planning=None
            return dict(state='DEFINITIVE_NATIVE_CANDIDATE_REJECTED')

    def accept_validated_native(self,plan,accepted_route_uuid,request_token):
        with self.lock:
            if self.weather_guard():raise RuntimeError('WEATHER_HANDOFF_UNRESOLVED')
            p=self.planning
            if not p or request_token!=p['token']or plan.candidate!=p['binding'].candidate or plan.scope!=self.service.scope:
                raise RuntimeError('STALE_OR_OTHER_NATIVE_PLAN')
            if accepted_route_uuid!=uuid.UUID(request_token).hex:raise RuntimeError('NATIVE_ROUTE_UUID_MISMATCH')
            self.transport.require_accepted(p['record'],accepted_route_uuid)
            plan.validate(self.service.settings,phase='pickup_approach'if self.pickup_approach else'pickup_entry'if plan.kind=='PICKUP'else'complete') # mandatory geometry/Native/scene/permission/exit gates
            with self.bindings.co.locked()as state:
                m=self.workflow._check(state,self.service.scope.epoch)
                m['route_uuid']=accepted_route_uuid;self.bindings.co.write(state)
            self.service.prepare_route(plan,request_token=request_token)
            result=self.service.accept_route(plan,RouteAcceptance(plan.scope,plan.kind,plan.key,accepted_route_uuid,
                                       'CURRENT_ACK_ROUTE_AND_VALIDATED_NATIVE_PLAN',request_token))
            self.planning=None;return result
    def drive_with_existing_admission(self,receipt):
        with self.lock:
            if not self.service.settings.enabled:raise RuntimeError('VIRTUAL_PASSENGER_DEFAULT_OFF')
            if self.weather_guard():raise RuntimeError('WEATHER_HANDOFF_UNRESOLVED')
            if self.gui_drive is None:raise RuntimeError('EXISTING_PASSENGER_GUI_ADMISSION_PORT_UNAVAILABLE')
            scope=self.service.scope;route=self.service.route
            if scope.request_id in self.cancelled_requests:raise RuntimeError('USER_CANCELLED')
            if route is None or receipt.get('route_uuid')!=list(uuid.UUID(route.route_uuid).bytes):raise RuntimeError('ADMISSION_ROUTE_CHANGED')
            epoch=self.workflow.release_admitted_drive(scope.epoch,receipt)
            self.service.scope=replace(scope,epoch=epoch)
            if self.service.npc is not None:self.service.npc.backend.epoch=epoch
            self.gui_drive() # existing GUI/Coordinator checks still own actual Drive
            return self.service.observe_drive_admitted()
    def observe_arrival(self,frame,inputs):
        """Adopt only existing formal arrival STOP, then record actual stop proof."""
        from .live_data import completion_input
        with self.lock:
            if self.weather_guard():raise RuntimeError('WEATHER_HANDOFF_UNRESOLVED')
            service=self.service;old=service.scope;state=self.bindings.co.snapshot()
            if service.phase not in ('PICKUP_EN_ROUTE','DROPOFF_EN_ROUTE'):raise RuntimeError('NO_EXPECTED_PASSENGER_ARRIVAL')
            if state['state']!='HOLD'or state.get('confirmed')is not True:return dict(state='WAITING_NORMAL_HOLD')
            scope=old if state['epoch']==old.epoch else replace(old,epoch=old.epoch+1)
            if state['epoch']!=scope.epoch:raise RuntimeError('UNEXPECTED_STOP_EPOCH')
            if frame['route_uuid']!=service.route.route_uuid:raise RuntimeError('ARRIVAL_ROUTE_CHANGED')
            plan=service.plan
            if plan.candidate.stop_strategy=='RIGHTMOST_LANE_STOP':
                probe=self.bindings.rightmost_completion;road=int(plan.candidate.lanelet_id)
            else:
                probe=self.bindings.completion;roads=self.bindings.sites.shoulders.rows[plan.candidate.lanelet_id]['adjacent_roads']
                if len(roads)!=1:raise RuntimeError('UNIQUE_ADJACENT_ROAD_REQUIRED')
                road=int(roads[0])
            sample=completion_input(scope,frame,inputs.preceding('odom',frame['sim_time']),inputs.latest('debug'))
            evidence=probe.physical_evidence(scope,plan,service.route.route_uuid,road,sample)
            if evidence is None:return dict(state='WAITING_STABLE_STOP')
            if scope!=old:
                self.workflow.adopt_arrival_stop(old.epoch,evidence[0].stable_physical_stop)
                service.adopt_arrival_scope(scope)
                if service.npc is not None:service.npc.backend.epoch=scope.epoch
            result=probe.record(scope,plan,service.route.route_uuid,road,sample)
            if self.pickup_approach and result.get('state','').endswith('EVIDENCE_READY'):
                service.phase='PICKUP_APPROACH_STOPPED';service.reason='PICKUP_APPROACH_COMPLETE_NO_BOARDING'
            return result

    def step(self):
        with self.lock:
            if not self.service.settings.enabled:return dict(state='DISABLED')
            paused=self.weather_guard()
            if paused:return paused
            if self.service.scope and self.service.scope.request_id in self.cancelled_requests:
                return self.service.cancel('USER_CANCELLED')
            ctx=self.context()
            import time
            clear=ctx.get('weather_clear')is True and 0<=time.monotonic()-ctx.get('weather_observed_at',0)<1.
            if not clear:
                self.paused_weather=True
                if self.bindings.co.snapshot()['state']not in ('HOLD','STOPPING'):self.hold()
                return dict(state='BLOCKED_WEATHER_HANDOFF',request_context_preserved=True,resume_blocked=True)
            self.workflow.weather(True,fresh=True)
            before=self.service.phase;result=self.service.tick()
            if self.service.phase=='VIRTUAL_ONBOARD'and before!='VIRTUAL_ONBOARD':
                e=self.service.scope.epoch
                stopped=self.service._stopped()
                strategy=self.service.plan.candidate.stop_strategy
                self.workflow.arrived(e,physical_confirmed=stopped.stable_physical_stop,
                    inside_shoulder=strategy=='SHOULDER_STOP',inside_rightmost=strategy=='RIGHTMOST_LANE_STOP')
                self.workflow.completion_event(dict(mission_id=self.service.scope.mission_id,request_id=self.service.scope.request_id,
                    event='BOARDING_COMPLETE',event_id=result['event_id']),e)
                if not self.workflow.departure_ready(e):raise RuntimeError('DEPARTURE_OWNERSHIP_OR_WEATHER_BLOCKED')
            if self.service.phase=='COMPLETED':self.workflow.close(completed=True,keep_hold=True)
            return result
    def cancel(self,request_id):
        self.cancelled_requests.add(request_id)
        with self.lock:
            if request_id==self.inflight_request_id:
                self.inflight_request_id=None;self.pending_weather_request=None
            if self.service.scope and request_id==self.service.scope.request_id:
                self.service.cancel('USER_CANCELLED');self.hold();self.workflow.close(completed=False)
            # Do not clear uncertain ROS Futures or automatically remove NPC.
            return self.service.snapshot()


class PassengerNativeRosTransport:
    """Actual installed ROS Native service clients, fenced by PassengerWorkflow."""
    def __init__(self,node):
        from autoware_planning_msgs.srv import SetWaypointRoute
        self.node=node;self.client=node.create_client(SetWaypointRoute,'/planning/set_waypoint_route')
        self.routes={};self.route_times={};self.routing_state=None
        from autoware_adapi_v1_msgs.msg import RouteState
        from rclpy.qos import QoSProfile,DurabilityPolicy
        from autoware_adapi_v1_msgs.srv import ClearRoute
        self.unset_state=RouteState.UNSET
        self.clear=node.create_client(ClearRoute,'/api/routing/clear_route')
        self.state_subscription=node.create_subscription(RouteState,'/api/routing/state',lambda m:setattr(self,'routing_state',m.state),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        from autoware_planning_msgs.msg import LaneletRoute
        from rclpy.qos import QoSProfile,DurabilityPolicy
        self.subscription=node.create_subscription(LaneletRoute,'/planning/mission_planning/route',self.observe,
                QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    def observe(self,route):
        self.latest_route_uuid=bytes(route.uuid.uuid).hex();self.routes[self.latest_route_uuid]=route
        import time
        self.route_times[self.latest_route_uuid]=time.monotonic()
    def submit(self,binding,token,workflow):
        from autoware_planning_msgs.srv import SetWaypointRoute
        from rosidl_runtime_py.set_message import set_message_fields
        if not self.client.service_is_ready():raise RuntimeError('NATIVE_ROUTE_SERVICE_NOT_READY')
        request=SetWaypointRoute.Request();request.header.frame_id='map';request.header.stamp=self.node.get_clock().now().to_msg()
        request.uuid.uuid=list(uuid.UUID(token).bytes);set_message_fields(request.goal_pose,goal_pose(binding))
        request.allow_modification=binding.candidate.stop_strategy=='SHOULDER_STOP'
        if self.routing_state is None:raise RuntimeError('NATIVE_ROUTING_STATE_REQUIRED')
        import time
        record=dict(created_at=time.monotonic(),workflow=workflow,scope=binding.scope,request=request,settled=False,accepted=False)
        if self.routing_state!=self.unset_state:
            from autoware_adapi_v1_msgs.srv import ClearRoute
            if not self.clear.service_is_ready():raise RuntimeError('NATIVE_CLEAR_SERVICE_NOT_READY')
            clear=ClearRoute.Request();route_token,future=workflow.route(lambda:self.clear.call_async(clear),binding.scope.epoch,request=clear,action='clear')
            record.update(stage='clear',token=route_token,future=future)
        else:self._set(record)
        return record
    def _set(self,record):
        import time
        record['created_at']=time.monotonic();record['requested_at']=record['created_at'];record['request'].header.stamp=self.node.get_clock().now().to_msg()
        record['request_sim_time']=record['request'].header.stamp.sec+record['request'].header.stamp.nanosec*1e-9
        token,future=record['workflow'].route(lambda:self.client.call_async(record['request']),record['scope'].epoch,request=record['request'])
        record.update(stage='set',token=token,future=future)
    def poll(self,record):
        import time
        if record.get('settled'):return record
        if time.monotonic()-record['created_at']>8 and (record['stage']=='await_unset'or not record['future'].done()):
            record['outcome']='UNKNOWN_TIMEOUT';raise TimeoutError('NATIVE_OUTCOME_UNCONFIRMED_JOURNAL_RETAINED')
        if record['stage']=='clear'and record['future'].done():
            response=record['future'].result()
            if not record['workflow'].route_done(record['token'],record['scope'].epoch,response.status.success):
                record.update(settled=True,accepted=False);raise RuntimeError('NATIVE_CLEAR_REJECTED')
            record.update(stage='await_unset')
        if record['stage']=='await_unset'and self.routing_state==self.unset_state:self._set(record)
        return record
    def require_accepted(self,record,route_uuid):
        self.poll(record)
        if record['stage']in ('clear','await_unset'):raise RuntimeError('NATIVE_CLEAR_PENDING')
        if not record['settled']:
            future=record['future']
            if not future.done():raise RuntimeError('NATIVE_ROUTE_RESPONSE_PENDING')
            import time
            response=future.result() # exceptions leave uncertainty; never blind retry
            record['accepted']=record['workflow'].route_done(record['token'],record['scope'].epoch,response.status.success)
            record['response_at']=time.monotonic();record['settled']=True
        if not record['accepted']or route_uuid not in self.routes or getattr(self,'latest_route_uuid',None)!=route_uuid:raise RuntimeError('NATIVE_ACK_AND_ROUTE_TOPIC_REQUIRED')
        return self.routes[route_uuid]


def build_execution(node,log_dir,world,ego,*,safety_scope,context,gui_hold,gui_drive=None):
    """Assemble concrete existing CARLA backend, bindings and Native ROS clients.

    Caller supplies the existing fresh stop sampler and GUI command ports, not
    steering/actuation. Missing formal Drive admission remains a hard blocker.
    """
    from pathlib import Path
    from drive_stop_coordinator import Coordinator
    from .live_data import LivePassengerBindings
    from .npc import PassengerNpc
    from .virtual_carla_npc import CarlaStationaryNpcBackend
    from .virtual_service import StationaryVirtualPassenger,VirtualSettings
    root=Path(__file__).resolve().parents[2];co=Coordinator(log_dir);ctx=context()
    settings=VirtualSettings.load(root/'config/passenger_virtual_service.yaml')
    if settings.enabled:
        from coordinator_deployment import session_verified
        session_verified(log_dir)
    bindings=LivePassengerBindings(ctx['map_path'],root,co)
    selection=bindings.connect_stop_selection(world)
    backend=CarlaStationaryNpcBackend(world,ego,safety_scope=safety_scope,session_id=ctx['session_id'],
        epoch=co.snapshot()['epoch'],directory=co.directory/'passenger-npc',current_world_id=lambda:world.id,use_mapped_sidewalk=True)
    npc=PassengerNpc(backend)
    service=StationaryVirtualPassenger(settings=settings,npc=npc,authority=bindings.authority)
    def completion():
        return bindings.rightmost_completion if service.plan.candidate.stop_strategy=='RIGHTMOST_LANE_STOP'else bindings.completion
    service.stop_observer=lambda scope,route:completion().stop_observer(scope,route)
    service.body_check=lambda scope,plan,obs:completion().body_check(scope,plan,obs)
    return PassengerExecutionAdapter(service,bindings,selection,hold=gui_hold,context=context,
                                     route_transport=PassengerNativeRosTransport(node),gui_drive=gui_drive)


def attach_execution(node,adapter,*,plan_validator=None,admission=None,arrival_inputs=None,lock_held=False):
    """Real RViz request/cancel subscriptions. Serialized worker, same NPC lock.

    The callback validates current ACK/Path/scene/permission into the existing
    VirtualStopPlan. No test provider or implicit approval is installed here.
    """
    import fcntl,json
    from concurrent.futures import ThreadPoolExecutor
    from std_msgs.msg import String
    directory=adapter.bindings.co.directory/'passenger-npc';directory.mkdir(exist_ok=True)
    lock=None
    if not lock_held:
        lock=(directory/'adapter.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    worker=ThreadPoolExecutor(max_workers=1);pending=[]
    status=node.create_publisher(String,'/interactive/passenger/status',10)
    def emit(value):
        import time,json
        key=value.get('request_id')or(adapter.service.scope.request_id if adapter.service.scope else adapter.inflight_request_id)
        value=dict(value,request_id=key,wall=time.time())
        with (directory/'execution-events.jsonl').open('a')as f:f.write(json.dumps(value,default=str)+'\n')
        status.publish(String(data=json.dumps(value,default=str)))
    def submit(fn,*,always=False):
        pending[:]=[f for f in pending if not f.done()]
        if not always and pending:return
        def run():
            try:emit(fn())
            except Exception as error:
                if adapter.service.scope and adapter.bindings.co.snapshot()['state']not in ('HOLD','STOPPING'):
                    try:adapter.hold()
                    except Exception as stop_error:emit(dict(state='STOP_UNCONFIRMED',reason=str(stop_error)))
                emit(dict(state='BLOCKED',reason=str(error),drive_sent=False))
        pending.append(worker.submit(run))
    def tick():
        if not adapter.service.settings.enabled:return
        if adapter.service.phase=='IDLE'and getattr(adapter,'pending_weather_request',None):
            emit(dict(state='BLOCKED_FRESH_CLEAR_WEATHER_REQUIRED',reason='Call was not executed; a new explicit Call is required',requires_new_call=True));return
        if adapter.service.phase=='IDLE':
            emit(dict(state='WAITING_USER_CALL',reason='Pickup approach only; no NPC/boarding/dropoff'if adapter.pickup_approach else'Waiting user call',drive_sent=False));return
        if adapter.service.phase in ('CANCELLED','PREEMPTED','PICKUP_APPROACH_STOPPED'):return
        def update():
            if adapter.service.phase in ('PICKUP_EN_ROUTE','DROPOFF_EN_ROUTE'):
                if arrival_inputs is None:return dict(state='BLOCKED_ACTUAL_ARRIVAL_INPUTS_REQUIRED')
                frame,inputs=arrival_inputs();adapter.observe_arrival(frame,inputs)
            result=adapter.step()
            if result.get('state','').startswith('BLOCKED_WEATHER'):return result
            if adapter.service.phase in ('PICKUP_ROUTE_READY','DROPOFF_ROUTE_READY'):
                if admission is None:return dict(state='BLOCKED_EXISTING_ADMISSION_PROVIDER_REQUIRED')
                receipt=admission(adapter)
                if receipt is not None:return adapter.drive_with_existing_admission(receipt)
            if adapter.service.phase in ('NPC_WAITING','PICKUP_APPROACH_PENDING','VIRTUAL_ONBOARD'):
                if plan_validator is None:return dict(state='BLOCKED_CURRENT_NATIVE_VALIDATOR_REQUIRED')
                if adapter.planning:
                    adapter.transport.poll(adapter.planning['record'])
                    if adapter.planning['record'].get('stage')=='set' and adapter.planning['record'].get('settled')is True and adapter.planning['record'].get('accepted')is False:return adapter.reject_known_native_candidate()
                    validated=plan_validator(adapter.planning) # may still be waiting; never invented PASS
                    if validated is not None:
                        plan,route_uuid=validated
                        return adapter.accept_validated_native(plan,route_uuid,adapter.planning['token'])
                else:return adapter.plan_leg()
            return result
        submit(update)
    def requested(m):
        try:data=json.loads(m.data)
        except (ValueError,TypeError) as error:
            emit(dict(state='BLOCKED_INVALID_PASSENGER_REQUEST',reason=str(error)));return
        if adapter.service.settings.enabled and plan_validator is None:
            emit(dict(state='BLOCKED_CURRENT_NATIVE_VALIDATOR_REQUIRED'));return
        emit(dict(state='CALL_RECEIVED',request_id=data.get('request_id')if isinstance(data,dict)else None,request=data,drive_sent=False))
        submit(lambda:adapter.call(data),always=True)
    def cancelled(m):
        try:key=json.loads(m.data)['request_id']
        except (ValueError,TypeError,KeyError) as error:
            emit(dict(state='BLOCKED_INVALID_PASSENGER_CANCEL',reason=str(error)));return
        adapter.cancelled_requests.add(key)
        submit(lambda:adapter.cancel(key),always=True)
    request=node.create_subscription(String,'/interactive/passenger/request',requested,10)
    cancel=node.create_subscription(String,'/interactive/passenger/cancel',cancelled,10)
    from geometry_msgs.msg import PoseStamped,PoseWithCovarianceStamped
    def normal_selection(_):
        if adapter.service.settings.enabled and (adapter.inflight_request_id or adapter.service.scope):
            key=adapter.inflight_request_id or adapter.service.scope.request_id;adapter.cancelled_requests.add(key)
            submit(lambda:adapter.cancel(key),always=True)
    normal_goal=node.create_subscription(PoseStamped,'/interactive/goal_pose',normal_selection,10)
    normal_start=node.create_subscription(PoseWithCovarianceStamped,'/interactive/start_pose',normal_selection,10)
    timer=node.create_timer(.2,tick)
    def close():
        node.destroy_timer(timer);worker.shutdown(wait=True,cancel_futures=True)
        node.destroy_subscription(request);node.destroy_subscription(cancel);node.destroy_subscription(normal_goal);node.destroy_subscription(normal_start)
        if lock:lock.close()
    return close


class ExistingFormalPassengerAdmission:
    """Run the EXISTING bounded verifier; do not widen its scope or write permits."""
    def __call__(self,adapter):
        import subprocess,sys,json
        kind='pickup-approach'if adapter.pickup_approach else'pickup'if adapter.service.leg=='PICKUP'else'departure'
        root=adapter.bindings.co.directory
        result=subprocess.run([sys.executable,'/project/scripts/run/verify_mode_deployment.py',
            '--authorize-passenger',kind,'--mission-id',adapter.service.scope.mission_id,'--log-dir',str(root),'--candidate',('SH-'if adapter.service.plan.candidate.stop_strategy=='SHOULDER_STOP'else'ROAD-')+adapter.service.plan.candidate.lanelet_id],capture_output=True,text=True,timeout=90)
        if result.returncode:raise RuntimeError('EXISTING_PASSENGER_ADMISSION_REJECTED: '+result.stderr[-1500:])
        receipt=json.loads((root/'mode-deployment-validation.json').read_text())
        return receipt
