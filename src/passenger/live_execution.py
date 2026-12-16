"""Concrete live wiring using the existing passive sampler and canonical FSM.

Default disabled. No NavMesh, vehicle actuation, weather executor, fabricated
permission or bypass of the existing bounded GUI/admission verifier.
"""
import copy,json,math,os,time,uuid
from dataclasses import replace
from pathlib import Path
from .execution import PassengerExecutionAdapter,PassengerNativeRosTransport,ExistingFormalPassengerAdmission,attach_execution
from .native_manoeuvre import NativeManoeuvreIntent,NativePathObservation,goal_pose
from .route_contract import native_goal_fingerprint
from .virtual_meeting_point_selection import SafetyCheck,VirtualStopPlan,CandidateBinding,REQUIRED,actor_origin


class ExistingGuiCommand:
    """Submit the SAME request file as RViz; never overwrite user STOP/commands."""
    def __init__(self,root,co):self.root=Path(root);self.co=co
    def __call__(self,command):
        if command not in ('hold','drive'):raise ValueError('INVALID_GUI_COMMAND')
        before=self.co.snapshot();path=self.root/'ui-command.request'
        temp=self.root/('passenger-ui-'+uuid.uuid4().hex)
        temp.write_text(command+'\n')
        try:
            end=time.monotonic()+10
            while True:
                try:os.link(temp,path);break # never overwrite user STOP/HOLD
                except FileExistsError:
                    if command!='hold':raise RuntimeError('GUI_COMMAND_ALREADY_PENDING')
                    if path.read_text().strip()in ('stop','hold'):break
                    if time.monotonic()>=end:raise RuntimeError('GUI_STOP_QUEUE_BUSY')
                    time.sleep(.02)
        finally:temp.unlink()
        deadline=time.monotonic()+60
        while time.monotonic()<deadline:
            s=self.co.snapshot()
            if command=='hold'and s['epoch']!=before['epoch']and s['state']=='HOLD'and s.get('confirmed')is True and not s['pending']:return
            if command=='drive'and s['state']=='DRIVING':return
            status=(self.root/'ui-command.status').read_text()if(self.root/'ui-command.status').exists()else''
            if status.startswith('REJECTED'):raise RuntimeError(status)
            time.sleep(.05)
        raise RuntimeError('GUI_COMMAND_OUTCOME_UNCONFIRMED_NO_RETRY')


def create_live_execution(node,bindings,current_frame,inputs,args,*,permission_provider=None):
    """Called only by explicit --execute, using existing observer's stable sampler."""
    from .virtual_service import VirtualSettings,StationaryVirtualPassenger
    from .virtual_carla_npc import CarlaStationaryNpcBackend
    from .npc import PassengerNpc
    from .door_controller import DoorSafety
    from .door_safety import CoordinatorDoorScope
    from coordinator_deployment import session_verified
    session_verified(args.log_dir)
    pickup_approach=bool(getattr(args,'pickup_approach',False))
    settings=VirtualSettings.load(bindings.root/'config/passenger_virtual_service.yaml')
    if not settings.enabled:raise RuntimeError('PASSENGER_DEFAULT_OFF')
    end=time.monotonic()+8;frame=None
    while frame is None and time.monotonic()<end:
        import rclpy
        rclpy.spin_once(node,timeout_sec=.05)
        try:frame=current_frame()
        except RuntimeError:pass
    if frame is None:raise RuntimeError('CURRENT_CARLA_FRAME_REQUIRED')
    world=frame['world'];ego=world.get_actor(frame['ego_id']);root=Path(args.log_dir)
    def fresh():
        nonlocal ego
        f=current_frame()
        if pickup_approach:
            from .pickup_approach import ego_after_start_apply
            ego=ego_after_start_apply(world,ego,f,allow_rebind=service.phase in ('IDLE','CANCELLED'))
        if time.monotonic()-f['received_at']>=1 or f['world_id']!=world.id or f['ego_id']!=ego.id:raise RuntimeError('CARLA_SCOPE_OR_FRESHNESS_CHANGED')
        return f
    def safety():
        f=fresh();odom=inputs.preceding('odom',f['sim_time'])
        return DoorSafety(root.name,world.id,ego.id,bindings.co.snapshot()['epoch'],f['frame'],f['received_at'],
            stop_mode_confirmed=f['stable_stop'],physical_stop_confirmed=f['stable_stop'],speed_mps=f['speed_mps'],
            odom_speed_mps=odom[0].twist.twist.linear.x if odom else math.inf,brake=f['control']['brake'],throttle=f['control']['throttle'])
    def context():
        f=fresh();source=root/'selected-goal-pose.json'
        odd=inputs.latest('odd');w=json.loads(odd[0].data)if odd else{}
        import hashlib
        from pull_over.weather_monitor_gate import weather_monitor_gate
        expected=hashlib.sha256((bindings.root/'config/odd.yaml').read_bytes()).hexdigest()
        valid=bool(odd and 0<=time.monotonic()-odd[1]<1 and weather_monitor_gate(w,expected,bindings.co.snapshot()['state'])=='ACCEPT')
        clear=bool(valid and w.get('state')=='NORMAL'and world.get_weather().precipitation<10.)
        return dict(session_id=root.name,world_id=world.id,ego_id=ego.id,
            original_goal=json.loads(source.read_text())if source.exists()else None,
            weather_clear=clear,weather_observed_at=odd[1]if odd else 0.)
    if pickup_approach:
        from .pickup_approach import PickupApproachScope
        trial=PickupApproachScope(bindings.root)
        bindings.authority.flow='PICKUP_APPROACH_ONLY'
        backend=None
        permission_provider=lambda b:trial.check(b,world_name=world.get_map().name,ego_model=ego.type_id)
    else:
        backend=CarlaStationaryNpcBackend(world,ego,safety_scope=CoordinatorDoorScope(bindings.co,safety),session_id=root.name,
            epoch=bindings.co.snapshot()['epoch'],directory=root/'passenger-npc',current_world_id=lambda:world.id,use_mapped_sidewalk=True)
    selection=bindings.connect_stop_selection(world)
    if pickup_approach:selection.allowed_lanelets={trial.config['shoulder_lanelet'],trial.config['rightmost_road_lanelet']}
    service=StationaryVirtualPassenger(settings=settings,npc=None if pickup_approach else PassengerNpc(backend),authority=bindings.authority)
    def probe():return bindings.rightmost_completion if service.plan.candidate.stop_strategy=='RIGHTMOST_LANE_STOP'else bindings.completion
    service.stop_observer=lambda s,r:probe().stop_observer(s,r)
    service.body_check=lambda s,p,o:probe().body_check(s,p,o)
    gui=ExistingGuiCommand(root,bindings.co)
    transport=PassengerNativeRosTransport(node)
    def owned_call_hold():
        import subprocess,sys
        before=bindings.co.snapshot()['epoch']
        result=subprocess.run([sys.executable,str(bindings.root/'scripts/run/mode_command.py'),'stop','--source','passenger_call','--ticket',str(before),'--log-dir',str(root)],capture_output=True,text=True,timeout=40)
        with (root/'passenger-call-hold.log').open('a')as f:f.write(result.stdout+result.stderr)
        state=bindings.co.snapshot()
        if (result.returncode or state['epoch']!=before+1 or state['state']!='HOLD'or state.get('confirmed')is not True or state['pending']or state.get('last_stop_source')!={'epoch':before+1,'source':'passenger_call'}):raise RuntimeError('CALL_HOLD_SUPERSEDED_OR_UNCONFIRMED')
        return state['epoch']
    adapter=PassengerExecutionAdapter(service,bindings,selection,hold=lambda:gui('hold'),context=context,route_transport=transport,gui_drive=lambda:gui('drive'),pickup_approach=pickup_approach,call_hold=owned_call_hold if pickup_approach else None)
    bindings.native_preparation.operational_weather_guard=True # unchanged operating weather geometry, not short demo guard
    def validator(p):
        record=p['record'];token=p['token'];binding=p['binding'];f=fresh()
        route=transport.require_accepted(record,uuid.UUID(token).hex)
        with bindings.co.locked()as state:
            adapter.workflow._check(state,binding.scope.epoch)
            if state['state']!='HOLD'or state.get('confirmed')is not True:raise RuntimeError('PLANNING_REQUIRES_NORMAL_HOLD')
            state['passenger_mission']['route_uuid']=uuid.UUID(token).hex;bindings.co.write(state)
        path=inputs.latest('path');objects=inputs.preceding('objects',f['sim_time'],1.);odom=inputs.preceding('odom',f['sim_time'])
        if not path or not objects or not odom:raise RuntimeError('CURRENT_NATIVE_INPUTS_REQUIRED')
        departure=service.plan and CandidateBinding(service.plan.scope,'PICKUP',service.plan.candidate,service.plan.target_map)if binding.kind=='DROPOFF'else None
        if departure:departure=replace(departure,scope=binding.scope)
        intent=NativeManoeuvreIntent(binding,'PULL_OUT_TO_DROPOFF'if departure else'PULL_OVER',token,'previous-route',native_goal_fingerprint(goal_pose(binding)),departure)
        from front_vehicle_response.live_inputs import LiveInputs
        cache=LiveInputs();cache.values={k:inputs.latest(k)for k in ('candidate_right','rtc_right','validator')if inputs.latest(k)};cache.values['behavior']=path
        obs=NativePathObservation(binding,token,uuid.UUID(token).hex,route,path[0],objects[0],odom[0].pose.pose,record['accepted'],
            record['requested_at'],record['response_at'],transport.route_times[uuid.UUID(token).hex],path[1],objects[1],odom[1],f['sim_time'],record['request_sim_time'],odom[0].header.frame_id,cache)
        result=bindings.native_preparation.validate_observation(intent,obs)
        # For departure, also validate destination endpoint/parking on the same current path.
        if departure:result.update(bindings.native_preparation.validate_observation(replace(intent,manoeuvre='PULL_OVER',departure=None),obs),native_exit=result['native_exit'])
        if permission_provider is None:raise RuntimeError('BOARDING_STOP_PERMISSION_PROVIDER_REQUIRED')
        permission=permission_provider(binding)
        if not isinstance(permission,SafetyCheck)or permission.binding!=binding or permission.state!=('NOT_APPLICABLE'if pickup_approach else'PASS'):raise RuntimeError('BOARDING_STOP_PERMISSION_UNCONFIRMED')
        checks=[]
        for name in REQUIRED:
            if name=='boarding_permission':check=permission
            elif name=='native_footprint':check=SafetyCheck(binding,result['native_footprint'],'CURRENT_NATIVE_BODY','existing_Local_loader')
            elif name=='native_exit'and binding.kind=='PICKUP':check=SafetyCheck(binding,'DEFERRED','NATIVE_EXIT_REQUIRED_BEFORE_DEPARTURE','phase_correct_native_validation')
            else:
                key='obstacles'if name=='obstacle_clearance'else name
                check=SafetyCheck(binding,'PASS'if result.get(key,'').startswith('PASS')else'UNCONFIRMED','CURRENT_BOUND_NATIVE_RESULT','existing_PullOver_validators')
            checks.append((name,check))
        plan=VirtualStopPlan(binding.scope,binding.kind,binding.candidate,binding.target_map,math.dist(actor_origin(binding.candidate.rear_axle_pose),binding.target_map),tuple(checks))
        plan.validate(settings,phase='pickup_approach'if pickup_approach else'pickup_entry'if binding.kind=='PICKUP'else'complete')
        if pickup_approach:
            from coordinator_deployment import atomic
            from dataclasses import asdict
            # Recorded from CURRENT ACK/Route/path, never overwrite Goal B files.
            p=route.goal_pose.position
            normal=json.loads((root/'selected-goal-pose.json').read_text())
            atomic(root/'passenger-pickup-route.json',dict(mission_id=binding.scope.mission_id,request_id=binding.scope.request_id,
                epoch=binding.scope.epoch,scope=asdict(binding.scope),candidate=asdict(binding.candidate),pickup_map=binding.target_map,
                selected_goal=dict(x=p.x,y=p.y,z=p.z),route_uuid=uuid.UUID(token).hex,ego_id=ego.id,
                iteration=normal['iteration'],goal_generation=normal['goal_generation'],source='CURRENT_NATIVE_ACK_ROUTE_VALIDATED_PATH',
                boarding_permission='UNKNOWN_NOT_USED_APPROACH_ONLY'))
        return plan,uuid.UUID(token).hex
    # These are actual installed ROS message types; no guessed endpoints.
    from autoware_planning_msgs.msg import Path as PlanningPath
    from tier4_rtc_msgs.msg import CooperateStatusArray
    from autoware_planning_validator.msg import PlanningValidatorStatus
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    extra=[node.create_subscription(String,'/project/odd/weather/status',lambda m:inputs.put('odd',m),10)]
    for key,topic,typ in [('candidate_right','/planning/path_candidate/lane_change_right',PlanningPath),('rtc_right','/planning/cooperate_status/lane_change_right',CooperateStatusArray),('validator','/planning/planning_validator/validation_status',PlanningValidatorStatus)]:
        extra.append(node.create_subscription(typ,topic,lambda m,k=key:inputs.put(k,m),qos_profile_sensor_data))
    # Existing velocity-limit arbitration; only our named sender, only after
    # a user Call creates this scope. No planner/controller parameter changes.
    from autoware_internal_planning_msgs.msg import VelocityLimit,VelocityLimitClearCommand
    from rclpy.qos import QoSProfile,DurabilityPolicy
    qos_cap=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    cap=node.create_publisher(VelocityLimit,'/planning/scenario_planning/max_velocity_candidates',qos_cap)
    uncap=node.create_publisher(VelocityLimitClearCommand,'/planning/scenario_planning/clear_velocity_limit',qos_cap)
    cap_active=False
    def speed_cap():
        nonlocal cap_active
        if not pickup_approach or service.scope is None:return
        if service.phase in ('CANCELLED','PREEMPTED'):
            state=bindings.co.snapshot()
            if cap_active and state['state']=='HOLD'and state.get('confirmed')is True and not state['pending']:
                m=VelocityLimitClearCommand();m.stamp=node.get_clock().now().to_msg();m.sender='passenger_pickup_approach';m.command=True;uncap.publish(m);cap_active=False
            return
        m=VelocityLimit();m.stamp=node.get_clock().now().to_msg();m.max_velocity=1.;m.sender='passenger_pickup_approach';cap.publish(m);cap_active=True
    cap_timer=node.create_timer(.2,speed_cap)
    if pickup_approach:
        # A subscriber alone is not weather readiness. Require actual fresh,
        # correctly scoped NORMAL data before announcing the execution ports.
        deadline=time.monotonic()+15;weather_ready=False
        while time.monotonic()<deadline:
            import rclpy
            rclpy.spin_once(node,timeout_sec=.05)
            try:weather_ready=context()['weather_clear']
            except RuntimeError:continue
            if weather_ready:break
        if not weather_ready:
            node.destroy_timer(cap_timer)
            raise RuntimeError('FRESH_CLEAR_WEATHER_MONITOR_NOT_READY')
    close=attach_execution(node,adapter,plan_validator=validator,admission=ExistingFormalPassengerAdmission(),arrival_inputs=lambda:(fresh(),inputs),lock_held=True)
    def cleanup():
        if service.scope is not None and service.phase not in ('IDLE','COMPLETED'):
            state=bindings.co.snapshot()
            try:f=fresh();stopped=f['stable_stop']
            except RuntimeError:stopped=False
            if state['state']!='HOLD' or state.get('confirmed')is not True or not stopped:gui('hold')
        node.destroy_timer(cap_timer)
        close()
        for sub in extra:node.destroy_subscription(sub)
    print(json.dumps(dict(event='passenger_pickup_execution_ready'if pickup_approach else'passenger_execution_ready',call_required=True,npc_enabled=not pickup_approach,dropoff_enabled=not pickup_approach)),flush=True)
    return cleanup
