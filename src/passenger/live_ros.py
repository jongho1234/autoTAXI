"""Read-only ROS/CARLA observer. No Route clients or actor mutations."""
import copy,fcntl,hashlib,json,math,threading,time
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
from .live_data import (TimedInputs,LivePassengerBindings,ReadOnlyWorld,sample_registered_npc,
                        npc_distance,route_id,stamp,completion_input)
from .virtual_ros_adapter import VirtualRosPreparation
from .virtual_service import VirtualSettings
from pull_over.live_validation import yaw


def manager_map_path(root,explicit=None):
    paths=set()
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():continue
        try:
            args=(proc/'cmdline').read_bytes().decode().split('\0')
            if not any(Path(arg).name=='interactive_pose_manager.py' for arg in args if arg):continue
            if '--log-dir' in args and Path(args[args.index('--log-dir')+1])!=root:continue
            if '--map-path' in args:paths.add(args[args.index('--map-path')+1])
        except (OSError,ValueError,UnicodeError):continue
    if explicit:
        if paths and paths!={str(explicit)}:raise RuntimeError('MAP_PATH_DIFFERS_FROM_LIVE_MANAGER')
        return Path(explicit)
    if len(paths)!=1:raise RuntimeError('UNIQUE_LIVE_MANAGER_MAP_PATH_REQUIRED')
    return Path(paths.pop())


def spawn_survey(world,position):
    import carla
    if len(position)!=3 or not all(math.isfinite(v) for v in position):raise ValueError('FINITE_PICKUP_REQUIRED')
    x,y,z=position;start=carla.Location(x=x,y=-y,z=z+5);end=carla.Location(x=x,y=-y,z=z-5)
    hits=world.cast_ray(start,end);ground=world.ground_projection(start,10.)
    def hit(row):return dict(position_map=(row.location.x,-row.location.y,row.location.z),label=str(row.label))
    bp=world.get_blueprint_library().find('walker.pedestrian.0001')
    return dict(requested_map=position,ground_hit=hit(ground) if ground else None,
                vertical_hits=[hit(h) for h in hits],blueprint_id=bp.id,
                ownership_attribute=bp.has_attribute('role_name'),spawn_actor_origin_map=None,
                state='SPAWN_UNCONFIRMED',execution_authorized=False,
                issues=['WALKER_CAPSULE_ORIGIN_AND_SHAPE_UNCONFIRMED','FULL_SPAWN_COLLISION_SCENE_UNCONFIRMED'],
                source='CARLA_READ_ONLY_GROUND_PROJECTION_AND_RAY_NOT_NAVMESH')


def sample_carla_inputs(client,inputs,stop,guard,latest):
    """Existing read-only live sampler shared with the interactive manager."""
    import carla
    from mode_observation import PhysicalStopWindow,mode_confirmed
    last=None;world_id=None;map_name=None;window=PhysicalStopWindow(speed_limit=.01)
    while not stop.is_set():
        try:
            world=client.get_world();snapshot=world.wait_for_tick(2.);now=time.monotonic()
            if snapshot is None or (world.id==world_id and last is not None and snapshot.frame<=last):
                raise RuntimeError('CARLA_FRESH_SNAPSHOT_UNAVAILABLE')
            if world_id is not None and world.id!=world_id:window.reset()
            if map_name is None or world_id!=world.id:map_name=world.get_map().name
            world_id=world.id;last=snapshot.frame
            actors=world.get_actors()
            egos=[a for a in actors.filter('vehicle.*') if a.attributes.get('role_name')=='ego_vehicle']
            if len(egos)!=1:raise RuntimeError('EXACTLY_ONE_EGO_REQUIRED')
            ego=egos[0];row=snapshot.find(ego.id)
            if row is None:raise RuntimeError('EGO_NOT_IN_SNAPSHOT')
            transform=row.get_transform();origin=transform.location;rear=transform.transform(carla.Location(x=-1.14294))
            control=ego.get_control();paired=world.get_snapshot().frame==snapshot.frame
            physical=dict(frame=snapshot.frame,sim_time=snapshot.timestamp.elapsed_seconds,speed=row.get_velocity().length(),position=origin)
            odom=inputs.preceding('odom',physical['sim_time']);debug=inputs.latest('debug');mode=inputs.latest('mode')
            tele=bool(paired and odom and debug and mode and 0<=now-odom[1]<1 and abs(odom[0].twist.twist.linear.x)<.01 and
                mode_confirmed(mode[0].mode,mode[0].is_in_transition,debug[0],debug[1],now))
            stable=window.update(physical,tele,now)
            route=inputs.latest('route')
            walkers=[]
            for actor in actors.filter('walker.pedestrian.*'):
                state=snapshot.find(actor.id)
                if state is None:continue
                point=state.get_transform().location
                walkers.append(dict(actor_id=actor.id,type_id=actor.type_id,role=actor.attributes.get('role_name'),
                                    position_map=(point.x,-point.y,point.z),speed_mps=state.get_velocity().length(),
                                    ownership='UNASSIGNED_CENSUS_ONLY'))
            frame=dict(walkers=walkers,frame=snapshot.frame,sim_time=physical['sim_time'],world_id=world.id,map_name=map_name,
                ego_id=ego.id,ego_model=ego.type_id,origin_map=(origin.x,-origin.y,origin.z),
                rear_axle_map=(rear.x,-rear.y,rear.z,-math.radians(transform.rotation.yaw)),
                carla_rotation_deg=dict(yaw=transform.rotation.yaw,pitch=transform.rotation.pitch,roll=transform.rotation.roll),
                speed_mps=physical['speed'],control=dict(brake=control.brake,throttle=control.throttle),
                control_same_frame=paired,physical=physical,received_at=now,mode=mode[0] if mode else None,
                stop_odom=odom,stop_debug=debug,
                route_uuid=route_id(route[0]) if route else None,stable_stop=stable,
                stop_window_sim_duration_s=window.duration,world=world,snapshot=snapshot)
            with guard:latest.clear();latest.update(frame=frame)
        except Exception as error:
            window.reset()
            with guard:latest.clear();latest.update(error=str(error),received_at=time.monotonic())


def run_live_observer(args,execution_factory=None):
    import carla,rclpy
    from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
    from std_msgs.msg import String
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from autoware_adapi_v1_msgs.msg import OperationModeState
    from autoware_operation_mode_transition_manager.msg import OperationModeTransitionManagerDebug
    from autoware_planning_msgs.msg import LaneletRoute
    from autoware_internal_planning_msgs.msg import PathWithLaneId
    from autoware_perception_msgs.msg import PredictedObjects
    from mode_observation import PhysicalStopWindow,mode_confirmed
    from drive_stop_coordinator import Coordinator
    root=Path(args.log_dir)
    if not (root/'mode-coordinator.json').exists():raise RuntimeError('EXISTING_COORDINATOR_REQUIRED')
    map_path=manager_map_path(root,args.map_path)
    directory=root/'passenger-npc';directory.mkdir(exist_ok=True)
    with (directory/'adapter.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        co=Coordinator(root);inputs=TimedInputs();bindings=LivePassengerBindings(map_path,Path(__file__).resolve().parents[2],co)
        settings=VirtualSettings.load(Path(__file__).resolve().parents[2]/'config/passenger_virtual_service.yaml')
        if settings.enabled and execution_factory is None:raise RuntimeError('READ_ONLY_AUDIT_REQUIRES_PASSENGER_OFF')
        if execution_factory is not None and not settings.enabled:raise RuntimeError('PASSENGER_DEFAULT_OFF')
        if execution_factory is None and (root/'route-ownership-config.json').exists() and json.loads((root/'route-ownership-config.json').read_text()).get('enabled'):
            raise RuntimeError('AUDIT_REQUIRES_EXISTING_ROUTE_FENCE_OFF')
        rclpy.init();node=rclpy.create_node('passenger_virtual_live_observer')
        node.set_parameters([rclpy.parameter.Parameter('use_sim_time',value=True)])
        output=Path(args.output).open('a');counts={};port=VirtualRosPreparation(enabled=True)
        publisher=node.create_publisher(String,args.topic_prefix+'/virtual/live_data',10)
        stop=threading.Event();guard=threading.RLock();latest={};worker=ThreadPoolExecutor(max_workers=1)
        jobs=[];context={};cancel=threading.Event();plans={};last_frame=None;frame_count=0;request_count=0
        def emit(row):
            row=dict(row,wall=time.time(),execution_authorized=False,passenger_feature_enabled=execution_factory is not None,route_sent=None if execution_factory else False,npc_mutation=None if execution_factory else False,drive_sent=None if execution_factory else False)
            output.write(json.dumps(row,default=lambda o:float(o) if type(o).__module__.split('.')[0]=='numpy' else str(o))+'\n');output.flush()
            publisher.publish(String(data=json.dumps(row,default=str)))
        q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        topics=[('mode','/api/operation_mode/state',OperationModeState,q),
                ('debug','/control/autoware_operation_mode_transition_manager/debug_info',OperationModeTransitionManagerDebug,10),
                ('route','/planning/mission_planning/route',LaneletRoute,q),
                ('odom','/localization/kinematic_state',Odometry,qos_profile_sensor_data),
                ('objects','/perception/object_recognition/objects',PredictedObjects,qos_profile_sensor_data),
                ('path','/planning/scenario_planning/lane_driving/behavior_planning/path_with_lane_id',PathWithLaneId,qos_profile_sensor_data),
                ('clock','/clock',Clock,qos_profile_sensor_data)]
        for key,topic,typ,qos in topics:
            node.create_subscription(typ,topic,lambda msg,k=key:inputs.put(k,msg),qos)
        try:
            from autoware_map_msgs.msg import LaneletMapBin
            node.create_subscription(LaneletMapBin,'/map/vector_map',lambda m:inputs.put('map_bin',m),q)
        except ImportError:pass
        client=carla.Client(args.carla_host,args.carla_port);client.set_timeout(3.)
        sampler=threading.Thread(target=sample_carla_inputs,args=(client,inputs,stop,guard,latest),daemon=True);sampler.start()
        def current_context():
            with guard:f=latest.get('frame')
            s=co.snapshot();route=inputs.latest('route')
            goal=root/'selected-goal-pose.json'
            return dict(map_sha256=hashlib.sha256(map_path.read_bytes()).hexdigest(),
                        session_sha256=hashlib.sha256((root/'mode-session.json').read_bytes()).hexdigest(),
                        epoch=s['epoch'],world_id=f['world_id'] if f else None,ego_id=f['ego_id'] if f else None,
                        route_uuid=route_id(route[0]) if route else None,weather=s.get('weather_mission'),
                        selected_goal_sha256=hashlib.sha256(goal.read_bytes()).hexdigest() if goal.exists() else None)
        def request(msg):
            nonlocal request_count,cancel
            if execution_factory is not None:return # exclusive execution handler consumes this event
            try:
                others=[e.node_name for e in node.get_subscriptions_info_by_topic(args.topic_prefix+'/request') if e.node_name!=node.get_name()]
                if others:raise RuntimeError('OTHER_REQUEST_CONSUMER: '+','.join(others))
                with guard:f=latest.get('frame')
                if f is None or time.monotonic()-f['received_at']>=1:raise RuntimeError('FRESH_EGO_SNAPSHOT_REQUIRED')
                if not inputs.latest('odom') or not inputs.latest('route'):raise RuntimeError('INITIAL_ROS_TELEMETRY_NOT_READY')
                data=json.loads(msg.data);old_generation=port.generation
                port.receive(data,current_context())
                if old_generation==port.generation:
                    emit(dict(event='DUPLICATE_REQUEST_IGNORED',request_id=data.get('request_id')));return
                request_count+=1
                cancel.set();cancel=threading.Event()
                session=hashlib.sha256((root/'mode-session.json').read_bytes()).hexdigest()
                scope=bindings.scope(session,f['world_id'],f['ego_id'],data['request_id'],port.generation)
                emit(dict(event='RVIZ_REQUEST_RECEIVED' if args.topic_prefix=='/interactive/passenger' else 'ISOLATED_REQUEST_RECEIVED',request=data,scope=vars(scope),source_topic=args.topic_prefix+'/request',
                          owner_registered=bool(scope.mission_id),preparation_only=True))
                target=tuple(data['pickup'][k]for k in ('x','y','z'))
                def evaluate(target=target,scope=scope,f=f,event=cancel):
                    inventory,candidate_plans=bindings.inventory(target,scope,f,inputs,event)
                    survey=spawn_survey(ReadOnlyWorld(f['world'],f['snapshot']),target)
                    return dict(event='CANDIDATE_INVENTORY',inventory=inventory,spawn_survey=survey),candidate_plans,scope,event
                jobs.append(worker.submit(evaluate))
            except Exception as error:emit(dict(event='REQUEST_REJECTED',reason=str(error)))
        def cancelled(msg):
            nonlocal plans,active_scope
            try:
                data=json.loads(msg.data);key=data.get('request_id') if isinstance(data,dict) else data
            except ValueError:key=msg.data
            if not port.request or port.request['request_id']!=key:
                emit(dict(event='IGNORED_CANCEL_OTHER_REQUEST',request_id=key));return
            cancel.set();plans={};active_scope=None
            emit(dict(event='REQUEST_CANCELLED',status=port.cancel(key)))
        node.create_subscription(String,args.topic_prefix+'/request',request,10)
        node.create_subscription(String,args.topic_prefix+'/cancel',cancelled,10)
        execution_close=None
        if execution_factory is not None:
            def frame_provider():
                with guard:
                    f=latest.get('frame')
                    if f is None:raise RuntimeError('CURRENT_CARLA_FRAME_REQUIRED')
                    return dict(f)
            try:execution_close=execution_factory(node,bindings,frame_provider,inputs,args)
            except Exception:
                cancel.set();stop.set();sampler.join(timeout=3);worker.shutdown(wait=True,cancel_futures=True)
                output.close();node.destroy_node();rclpy.shutdown();raise
        emit(dict(event='OBSERVER_READY',map_path=str(map_path),map_sha256=bindings.sites.shoulders.sha256,
                  vehicle_sha256=bindings.sites.shoulders.vehicle_sha256,api='EXECUTION_PORTS_WITH_GATES'if execution_factory else'PASSIVE_ONLY_NO_SERVICE_CLIENTS'))
        print('EXECUTION_PORTS_READY_WITH_GATES'if execution_factory else'OBSERVER_READY: all vehicle/NPC execution OFF',flush=True)
        until=time.monotonic()+args.seconds;last_report=0.;active_scope=None
        try:
            while time.monotonic()<until:
                rclpy.spin_once(node,timeout_sec=.05)
                for future in list(jobs):
                    if not future.done():continue
                    jobs.remove(future)
                    try:
                        result,new_plans,scope,event=future.result()
                        if event.is_set() or not port.request or port.request['request_id']!=scope.request_id or port.generation!=scope.request_generation or current_context()!=port.context:emit(dict(event='STALE_INVENTORY_DISCARDED'));continue
                        plans=new_plans;active_scope=scope;emit(result)
                    except Exception as error:emit(dict(event='INVENTORY_UNCONFIRMED',reason=str(error)))
                if time.monotonic()-last_report<1:continue
                last_report=time.monotonic();new_context=current_context()
                if port.request and new_context!=port.context:
                    cancel.set();plans={};active_scope=None;emit(dict(event='REQUEST_CONTEXT_INVALIDATED',status=port.invalidate(new_context)))
                with guard:f=latest.get('frame');err=latest.get('error')
                if f is None:emit(dict(event='LIVE_DATA_UNAVAILABLE',reason=err));continue
                frame_count+=1;s=co.snapshot();odom=inputs.preceding('odom',f['sim_time'])
                session=hashlib.sha256((root/'mode-session.json').read_bytes()).hexdigest()
                scope=bindings.scope(session,f['world_id'],f['ego_id'],port.request['request_id'] if port.request else '',port.generation)
                try:npc=sample_registered_npc(root/'passenger-npc/npc-state.json',f['world'],f['snapshot'],scope,lambda:client.get_world().id,received_at=f['received_at'])
                except Exception as error:npc=dict(state='NPC_OBSERVATION_UNCONFIRMED',reason=str(error),exists=None,position_map=None)
                npc['distance_m']=npc_distance(npc,f['origin_map'])
                readable={k:v for k,v in f.items() if k not in ('world','snapshot','physical','mode')}
                if f['mode'] is not None:readable['mode']=dict(mode=f['mode'].mode,in_transition=f['mode'].is_in_transition)
                geometry=bindings.current_geometry(f['rear_axle_map'])
                completion=dict(state='NO_REGISTERED_PASSENGER_PLAN')
                try:
                    bound=completion_input(scope,f,odom,inputs.latest('debug'))
                    completion['input_state']='LIVE_INPUT_CONNECTED_NOT_ARRIVAL_APPROVAL'
                    completion['odom_sim_time']=bound.odom_sim_time
                    completion['same_frame']=bound.observation.frame
                except Exception as error:completion['input_state']=str(error)
                if active_scope is not None and plans:
                    try:
                        plan=next(iter(plans.values()))
                        completion=bindings.record_completion(scope,plan,f,inputs)
                    except Exception as error:completion=dict(state='UNCONFIRMED',reason=str(error))
                objects=inputs.preceding('objects',f['sim_time'],1.);clock=inputs.latest('clock');mapbin=inputs.latest('map_bin')
                emit(dict(event='LIVE_SAMPLE',carla=readable,coordinator={k:s.get(k) for k in ('epoch','state','confirmed','pending')},
                    odometry=dict(frame=odom[0].header.frame_id,child_frame=odom[0].child_frame_id,sim_time=stamp(odom[0]),
                        receive_age_s=time.monotonic()-odom[1],carla_minus_odom_s=f['sim_time']-stamp(odom[0]),
                        position_map=(odom[0].pose.pose.position.x,odom[0].pose.pose.position.y,odom[0].pose.pose.position.z),
                        speed_mps=odom[0].twist.twist.linear.x,yaw_rad=yaw(odom[0].pose.pose)) if odom else None,
                    native_shoulder_geometry=geometry,completion=completion,npc=npc,
                    predicted_objects_count=len(objects[0].objects) if objects else None,
                    clock_received=bool(clock),map_bin_bytes=len(mapbin[0].data) if mapbin else None,
                    map_bin_frame=mapbin[0].header.frame_id if mapbin else None,
                    input_counts=dict(inputs.counts)))
            emit(dict(event='OBSERVER_FINISHED',live_samples=frame_count,requests=request_count,input_counts=dict(inputs.counts)))
        finally:
            if execution_close:execution_close()
            cancel.set();stop.set();sampler.join(timeout=3);worker.shutdown(wait=True,cancel_futures=True)
            output.close();node.destroy_node();rclpy.shutdown()
        print('OBSERVER_FINISHED',flush=True)
