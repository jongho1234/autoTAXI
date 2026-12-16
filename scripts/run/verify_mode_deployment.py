#!/usr/bin/env python3
"""Formal, fail-closed admission for one short low-speed test in a new session.

Does not issue Drive or change a Route. A guarded STOP is part of validation.
No enable receipt is produced on incomplete evidence. External ROS clients
outside the inspected project session are not claimed to be blocked.
"""
import argparse,json,math,subprocess,time,xml.etree.ElementTree as ET
from pathlib import Path
import rclpy,carla
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
from autoware_planning_msgs.msg import LaneletRoute,Trajectory
from autoware_internal_planning_msgs.msg import VelocityLimit
from nav_msgs.msg import Odometry
from coordinator_deployment import session_verified,hashes,atomic,rviz_mode_calls_disabled
from drive_stop_coordinator import Coordinator
from mode_observation import carla_ego_snapshot
from tf2_ros import Buffer,TransformListener
from rclpy.time import Time
from low_speed_validation import validate_speed_plan, validate_speed_timestamps
from carla_runtime_profile import camera_required, render_mode

def main():
    p=argparse.ArgumentParser();p.add_argument('--authorize-low-speed',action='store_true');p.add_argument('--authorize-rightmost',action='store_true');p.add_argument('--authorize-pull-over',action='store_true');p.add_argument('--authorize-weather-scenario',action='store_true');p.add_argument('--authorize-passenger',choices=['pickup','departure','pickup-approach']);p.add_argument('--mission-id');p.add_argument('--weather-resume-epoch',type=int);p.add_argument('--log-dir',default='/interactive_logs');p.add_argument('--candidate',default='SH-10208417');a=p.parse_args()
    if sum((a.authorize_rightmost,a.authorize_low_speed,a.authorize_pull_over,a.authorize_weather_scenario,bool(a.authorize_passenger)))>1:raise ValueError('choose exactly one experiment scope')
    log=Path(a.log_dir);permit=log/'mode-coordinator.enabled';permit.unlink(missing_ok=True)
    session,manager=session_verified(log)
    weather_before=None
    if a.authorize_weather_scenario:
        if not a.mission_id:raise RuntimeError('weather mission identity required')
        weather_before=Coordinator(log).snapshot()
        if weather_before.get('weather_route_pending'):raise RuntimeError('uncertain weather route')
        if a.weather_resume_epoch is not None:
            m=weather_before.get('weather_mission',{})
            if weather_before['epoch']!=a.weather_resume_epoch or m.get('mission_id')!=a.mission_id or m.get('phase')!='WEATHER_HOLD':
                raise RuntimeError('user STOP/new mission superseded auto resume')

    pickup_approach=a.authorize_passenger=='pickup-approach'
    passenger_before=None
    if a.authorize_passenger:
        passenger_before=Coordinator(log).snapshot();m=passenger_before.get('passenger_mission',{})
        expected_phase='PLANNING' if a.authorize_passenger in ('pickup','pickup-approach') else 'DEPARTURE_PLANNING'
        expected_holds=['PLANNING'] if a.authorize_passenger in ('pickup','pickup-approach') else []
        if (m.get('mission_id')!=a.mission_id or m.get('epoch')!=passenger_before['epoch'] or
            m.get('phase')!=expected_phase or m.get('holds')!=expected_holds or not m.get('weather_clear') or
            passenger_before.get('passenger_route_pending') or passenger_before.get('weather_route_pending')):
            raise RuntimeError('passenger HOLD/identity/route not ready')
    is_pull=a.authorize_pull_over or a.authorize_passenger=='pickup' or(pickup_approach and a.candidate=='SH-10204921')
    is_road=a.authorize_weather_scenario or a.authorize_passenger=='departure' or(pickup_approach and a.candidate=='ROAD-1647')
    if pickup_approach and not(is_pull or is_road):raise RuntimeError('outside bounded pickup demo scope')
    rviz=[]
    for process in Path('/proc').iterdir():
        if not process.name.isdigit():continue
        try:argv=(process/'cmdline').read_bytes().decode().split('\0')
        except (OSError,UnicodeError):continue
        if argv and Path(argv[0]).name=='rviz2':rviz.append(argv)
    if len(rviz)!=1 or not rviz_mode_calls_disabled(rviz[0]):
        raise RuntimeError('RViz mode services not structurally disabled; discovery alone is insufficient')
    # Fresh server namespace and loaded manager code must exist before STOP.
    if not pickup_approach:
        stop=subprocess.run(['python3',str(Path(__file__).with_name('mode_command.py')),'stop','--log-dir',str(log)],capture_output=True,text=True,timeout=40)
        (log/'deployment-stop.log').write_text(stop.stdout+stop.stderr)
        if stop.returncode:raise RuntimeError('bootstrap guarded STOP not confirmed')
    c=Coordinator(log);state=c.snapshot()
    if state['pending'] or state.get('weather_route_pending') or state.get('passenger_route_pending') or state['state']!='HOLD' or not state['confirmed'] or not state['last_stop_ok']:
        raise RuntimeError('unresolved requests or final STOP missing')
    rclpy.init();n=rclpy.create_node('mode_deployment_verifier');data={};counts={};subs=[]
    n.set_parameters([rclpy.parameter.Parameter('use_sim_time',value=True)])
    tf=Buffer();listener=TransformListener(tf,n)
    q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for key,topic,typ,qos in [('route','/planning/mission_planning/route',LaneletRoute,q),('trajectory','/planning/trajectory',Trajectory,qos_profile_sensor_data),('odom','/localization/kinematic_state',Odometry,qos_profile_sensor_data),('limit','/planning/scenario_planning/max_velocity',VelocityLimit,qos_profile_sensor_data)]:
        def cb(m,k=key):data[k]=(m,time.monotonic())
        subs.append(n.create_subscription(typ,topic,cb,qos))
    if is_pull or is_road or a.authorize_rightmost:
        extra=[('pull_path','/planning/scenario_planning/lane_driving/behavior_planning/path_with_lane_id','autoware_internal_planning_msgs/msg/PathWithLaneId'),('objects','/perception/object_recognition/objects','autoware_perception_msgs/msg/PredictedObjects'),('pull_info','/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/info/goal_planner','visualization_msgs/msg/MarkerArray')]
        for key,topic,typ in extra:
            subs.append(n.create_subscription(get_message(typ),topic,lambda m,k=key:data.update({k:(m,time.monotonic())}),qos_profile_sensor_data))
    try:
        end=time.monotonic()+2
        while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
        wanted={'sensor_msgs/msg/PointCloud2','sensor_msgs/msg/Imu'}
        if camera_required():wanted.add('sensor_msgs/msg/Image')
        for topic,types in n.get_topic_names_and_types():
            if topic.startswith('/sensing/') and (types[0] in wanted or topic.startswith('/sensing/gnss/')):
                key='gnss' if topic.startswith('/sensing/gnss/') else types[0]
                counts.setdefault(key,0)
                def cb(m,k=key,t=topic):
                    counts[k]+=1
                    if t=='/sensing/lidar/top/pointcloud_before_sync':data['lidar']=(m,time.monotonic())
                subs.append(n.create_subscription(get_message(types[0]),topic,cb,qos_profile_sensor_data))
        end=time.monotonic()+5
        while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
        callers=[]
        names=n.get_node_names_and_namespaces()
        if len(names)!=len(set(names)):raise RuntimeError('duplicate ROS nodes in test session')
        for name,ns in n.get_node_names_and_namespaces():
            for service,_ in n.get_client_names_and_types_by_node(name,ns):
                if service in ['/api/operation_mode/change_to_autonomous','/api/operation_mode/change_to_stop']:
                    callers.append({'node':name,'service':service})
        allowed_callers={'interactive_pose_manager'}
        if a.authorize_weather_scenario and a.weather_resume_epoch is not None:allowed_callers.add('weather_pull_over_executor')
        if a.authorize_passenger:allowed_callers.add('passenger_pull_over_executor')
        if any(x['node'] not in allowed_callers for x in callers):raise RuntimeError('uncontrolled mode client: '+str(callers))
        if sum(x=='interactive_pose_manager' for x in n.get_node_names())!=1:raise RuntimeError('manager node not unique')
        if any(counts.get(k,0)<3 for k in wanted|{'gnss'}):raise RuntimeError('sensing missing: '+str(counts))
        if not all(k in data for k in ['route','odom','trajectory','limit','lidar']):raise RuntimeError('missing planning/sensing inputs: '+str(list(data)))
        now=time.monotonic();route=data['route'][0];odom=data['odom'][0];traj=data['trajectory'][0]
        base=tf.lookup_transform('map','base_link',Time())
        if math.hypot(base.transform.translation.x-odom.pose.pose.position.x,base.transform.translation.y-odom.pose.pose.position.y)>.3:
            raise RuntimeError('map/base_link TF and localization disagree')
        if any(now-data[k][1]>1 for k in ['odom','trajectory','limit','lidar']):raise RuntimeError('stale localization/planning/sensing/cap')
        validate_speed_plan(1., data['limit'][0].max_velocity,
                            (x.longitudinal_velocity_mps for x in traj.points))
        def stamp_s(t):return t.sec+t.nanosec*1e-9
        validate_speed_timestamps(n.get_clock().now().nanoseconds*1e-9,
                                  stamp_s(data['limit'][0].stamp),stamp_s(traj.header.stamp))
        ids={s.preferred_primitive.id for s in route.segments}
        if len(ids)!=1:raise RuntimeError('short test must stay on one road lanelet')
        client=carla.Client('127.0.0.1',2000);client.set_timeout(3);world=client.get_world();physical=carla_ego_snapshot(world)
        if world.get_settings().no_rendering_mode != (render_mode()=='no-rendering'):
            raise RuntimeError('render/sensor profile differs from CARLA world')
        if physical is None or physical['speed']>=.1:raise RuntimeError('stationary Ego not confirmed')
        egos=[e for e in world.get_actors().filter('vehicle.*')if e.attributes.get('role_name')=='ego_vehicle'];ego=egos[0]
        if ego.type_id!='vehicle.ford.crown' or 'Town03' not in world.get_map().name:raise RuntimeError('wrong vehicle/map')
        if world.get_weather().precipitation>=20:raise RuntimeError('dry test required')
        wp=world.get_map().get_waypoint(ego.get_location())
        if wp.is_junction or (not (is_pull or is_road) and any(w.is_junction for w in wp.next(12)+wp.previous(12))):raise RuntimeError('intersection too close')
        if any(e.id!=ego.id and e.type_id.startswith(('vehicle.','walker.')) and e.get_location().distance(ego.get_location())<25 for e in world.get_actors()):raise RuntimeError('nearby dynamic actor')
        actual=ego.get_transform();f=actual.get_forward_vector()
        rear=(actual.location.x-1.14294*f.x,-(actual.location.y-1.14294*f.y))
        if math.dist(rear,(odom.pose.pose.position.x,odom.pose.pose.position.y))>.25:raise RuntimeError('CARLA rear axle/localization mismatch')
        import numpy as np
        from sensor_msgs_py.point_cloud2 import read_points_numpy
        scan=data['lidar'][0];lt=tf.lookup_transform('base_link',scan.header.frame_id,Time()).transform
        x,y,z,w=lt.rotation.x,lt.rotation.y,lt.rotation.z,lt.rotation.w
        rot=np.array([[1-2*y*y-2*z*z,2*x*y-2*z*w,2*x*z+2*y*w],[2*x*y+2*z*w,1-2*x*x-2*z*z,2*y*z-2*x*w],[2*x*z-2*y*w,2*y*z+2*x*w,1-2*x*x-2*y*y]])
        pts=read_points_numpy(scan,field_names=['x','y','z'],skip_nans=True)@rot.T+np.array([lt.translation.x,lt.translation.y,lt.translation.z])
        occupied=(pts[:,0]>4.17)&(pts[:,0]<12.2)&(abs(pts[:,1])<1.1)&(pts[:,2]>.2)&(pts[:,2]<2.)
        if occupied.any():raise RuntimeError('LiDAR returns in short forward swept corridor')
        pos=odom.pose.pose.position;goal=route.goal_pose.position;distance=math.hypot(pos.x-goal.x,pos.y-goal.y)
        if not (is_pull or is_road) and not 5<=distance<=12:raise RuntimeError('test goal must be 5-12m away')
        from pull_over.geometry import footprint,contained
        root=ET.parse('/home/aw/autoware_map/Town03/lanelet2_map.osm').getroot()
        def tags(e):return {t.get('k'):t.get('v')for t in e.findall('tag')}
        nodes={e.get('id'):(float(tags(e)['local_x']),float(tags(e)['local_y']))for e in root.findall('node')}
        ways={e.get('id'):[nodes[x.get('ref')]for x in e.findall('nd')]for e in root.findall('way')}
        lane=next(e for e in root.findall('relation')if int(e.get('id')) in ids)
        b={m.get('role'):m.get('ref')for m in lane.findall('member')if m.get('role') in ['left','right']};poly=ways[b['left']]+ways[b['right']][::-1]
        def body(p):
            q=p.orientation;return footprint(p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
        pull_validation=None
        if a.authorize_rightmost:
            from dynamic_routing.lanelet_graph import LaneletGraph
            from pull_over.rightmost_lane import RightmostLaneDetector
            from pull_over.rightmost_validation import validate_stop_path
            from pull_over.weather_execution import scene_clear
            from pull_over.live_validation import selected_goal_clearances
            from rosidl_runtime_py.convert import message_to_ordereddict
            detector=RightmostLaneDetector(LaneletGraph('/home/aw/autoware_map/Town03/lanelet2_map.osm'))
            request=json.loads((log/'rightmost-request.json').read_text())
            if request['result']!='RIGHTMOST_LANE_STOP' or request['state']!='VALIDATE_STOP_ROUTE' or request['lane_change_requested']:
                raise RuntimeError('rightmost request does not authorize this scope')
            if request['epoch']+2!=state['epoch'] or request['actor_id']!=ego.id or request['selection']['result']!='NO_AVAILABLE_SHOULDER':
                raise RuntimeError('stale rightmost request or shoulder selection')
            target=request['detection']['target_lanelet']
            if ids!={target} or route.allow_modification:raise RuntimeError('wrong rightmost road route')
            if math.dist(request['plan']['goal_pose'][:2],(goal.x,goal.y))>.01:raise RuntimeError('rightmost goal changed')
            for k in ('pull_path','objects'):
                if k not in data or time.monotonic()-data[k][1]>1:raise RuntimeError('stale rightmost input: '+k)
            age=n.get_clock().now().nanoseconds*1e-9-stamp_s(data['objects'][0].header.stamp)
            if not 0<=age<1:raise RuntimeError('stale object simulation timestamp')
            pull_validation,samples=validate_stop_path(data['pull_path'][0],odom.pose.pose,route.goal_pose,detector,target)
            clear,details=scene_clear(message_to_ordereddict(data['objects'][0]),[p[:2]for p in samples])
            if not clear:raise RuntimeError('rightmost object corridor blocked')
            scene=selected_goal_clearances(world,pull_validation['goal_pose'],goal.z)
            if min(scene.values())<15:raise RuntimeError('rightmost goal near junction or crosswalk')
            pull_validation.update(scene=scene,objects=details)
            atomic(log/'rightmost-admitted-path.json',message_to_ordereddict(data['pull_path'][0]))
        if is_pull:
            from pull_over.live_validation import validate_native_path
            from pull_over.shoulder_segments import location_for
            if ids!={location_for(a.candidate,'/home/aw/autoware_map/Town03/lanelet2_map.osm')[0]} or not route.allow_modification:raise RuntimeError('wrong trial route/goal policy')
            for k in ('pull_path','objects','pull_info'):
                if k not in data or time.monotonic()-data[k][1]>1:raise RuntimeError('fresh Pull Over input missing: '+k)
            objects=data['objects'][0]
            age=n.get_clock().now().nanoseconds*1e-9-stamp_s(objects.header.stamp)
            if not 0<=age<1 or objects.header.frame_id!='map':raise RuntimeError('objects timestamp/frame invalid')
            if not any(m.text.startswith('SHIFT') for m in data['pull_info'][0].markers):raise RuntimeError('SHIFT selection not observed')
            pull_validation,samples=validate_native_path(data['pull_path'][0],odom.pose.pose,'/home/aw/autoware_map/Town03/lanelet2_map.osm',a.candidate)
            # Reuse the Phase20/21 conservative whole-body + predicted-object
            # envelope. Distant map objects are not path collisions; unknown
            # shapes/predictions still reject, as do stale observations above.
            from pull_over.weather_execution import scene_clear
            from rosidl_runtime_py.convert import message_to_ordereddict
            scene_ok,scene_details=scene_clear(message_to_ordereddict(objects),[p[:2]for p in samples])
            if not scene_ok:raise RuntimeError('predicted object intersects Pull Over corridor')
            pull_validation['object_corridor_check']=scene_details
            for actor in world.get_actors():
                if actor.id!=ego.id and actor.type_id.startswith(('vehicle.','walker.')):
                    pos=actor.get_location()
                    if any(math.hypot(pos.x-x,pos.y+y)<8 for x,y,_ in samples):raise RuntimeError('actor near full approach corridor')
            # Installed Goal Planner must retain its dynamic safety checks.
            from rcl_interfaces.srv import GetParameters
            cli=n.create_client(GetParameters,'/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/get_parameters')
            if not cli.wait_for_service(timeout_sec=3):raise RuntimeError('planner settings unavailable')
            req=GetParameters.Request();req.names=['goal_planner.path_safety_check.safety_check_params.enable_safety_check','goal_planner.goal_search.parking_policy','goal_planner.goal_search.margin_from_boundary']
            future=cli.call_async(req);rclpy.spin_until_future_complete(n,future,timeout_sec=3)
            if not future.done() or not future.result().values[0].bool_value or future.result().values[1].string_value!='right_side':raise RuntimeError('planner safety/policy not verified')
            placement=future.result().values[2]
            if placement.type!=3 or not math.isfinite(placement.double_value) or placement.double_value<.15:raise RuntimeError('native goal placement offset invalid')
            # This readback is not path certification: validate_native_path above
            # already checked the actual output and fixed full-body +0.15 m margin.
            pull_validation['goal_boundary_margin_m']=placement.double_value
            n.destroy_client(cli)
            pull_validation.update(regulation='UNKNOWN; controlled CARLA physical experiment only',obstacle_scope='fresh predicted-object corridor check + CARLA corridor actor census + native safety enabled')
            from rosidl_runtime_py.convert import message_to_ordereddict
            from pull_over.live_validation import prepare_controlled_trial
            if pickup_approach:
                from passenger.pickup_approach import validate_trial_context
                proposal=validate_trial_context(log,route,world,ego) # approach only; no boarding permission or WEATHER request
            else:proposal=prepare_controlled_trial(world,route,data['pull_path'][0],odom.pose.pose,pull_validation,'/home/aw/autoware_map/Town03/lanelet2_map.osm','/project/config/vehicles/ford_crown/vehicle_info.param.yaml')
            pull_validation['manager_proposal']=proposal
            atomic(log/'pull-over-admitted-path.json',message_to_ordereddict(data['pull_path'][0]))
        elif is_road:
            from pull_over.weather_execution import validate_path
            if ids!={1647} or route.allow_modification:raise RuntimeError('weather mission must start/resume original fixed road destination')
            for k in ('pull_path','objects','pull_info'):
                if k not in data or time.monotonic()-data[k][1]>1:raise RuntimeError('missing fresh scene/path: '+k)
            objects=data['objects'][0]
            if objects.header.frame_id!='map' or not 0<=n.get_clock().now().nanoseconds*1e-9-stamp_s(objects.header.stamp)<1:
                raise RuntimeError('scene not freshly empty')
            from rosidl_runtime_py.convert import message_to_ordereddict
            from pull_over.weather_execution import scene_clear
            clear,scene_evidence=scene_clear(message_to_ordereddict(objects),[(p.point.pose.position.x,p.point.pose.position.y)for p in data['pull_path'][0].points])
            if not clear:raise RuntimeError('object prediction intersects conservative weather corridor')
            from rcl_interfaces.srv import GetParameters
            settings=n.create_client(GetParameters,'/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/get_parameters')
            if not settings.wait_for_service(timeout_sec=2):raise RuntimeError('native safety settings missing')
            req=GetParameters.Request();req.names=['goal_planner.path_safety_check.safety_check_params.enable_safety_check','start_planner.check_shift_path_lane_departure']
            f=settings.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=2)
            if not f.done() or not all(v.bool_value for v in f.result().values):raise RuntimeError('native collision/lane departure checks not enabled')
            n.destroy_client(settings)
            kind='resume' if a.weather_resume_epoch is not None or a.authorize_passenger=='departure' else 'normal' 
            pull_validation,samples=validate_path(data['pull_path'][0],odom.pose.pose,'/home/aw/autoware_map/Town03/lanelet2_map.osm',kind)
            if a.authorize_weather_scenario and a.weather_resume_epoch is not None and weather_before.get('weather_mission',{}).get('stop_strategy')=='RIGHTMOST_LANE_STOP':
                from dynamic_routing.lanelet_graph import LaneletGraph
                from pull_over.rightmost_lane import RightmostLaneDetector
                from pull_over.rightmost_validation import validate_rightmost_resume_scope,validate_stop_path
                detector=RightmostLaneDetector(LaneletGraph('/home/aw/autoware_map/Town03/lanelet2_map.osm'))
                scope=validate_rightmost_resume_scope(weather_before,a.mission_id,a.weather_resume_epoch,odom.pose.pose,route.goal_pose,detector,ego.id)
                native,samples=validate_stop_path(data['pull_path'][0],odom.pose.pose,route.goal_pose,detector,scope['lanelet_id'])
                pull_validation.update(rightmost_resume_scope=scope,same_road_native_path=native)
            elif not 8<distance<40:raise RuntimeError('bounded weather mission distance invalid')
            for actor in world.get_actors():
                if actor.id!=ego.id and actor.type_id.startswith(('vehicle.','walker.')):
                    pos=actor.get_location()
                    if any(math.hypot(pos.x-x,pos.y+y)<8 for x,y,_ in samples):raise RuntimeError('actor near weather corridor')
            if a.weather_resume_epoch is not None:
                expected=weather_before['weather_mission']['destination']
                actual=[goal.x,goal.y,math.atan2(2*route.goal_pose.orientation.w*route.goal_pose.orientation.z,1-2*route.goal_pose.orientation.z**2)]
                if any(abs(x-y)>1e-6 for x,y in zip(expected,actual)):raise RuntimeError('resume goal changed')
            from rosidl_runtime_py.convert import message_to_ordereddict
            atomic(log/('passenger-admitted-path.json' if a.authorize_passenger else 'weather-admitted-path.json'),message_to_ordereddict(data['pull_path'][0]))
        elif not all(contained(body(p),poly)for p in [odom.pose.pose,route.goal_pose]+[t.pose for t in traj.points]):raise RuntimeError('test body/corridor not inside single road')
        # Existing drive-ready gate includes route/localization/mode/planning.
        ready=subprocess.run(['python3','/project/scripts/run/interactive_ros_check.py','wait-drive-ready','--timeout','15'],capture_output=True,text=True,timeout=20)
        (log/'deployment-ready.log').write_text(ready.stdout+ready.stderr)
        if ready.returncode:raise RuntimeError('native drive-ready checks failed')
        state=c.snapshot()
        if state['pending'] or state['state']!='HOLD' or not state['confirmed']:raise RuntimeError('HOLD changed during preflight')
        receipt={'init':session['init'],'manager':manager['process'],'hashes':hashes(),'created':time.monotonic(),'epoch':state['epoch'],'checks_passed':True,'route_uuid':[int(v) for v in route.uuid.uuid],'goal':[goal.x,goal.y],'ego_id':ego.id,'max_speed_mps':1.,'callers':callers,'sensor_counts':counts,'weather_auto_resume':False,'scope':'one explicit short low-speed test, expires after STOP/epoch change or 600s'}
        if a.authorize_rightmost:receipt.update(scope='one WEATHER rightmost same-road stop; no lane change or auto Resume',rightmost=pull_validation)
        if a.authorize_pull_over:receipt.update(scope='one controlled '+a.candidate+' Pull Over experiment; no weather Resume',pull_over=pull_validation)
        if a.authorize_weather_scenario:
            if (state['epoch']!=weather_before['epoch']+2 or state.get('drive_inhibit') or state.get('passenger_mission',{}).get('holds') or state.get('weather_mission')!=weather_before.get('weather_mission')):raise RuntimeError('concurrent STOP/HOLD/mission change during weather admission')
            receipt.update(scope='bounded weather mission on lane1647; native route/path validation required at every transition',
                weather_scenario={'mission_id':a.mission_id,'kind':kind,'destination':[goal.x,goal.y,math.atan2(2*route.goal_pose.orientation.w*route.goal_pose.orientation.z,1-2*route.goal_pose.orientation.z**2)],'path_validation':pull_validation},
                weather_auto_resume=True)
        if a.authorize_passenger:
            m=state.get('passenger_mission',{})
            if state['epoch']!=passenger_before['epoch']+(0 if pickup_approach else 2) or m!=passenger_before['passenger_mission']:
                raise RuntimeError('STOP/event superseded passenger admission')
            if a.authorize_passenger=='departure':
                desired=m['request'].get('next_destination')
                actual=[goal.x,goal.y,math.atan2(2*route.goal_pose.orientation.w*route.goal_pose.orientation.z,1-2*route.goal_pose.orientation.z**2)]
                if desired is None or any(abs(x-y)>1e-6 for x,y in zip(desired,actual)):raise RuntimeError('passenger destination changed')
            if pickup_approach:
                from passenger.pickup_approach import validate_trial_context
                validate_trial_context(log,route,world,ego)
                receipt['hold_policy']='CURRENT_OWNED_HOLD'
            receipt.update(scope='TEST_ADAPTER passenger approach only; no boarding or legal certification'if pickup_approach else'TEST_ADAPTER passenger experiment on SH-10204921; no legal certification',
                passenger_scenario={'mission_id':m['mission_id'],'request_id':m['request_id'],'kind':a.authorize_passenger,'path_validation':pull_validation})
        atomic(log/'mode-deployment-validation.json',receipt)
        if a.authorize_rightmost or a.authorize_low_speed or is_pull or is_road:atomic(permit,receipt)
        print(json.dumps(receipt))
    finally:n.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
