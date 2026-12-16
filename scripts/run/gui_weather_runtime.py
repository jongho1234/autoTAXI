"""Persistent GUI hook for the shared weather executor; no vehicle commands."""
import json, math, os, subprocess, sys, time
from pathlib import Path
class GuiWeatherRuntime:
 def __init__(self,manager):
  self.manager=manager;self.process=None;self.monitor=None;self.rain_latched=False
  self.recovery=None;self.forward=None;self.passenger_weather_handoff=None
 def recovery_status(self,state,**details):
  passenger=(self.forward or {}).get('passenger_request')
  if passenger:
   self.manager.log('passenger_forward_recovery',state=state,request_id=passenger,**details)
   return
  self.manager.write_json('gui-weather-recovery-status.json',dict(state=state,**details))
  self.manager.log('weather_normal_goal_recovery',state=state,**details)

 def recover(self,raining):
  m=self.manager
  handoff=Path(m.log_dir)/'weather-normal-goal-handoff.json'
  pending_passenger=self.passenger_weather_handoff
  if pending_passenger is not None:
   forward=self.forward
   if forward is not None and not forward.get('cancel') and forward['step']!='passenger_ready':
    return
   self.passenger_weather_handoff=None
   try:
    if forward is None or forward.get('cancel'):
     raise RuntimeError('Passenger Goal search settings were not confirmed')
    self.resume_preset_passenger(pending_passenger,m.mode_coordinator.snapshot(),raining)
   except (ValueError,RuntimeError,OSError) as error:
    if forward is not None:
     forward['cancel']=str(error)
    self.recovery_status('BLOCKED',reason=str(error))
   return
  if self.process is not None:
   exit_code=self.process.poll()
   if exit_code is None:return
   # Do not overwrite the parameter lease while Passenger is restoring it.
   if self.forward is not None and self.forward.get('passenger_request'):return
   self.process=None
   if exit_code or not handoff.exists():return
   try:
    record=json.loads(handoff.read_text())
    handoff.unlink()
    state=m.mode_coordinator.snapshot()
    weather=state.get('weather_mission',{})
    if record.get('preset_event'):
     self.resume_preset_passenger(record, state, raining)
     return
    if (raining or state['epoch']!=record['epoch'] or state['state']!='HOLD'
        or not state['confirmed'] or state['pending'] or state.get('weather_route_pending')
        or weather.get('phase')!='COMPLETED' or weather.get('mission_id')!=record['mission_id']
        or m.goal_generation!=record['goal_generation']
        or m.iteration_state().get('iteration')!=record['iteration']
        or getattr(getattr(m,'passenger_port',None),'request',None)):
     raise RuntimeError('weather Goal handoff cancelled or superseded')
    if record.get('retained_route_uuid'):
     from autoware_adapi_v1_msgs.msg import RouteState
     from interactive_gui_mode import queue_drive
     route=m.initial_route_observed
     route_uuid=record['retained_route_uuid']
     if (m.route_transition_inflight or m.route_state!=RouteState.SET or route is None
         or bytes(route.uuid.uuid).hex()!=route_uuid):
      raise RuntimeError('retained Route replaced before in-lane weather resume')
     queue_drive(m.log_dir,m.mode_coordinator,expected_epoch=record['epoch'])
     self.recovery_status('IN_LANE_NORMAL_DRIVE_QUEUED',route_uuid=route_uuid)
    elif record.get('shoulder_lanelet'):
     self.begin_forward_recovery(record)
    else:
     self.send_recovery_goal(record)
   except (ValueError,RuntimeError,OSError) as error:
    self.recovery_status('BLOCKED',reason=str(error))
   return
  if self.forward is not None:
   if not self.forward.get('passenger_request'):
    self.poll_forward_recovery(raining)
   return
  pending=self.recovery
  if pending is None:return
  generation,epoch,deadline=pending
  try:
   state=m.mode_coordinator.snapshot()
   if raining or m.goal_generation!=generation or state['epoch']!=epoch:
    raise RuntimeError('weather Goal recovery cancelled or superseded')
   if time.monotonic()>=deadline:
    raise RuntimeError('normal Route confirmation timed out')
   reply=m.read_json('route-response.json')
   if m.route_transition_inflight:return
   if reply.get('goal_generation')!=generation or reply.get('message')=='route request pending':return
   if not reply.get('success'):raise RuntimeError(str(reply.get('message')))
   from interactive_gui_mode import queue_drive
   queue_drive(m.log_dir,m.mode_coordinator,expected_epoch=epoch)
   self.recovery_status('NORMAL_DRIVE_QUEUED',generation=generation)
  except (ValueError,RuntimeError,OSError) as error:
   self.recovery_status('BLOCKED',reason=str(error))
  self.recovery=None

 def arm_manual_passenger_weather(self, state):
  from uuid import uuid4
  from autoware_adapi_v1_msgs.msg import RouteState
  from coordinator_deployment import verify_permit
  from passenger.weather_handoff import register, scope, source_matches
  from route_ownership import _plain

  m=self.manager
  request=getattr(getattr(m,'passenger_port',None),'request',None)
  leg=getattr(m,'passenger_leg',None)
  route=getattr(m,'passenger_native_route',None)
  if not (state['state']=='DRIVING' and request and m.passenger_onboard
          and leg in ('waypoint','dropoff') and m.passenger_door_sequence is None
          and m.passenger_drive_queued and m.passenger_expected_epoch==state['epoch']
          and not getattr(m,'passenger_recovery_failure',None)
          and (not self.forward or self.forward['step']=='passenger_stop_active')
          and scope(state).get('phase') not in ('ARMED','WEATHER','RECOVERED')
          and route is not None and m.route_state==RouteState.SET
          and m.passenger_goal_generation==m.goal_generation
          and bytes(route.uuid.uuid).hex()==m.passenger_route_uuid
          and source_matches(state,list(route.uuid.uuid),m.goal_generation)
          and verify_permit(m.log_dir,state['epoch'])):
   return
  permit=json.loads((Path(m.log_dir)/'mode-coordinator.enabled').read_text())
  if permit.get('scope')!='interactive_gui':
   return
  event_id=uuid4().hex[:12]
  try:
   register(m.mode_coordinator,event_id=event_id,request_id=request['request_id'],
            route_uuid=list(route.uuid.uuid),generation=m.goal_generation,
            goal=_plain(route.goal_pose),epoch=state['epoch'],
            iteration=m.iteration_state()['iteration'],leg=leg,once=False)
  except RuntimeError:
   return
  m.log('manual_passenger_weather_bound',request_id=request['request_id'],leg=leg,
        route_uuid=m.passenger_route_uuid,event_id=event_id)

 def resume_preset_passenger(self, record, state, raining):
  from dataclasses import replace
  from autoware_adapi_v1_msgs.msg import RouteState
  from interactive_gui_mode import queue_drive
  from passenger.weather_handoff import same_goal, scope, settled, source_matches
  from route_ownership import _plain
  m=self.manager
  event=scope(state)
  mission=state.get('weather_mission') or {}
  request=getattr(getattr(m,'passenger_port',None),'request',None)
  route=m.passenger_native_route if request else None
  restored=event.get('recovered_uuid')
  if not (not raining and settled(state) and state['state']=='HOLD' and state['confirmed']
          and state['epoch']==record['epoch']==event.get('epoch')
          and event.get('phase')=='RECOVERED' and event.get('id')==record['preset_event']
          and mission.get('mission_id')==record['mission_id']==event.get('weather_mission')
          and mission.get('phase')=='COMPLETED' and request
          and request['request_id']==event.get('request_id') and m.passenger_onboard
          and m.passenger_leg==event.get('leg','dropoff') and m.passenger_door_sequence is None
          and not getattr(m,'passenger_recovery_failure',None)
          and m.passenger_expected_epoch<=event['epoch']
          and m.passenger_goal_generation==m.goal_generation==event['generation']==record['goal_generation']
          and m.iteration_state().get('iteration')==event['iteration']==record['iteration']
          and route is not None and m.route_state==RouteState.SET
          and source_matches(state,restored,event['generation'])
          and list(route.uuid.uuid)==restored and bytes(restored).hex()==record['retained_route_uuid']
          and same_goal(event['goal'],_plain(route.goal_pose))):
   raise RuntimeError('Passenger weather recovery superseded or accepted destination not confirmed')
  candidate=getattr(m,'passenger_candidate',None)
  if getattr(candidate,'stop_strategy',None)=='SHOULDER_STOP':
   if self.forward is None:
    self.begin_forward_recovery(record,passenger_request=request['request_id'],
                                goal_window_leg=m.passenger_leg,stop=candidate)
    self.passenger_weather_handoff=record
    return
   if (self.forward.get('passenger_request')!=request['request_id']
       or self.forward['step']!='passenger_ready' or self.forward.get('cancel')):
    raise RuntimeError('Passenger Goal search settings are not ready for recovery')
  # Submission still goes through the same GUI Drive and fresh physical-HOLD
  # checks. The queue lock checks the one-use grant again against user STOP.
  queue_drive(m.log_dir,m.mode_coordinator,expected_epoch=event['epoch'],
              preset_weather_event=event['id'])
  m.passenger_route_uuid=bytes(restored).hex()
  m.passenger_expected_epoch=event['epoch']
  m.passenger_scope=replace(m.passenger_scope,epoch=event['epoch'])
  m.passenger_completion=None
  m.passenger_stop_future=None
  m.update_iteration_state('ROUTE_SET',goal_generation=m.goal_generation)
  if self.forward is not None:
   m.passenger_drive_queued_wall=time.time()
   self.forward['step']='passenger_route'
  self.recovery_status('PASSENGER_DRIVE_QUEUED',route_uuid=m.passenger_route_uuid)

 def send_recovery_goal(self,record):
  m=self.manager
  from geometry_msgs.msg import PoseStamped
  from rosidl_runtime_py.set_message import set_message_fields
  message=PoseStamped()
  message.header.frame_id='map'
  set_message_fields(message.pose,record['pose'])
  before=m.goal_generation
  if self.forward is not None:
   native=m.initial_route_observed
   self.forward['previous_uuid']=bytes(native.uuid.uuid).hex() if native is not None else None
   self.forward['requested_at']=time.monotonic()
  m.on_goal(message)
  if m.goal_generation!=before+1:
   raise RuntimeError(m.read_json('last-selection-error.json').get('reason','normal Goal rejected'))
  self.recovery=(m.goal_generation,m.mode_coordinator.ticket(),time.monotonic()+120.)
  self.recovery_status('WAITING_NORMAL_ROUTE',generation=m.goal_generation)

 def begin_forward_recovery(self,record,*,passenger_request=None,goal_window_leg=None,stop=None):
  from rcl_interfaces.srv import GetParameters,SetParametersAtomically
  m=self.manager
  base='/planning/scenario_planning/'
  bpp=base+'lane_driving/behavior_planning/behavior_path_planner'
  settings=[]
  if record.get('shoulder_lanelet'):
   settings.extend(((bpp,'start_planner.enable_back',False,False),
       (base+'velocity_smoother','post_min_trajectory_length',45.0,False)))
  if goal_window_leg:
   # Keep the longitudinal window local to this Passenger leg. A tight bend
   # rarely has an entry to one exact spot, so let the planner slide along it.
   tight=m.passenger_sites.shoulders.curve_radius(stop.lanelet_id,stop.rear_axle_pose)<30.
   for direction in ('backward','forward'):
    settings.append((bpp,'goal_planner.goal_search.'+direction+'_goal_search_length',
                     8. if tight and not (direction=='forward' and getattr(m,'passenger_on_shoulder',False)) else 0.1,True))
   # Right-side GoalSearcher uses this as clearance from the outer edge.
   # Restore with this leg's Goal window at arrival or cancellation in HOLD.
   settings.append((bpp,'goal_planner.goal_search.margin_from_boundary',0.25,True))
   # Finer steps let the closest reachable stop beside the passenger win.
   settings.append((bpp,'goal_planner.goal_search.lateral_offset_interval',0.25,True))
   if passenger_request and os.getenv('CROWN_PASSENGER_FORWARD_PARKING') == '1':
    parking_params='goal_planner.pull_over.'
    settings.append((
        bpp,parking_params+'parallel_parking.backward.enable_arc_backward_parking',False,True))
    settings.append((bpp,parking_params+'freespace_parking.enable_freespace_parking',False,True))
  parameters=[dict(name=name,target=target,stop_goal_window=stop_goal_window,
       get=m.create_client(GetParameters,node+'/get_parameters'),
       put=m.create_client(SetParametersAtomically,node+'/set_parameters_atomically'))
       for node,name,target,stop_goal_window in settings]
  self.forward=dict(record=record,parameters=parameters,parameter_index=0,
                    step='read',future=None,cancel=None,deadline=time.monotonic()+120.,
                    generation=m.goal_generation,passenger_request=passenger_request,
                    needs_merge=bool(record.get('shoulder_lanelet')),goal_window_leg=goal_window_leg)
  self.forward_guard('WAITING')

 def forward_guard(self,status):
  if self.forward.get('passenger_request'):return
  m=self.manager
  m.write_json('weather-forward-drive.json',dict(status=status,
               generation=self.forward['generation'],route_uuid=self.forward.get('uuid'),
               active=self.forward.get('active',True)))

 def parameter_request(self,parameter,change=None):
  from rcl_interfaces.srv import GetParameters,SetParametersAtomically
  from rclpy.parameter import Parameter
  name=parameter['name']
  if change is None:
   req=GetParameters.Request();req.names=[name]
   return parameter['get'].call_async(req)
  req=SetParametersAtomically.Request()
  req.parameters=[Parameter(name,value=change).to_parameter_msg()]
  return parameter['put'].call_async(req)

 def route_geometry(self,route):
  deps=str(Path(self.manager.log_dir)/'gui-weather-deps')
  if deps not in sys.path:sys.path.insert(0,deps)
  from shapely.geometry import Polygon
  from shapely.ops import unary_union
  from pull_over.shoulder_segments import map_inventory
  inventory=map_inventory(self.manager.args.map_path)
  shoulder=Polygon(inventory.rows[self.forward['record']['shoulder_lanelet']]['polygon'])
  roads=[]
  for lid in {str(s.preferred_primitive.id) for s in route.segments}:
   if lid not in inventory.road_lanelets:
    continue
   bounds=inventory.bounds[lid]
   polygon=Polygon([p[:2] for p in inventory.ways[bounds['left']]]+
                   [p[:2] for p in reversed(inventory.ways[bounds['right']])])
   if polygon.is_valid:roads.append(polygon)
  if not roads:raise ValueError('no main-road polygon on recovery Route')
  return shoulder,unary_union(roads)

 def recovery_stage(self,stage,reason):
  key=(stage,reason)
  if self.forward.get('last_stage')!=key:
   self.forward['last_stage']=key
   self.recovery_status(stage,reason=reason,route_uuid=self.forward.get('uuid'))

 def reconfirm_recovery_hold(self,epoch):
  from mode_observation import PhysicalStopWindow,carla_ego_snapshot,mode_confirmed
  m=self.manager;f=self.forward
  if 'stop_window' not in f:f['stop_window']=PhysicalStopWindow()
  window=f['stop_window'];now=time.monotonic()
  sample=carla_ego_snapshot(m.world,wait=False)
  odom=getattr(m,'last_odom_message',None)
  mode=m.operation_mode
  stable_mode=mode is not None and mode_confirmed(mode[0],m.operation_mode_in_transition,
                                                 m.mode_debug,m.mode_debug_received_at,now)
  if not stable_mode or sample is None or odom is None:
   window.reset()
   return False,'fresh STOP mode, CARLA snapshot and odometry required'
  stamp=odom.header.stamp.sec+odom.header.stamp.nanosec*1e-9
  odom_ok=(0<=now-m.last_odom_received_at<1. and
           0<=sample['sim_time']-stamp<.3 and abs(odom.twist.twist.linear.x)<.1)
  if not odom_ok or sample['speed']>=.1:
   window.reset()
   return False,'Ego is moving or stationary odometry is stale'
  if window.previous is not None and sample['frame']==window.previous[0]:
   if now-window.previous[2]>=1.:window.reset()
   return False,'waiting for advancing CARLA frames'
  if not window.update(sample,True,now):
   return False,'waiting for two simulated seconds of physical STOP'
  if not m.mode_coordinator.confirm_hold(True,expected_epoch=epoch):
   return False,'Coordinator did not reconfirm HOLD for the current epoch'
  return True,'Coordinator reconfirmed physical HOLD'

 def reconfirm_passenger_route_hold(self,state,generation,route_uuid):
  ownership=state.get('route_ownership') or {}
  lease=ownership.get('lease') or {}
  if (state['state']!='HOLD' or state['pending'] or ownership.get('pending')
      or ownership.get('awaiting_route') or lease.get('phase')!='ACTIVE'
      or lease.get('epoch')!=state['epoch'] or lease.get('generation')!=generation
      or bytes(ownership.get('route_uuid') or []).hex()!=route_uuid):
   return False,'waiting for current Passenger Route ownership and settled HOLD'
  return self.reconfirm_recovery_hold(state['epoch'])

 def merged(self,shape):
  import carla
  from shapely.geometry import Polygon
  from pull_over.geometry import footprint
  egos=[e for e in self.manager.world.get_actors().filter('vehicle.*')
        if e.attributes.get('role_name')=='ego_vehicle']
  if len(egos)!=1 or egos[0].get_velocity().length()<.1:return False
  transform=egos[0].get_transform()
  rear=transform.transform(carla.Location(x=-1.14294))
  body=Polygon(footprint(rear.x,-rear.y,-math.radians(transform.rotation.yaw),margin=0.))
  shoulder,road=shape
  return road.covers(body) and not shoulder.intersects(body)

 def poll_forward_recovery(self,raining):
  from rcl_interfaces.msg import ParameterType
  m=self.manager;f=self.forward;state=m.mode_coordinator.snapshot()
  step=f['step']
  passenger=f.get('passenger_request')
  if passenger:
   generation,epoch,deadline=f['generation'],f['record']['epoch'],f['deadline']
   request=getattr(m.passenger_port,'request',None)
   if not f.get('merged') and (not request or request['request_id']!=passenger):
    f['cancel']=f['cancel'] or 'Passenger call ended before main-road merge'
  else:
   generation,epoch,deadline=self.recovery or (
       f['record']['goal_generation'],f['record']['epoch'],f['deadline'])
  stopped=state['state']=='HOLD' and state['confirmed'] and not state['pending']
  if step=='passenger_stop_active':
   # The normal ARRIVED stop advances the epoch. Restore the local Goal
   # window in physical HOLD without interrupting Passenger arrival handling.
   if stopped and (not request or request['request_id']!=passenger
                   or state['epoch']!=epoch or m.goal_generation!=generation or f['cancel']):
    self.begin_recovery_restore()
   return
  if step not in ('restore','verify_restore','restore_failed') and not f['cancel']:
   if raining or state['epoch']!=epoch or m.goal_generation!=generation or time.monotonic()>=deadline:
    stage,reason=f.get('last_stage',(step,'no stage telemetry'))
    why='rain returned' if raining else ('mission superseded' if state['epoch']!=epoch
         or m.goal_generation!=generation else 'timed out')
    f['cancel']=f'{why} during {stage}: {reason}'
    self.forward_guard('BLOCKED')
    self.recovery_status('BLOCKED',stage=stage,reason=f['cancel'])
  if step=='restore_failed':return
  try:
   future=f['future']
   if future is not None and not future.done():return
   if step in ('read','disable','verify_disabled','restore','verify_restore'):
    parameter=f['parameters'][f['parameter_index']]
    restoring=step in ('restore','verify_restore')
    if future is not None:
     f['future']=None
     result=future.result()
     if step in ('disable','restore'):
      if not result.result.successful:raise RuntimeError(parameter['name']+': '+result.result.reason)
      f['step']='verify_disabled' if step=='disable' else 'verify_restore'
      return
     value=result.values[0]
     is_bool=isinstance(parameter['target'],bool)
     expected_type=ParameterType.PARAMETER_BOOL if is_bool else ParameterType.PARAMETER_DOUBLE
     if value.type!=expected_type:
      raise RuntimeError(parameter['name']+' readback has an unexpected type')
     measured=value.bool_value if is_bool else value.double_value
     if step=='read':
      parameter['previous']=measured
      f['step']='disable'
      return
     if restoring:
      if measured!=parameter['previous']:
       raise RuntimeError(parameter['name']+' restoration readback mismatch')
      key='enable_back' if parameter['name']=='start_planner.enable_back' else parameter['name']
      event=(f['goal_window_leg'].upper()+'_GOAL_WINDOW_RESTORED' if parameter.get('stop_goal_window')
             else 'BACK_SEARCH_RESTORED' if is_bool else 'POST_RESAMPLE_LENGTH_RESTORED')
      self.recovery_status(event, **{key:measured},outcome=f['cancel'] or
                           (f['goal_window_leg'].upper()+'_HOLD' if parameter.get('stop_goal_window') else 'MAIN_ROAD_MERGED'))
      parameter['write_sent']=False
      self.next_recovery_restore()
      return
     if measured!=parameter['target']:
      raise RuntimeError(parameter['name']+' activation readback mismatch')
     key='enable_back' if parameter['name']=='start_planner.enable_back' else parameter['name']
     event=(f['goal_window_leg'].upper()+'_GOAL_WINDOW_APPLIED' if parameter.get('stop_goal_window')
            else 'BACK_SEARCH_DISABLED' if is_bool else 'POST_RESAMPLE_LENGTH_APPLIED')
     self.recovery_status(event,previous=parameter['previous'],**{key:measured})
     if f['cancel'] or not stopped:
      f['cancel']=f['cancel'] or 'confirmed HOLD lost before recovery Goal'
      if stopped:self.begin_recovery_restore()
      return
     if f['parameter_index']+1<len(f['parameters']):
      f['parameter_index']+=1;f['step']='read'
      return
     if passenger:
      f['step']='passenger_ready'
      return
     f['step']='route'
     self.send_recovery_goal(f['record'])
     f['generation']=m.goal_generation
     self.forward_guard('WAITING')
     return
    if f['cancel'] and not restoring:
     if stopped:self.begin_recovery_restore()
     return
    if not (stopped or f.get('merged')):return
    if step=='disable':m.assert_stable_mission_stop()
    client=parameter['put'] if step in ('disable','restore') else parameter['get']
    if not client.service_is_ready():return
    change={'disable':parameter['target'],'restore':parameter.get('previous')}.get(step)
    f['future']=self.parameter_request(parameter,change)
    if step=='disable':parameter['write_sent']=True
    return
   if f['cancel']:
    if state['state'] in ('DRIVING','DRIVE_PENDING') and state['epoch']==epoch and not f.get('stop_requested'):
     from autoware_adapi_v1_msgs.srv import ChangeOperationMode
     m.gui_mode_adapter.stop(ChangeOperationMode.Request(),ChangeOperationMode.Response())
     f['stop_requested']=True
    if (not stopped and passenger and state['epoch']==epoch
        and state['state']=='HOLD' and not state['pending']):
     stopped,_=self.reconfirm_recovery_hold(epoch)
    if stopped:
     self.begin_recovery_restore()
    return
   if passenger and step=='passenger_ready':
    return
   if passenger and step=='passenger_route':
    if not m.passenger_drive_queued:return
    f['uuid']=m.passenger_route_uuid
    f['drive_queued_wall']=m.passenger_drive_queued_wall
    f['step']='merge' if f.get('needs_merge',True) else 'passenger_stop_active'
    return
   if step=='route':
    if m.route_transition_inflight:return
    reply=m.read_json('route-response.json')
    if reply.get('goal_generation')!=generation or reply.get('message')=='route request pending':return
    if not reply.get('success'):raise RuntimeError(str(reply.get('message')))
    route=m.initial_route_observed
    uuid=reply.get('route_uuid')
    if route is None or m.initial_route_observed_at<f['requested_at']:return
    observed_uuid=bytes(route.uuid.uuid).hex()
    if not any(route.uuid.uuid) or observed_uuid==f['previous_uuid']:return
    if uuid and observed_uuid!=uuid:return
    goal=f['record']['pose']['position']
    if math.hypot(route.goal_pose.position.x-goal['x'],
                  route.goal_pose.position.y-goal['y'])>1.:return
    uuid=observed_uuid
    if f.get('uuid') and f['uuid']!=uuid:
     raise RuntimeError('recovery Route changed during HOLD reconfirmation')
    if not f.get('uuid'):
     f['uuid']=uuid
     self.recovery_stage('WAITING_PHYSICAL_HOLD','rechecking STOP after recovery Route application')
    if state['state']!='HOLD' or state['pending']:
     self.recovery_stage('WAITING_PHYSICAL_HOLD','Coordinator is not in settled HOLD')
     return
    if not f.get('hold_reconfirmed') or not stopped:
     confirmed,reason=self.reconfirm_recovery_hold(epoch)
     self.recovery_stage('PHYSICAL_HOLD_RECONFIRMED' if confirmed else 'WAITING_PHYSICAL_HOLD',reason)
     if not confirmed:return
     f['hold_reconfirmed']=True
    self.recovery_stage('REQUESTING_NORMAL_DRIVE','current recovery Route and physical HOLD confirmed')
    from interactive_gui_mode import queue_drive
    self.forward_guard('READY')
    f['drive_queued_wall']=time.time()
    queue_drive(m.log_dir,m.mode_coordinator,expected_epoch=epoch)
    f['step']='merge'
    self.recovery_stage('NORMAL_DRIVE_QUEUED','existing GUI Drive approval pending')
   elif step=='merge':
    status=Path(m.log_dir)/'ui-command.status'
    if (state['state']!='DRIVING' and status.exists()
        and status.stat().st_mtime>=f['drive_queued_wall']):
     result=status.read_text().strip()
     if result.startswith('DONE drive') and 'FAILED' in result:
      raise RuntimeError(result)
    route=m.initial_route_observed
    if route is None or bytes(route.uuid.uuid).hex()!=f['uuid']:
     if not passenger or route is None:
      raise RuntimeError('recovery Route replaced before merge')
     from passenger_door_sequence import dropoff_route_handoff
     observed=bytes(route.uuid.uuid).hex()
     handoff=dropoff_route_handoff(state,generation,f['uuid'],observed,changed_only=True)
     if handoff=='WAITING':return
     if handoff!='ACCEPTED':raise RuntimeError('unapproved dropoff Route before merge')
     f['uuid']=observed
     f.pop('shape',None)
    if state['state']=='DRIVING':
     self.recovery_stage('NORMAL_DRIVE_APPROVED','waiting for actual main-road merge')
    if state['state']=='DRIVING' and 'shape' not in f:
     f['shape']=self.route_geometry(route)
    if state['state']=='DRIVING' and self.merged(f['shape']):
     f['merged']=True
     self.recovery_status('MAIN_ROAD_MERGED',route_uuid=f['uuid'])
     self.begin_recovery_restore(merge_only=True)
  except (ValueError,RuntimeError,OSError,KeyError,IndexError) as error:
   f['cancel']=str(error)
   self.forward_guard('BLOCKED')
   self.recovery_status('BLOCKED',stage=f.get('last_stage',(step,''))[0],reason=str(error))
   if step in ('restore','verify_restore'):
    f.setdefault('restore_errors',[]).append(str(error))
    self.next_recovery_restore()
   elif stopped:
    self.begin_recovery_restore()

 def begin_recovery_restore(self,merge_only=False):
  f=self.forward
  f['restore_remaining']=[i for i,p in enumerate(f['parameters'])
                          if p.get('write_sent') and not (merge_only and p.get('stop_goal_window'))]
  self.next_recovery_restore()

 def next_recovery_restore(self):
  f=self.forward
  if f['restore_remaining']:
   f['parameter_index']=f['restore_remaining'].pop()
   f['step']='restore'
  elif f.get('restore_errors'):
   if f.get('passenger_request'):
    self.manager.passenger_recovery_failure=(f['passenger_request'],'Planner parameter restoration failed')
   f['step']='restore_failed'
   self.recovery_status('PARAMETER_RESTORE_FAILED',reason='; '.join(f['restore_errors']))
  elif not f['cancel'] and any(p.get('write_sent') for p in f['parameters']):
   f['step']='passenger_stop_active'
  else:
   self.finish_forward_recovery(not f['cancel'])

 def finish_forward_recovery(self,success):
  m=self.manager;f=self.forward
  if success and not f.get('passenger_request'):
   (Path(m.log_dir)/'weather-forward-drive.json').unlink(missing_ok=True)
  elif not success:
   if f.get('passenger_request'):
    m.passenger_recovery_failure=(f['passenger_request'],f['cancel'])
   f['active']=False
   self.forward_guard('BLOCKED')
   self.recovery_status('BLOCKED',reason=f['cancel'])
  for parameter in f['parameters']:
   m.destroy_client(parameter['get']);m.destroy_client(parameter['put'])
  self.forward=None;self.recovery=None

 def abort_preset_weather(self, reason):
  from autoware_adapi_v1_msgs.srv import ChangeOperationMode
  from passenger.weather_handoff import cancel_preset, scope
  m=self.manager
  cancel_preset(m.mode_coordinator,scope(m.mode_coordinator.snapshot()).get('id'))
  self.process=None
  self.rain_latched=True
  m.gui_mode_adapter.request_stop(ChangeOperationMode.Request(), reason)
  self.recovery_status('BLOCKED',reason=reason)

 def tick(self,raining):
  m=self.manager
  if self.process is not None and self.process.poll() is None:return True
  from passenger.weather_handoff import scope
  if self.process is not None and self.process.returncode and scope(
      m.mode_coordinator.snapshot()).get('phase') in ('ARMED', 'WEATHER'):
   self.abort_preset_weather('weather executor failed before passenger recovery')
   return True
  self.recover(raining)
  if self.forward is not None and not self.forward.get('passenger_request'):return True
  if not raining:self.rain_latched=False;return True
  if self.rain_latched:return True
  s=m.mode_coordinator.snapshot()
  if s['state']!='DRIVING' or s['pending'] or s.get('drive_inhibit') or s.get('passenger_mission',{}).get('holds'):return True
  if (Path(m.log_dir)/'gui-weather-execution-blocked.json').exists():
   # A real control fault requires repair before another automatic manoeuvre.
   # Still stop the normal mission on rain; never continue to its destination.
   from autoware_adapi_v1_msgs.srv import ChangeOperationMode
   m.change_stop.call_async(ChangeOperationMode.Request())
   self.rain_latched=True
   m.log('gui_weather_control_fault_latched')
   return True
  from coordinator_deployment import verify_permit
  if not verify_permit(m.log_dir,s['epoch']):
   if scope(s).get('phase')=='ARMED':
    self.abort_preset_weather('weather executor permit became invalid')
   return True
  permit=json.loads((Path(m.log_dir)/'mode-coordinator.enabled').read_text())
  if permit.get('scope')!='interactive_gui':
   if scope(s).get('phase')=='ARMED':
    self.abort_preset_weather('weather trigger changed Drive scope')
    return True
   return False
  self.rain_latched=True
  (Path(m.log_dir)/'weather-normal-goal-handoff.json').unlink(missing_ok=True)
  environment=dict(os.environ,PYTHONPATH='/project/src:/project/scripts/run:'+os.environ.get('PYTHONPATH',''))
  from passenger.weather_handoff import may_suspend, scope
  self.arm_manual_passenger_weather(s)
  s=m.mode_coordinator.snapshot()
  event=scope(s)
  passenger=getattr(getattr(m,'passenger_port',None),'request',None)
  if (event.get('phase')=='ARMED' and passenger and m.passenger_onboard
      and m.passenger_leg==event.get('leg','dropoff') and m.passenger_door_sequence is None
      and (not self.forward or self.forward['step']=='passenger_stop_active')
      and may_suspend(s,passenger['request_id'],m.passenger_goal_generation,
                      list(bytes.fromhex(m.passenger_route_uuid or '')))):
   environment['GUI_WEATHER_PRESET_EVENT']=event['id']
  elif event.get('phase')=='ARMED':
   self.abort_preset_weather('onboard passenger scope changed before weather STOP')
   return True
  if m.count_publishers('/project/odd/weather/status')==0:
   self.monitor=subprocess.Popen([sys.executable,'/project/scripts/run/weather_odd_monitor.py'],env=environment,stdout=(Path(m.log_dir)/'gui-weather-monitor.log').open('a'),stderr=subprocess.STDOUT)
  odom=getattr(m,'last_odom_message',None)
  if odom is not None and time.monotonic()-m.last_odom_received_at<=0.75 and odom.header.frame_id=='map':
   pose=odom.pose.pose
   q=pose.orientation
   heading=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
   environment['GUI_WEATHER_TRANSITION_POSE']=json.dumps(
    [pose.position.x,pose.position.y,pose.position.z,heading])
  try:
   self.process=subprocess.Popen([sys.executable,'/project/scripts/run/gui_weather_executor.py'],env=environment,stdout=(Path(m.log_dir)/'gui-weather-executor.log').open('a'),stderr=subprocess.STDOUT)
  except OSError:
   if event.get('phase')!='ARMED':raise
   self.abort_preset_weather('weather executor could not start')
   return True
  m.log('gui_weather_executor_started',pid=self.process.pid,epoch=s['epoch'])
  return True
