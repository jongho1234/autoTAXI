#!/usr/bin/env python3
"""GUI weather mission executor. Autoware owns all motion; STOP fences all sends."""
import copy, hashlib, json, math, os, signal, subprocess, sys, time, uuid
from pathlib import Path
sys.path[:0]=[str(Path(__file__).resolve().parents[2]/'src'),str(Path(__file__).resolve().parent)]
sys.path.insert(0,'/interactive_logs/gui-weather-deps')
import carla, rclpy, yaml
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from autoware_planning_msgs.msg import LaneletRoute, Trajectory, Path as AutowarePath
from autoware_planning_msgs.srv import SetWaypointRoute, SetLaneletRoute
from autoware_adapi_v1_msgs.msg import RouteState, OperationModeState
from autoware_adapi_v1_msgs.srv import ChangeOperationMode, ClearRoute
from autoware_internal_planning_msgs.msg import PathWithLaneId, VelocityLimit, VelocityLimitClearCommand
from autoware_perception_msgs.msg import PredictedObjects
from autoware_control_msgs.msg import Control
from tier4_vehicle_msgs.msg import ActuationCommandStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray
from rosidl_runtime_py.convert import message_to_ordereddict as doc
from rosidl_runtime_py.set_message import set_message_fields
from drive_stop_coordinator import Coordinator
from coordinator_deployment import session_verified, verify_permit, hashes, atomic
from mode_observation import carla_ego_snapshot, PhysicalStopWindow
from pull_over.weather_execution import WeatherTransactions, scene_clear
from pull_over.automatic_selection import pose_tuple
from pull_over.gui_candidate_selection import candidate_probe_disposition
from pull_over.weather_monitor_gate import weather_monitor_gate, recovery_weather_interrupted
from pull_over.directional_shoulder_geometry import direction_policy
from pull_over.native_path_consistency import recovery_forward_candidate_evidence
from pull_over.live_validation import yaw
from pull_over.shoulder_segments import map_inventory
from pull_over.geometry import footprint
from pull_over.drivable_area import drivable_area
from pull_over.weather_speed_profile import (
 WEATHER_APPROACH_MPS,
 WEATHER_BUDGET_AVERAGE_MPS,
 remaining_polyline_distance,shoulder_path_evidence_fresh,
)

ROOT=Path('/interactive_logs')
WEATHER_TARGET_MPS=WEATHER_APPROACH_MPS

def align_weather_snapshot(world, sample, stamps):
 """Wait briefly for CARLA to catch up to the pinned ROS observations."""
 newest = max(stamps.values())
 fixed_delta = world.get_settings().fixed_delta_seconds
 lead = newest - sample['sim_time']
 if fixed_delta is None or not 0.0 < lead <= min(fixed_delta, 0.05) + 1e-6:
  return sample
 deadline = time.monotonic() + 0.25
 while time.monotonic() < deadline:
  newer = carla_ego_snapshot(world, sample['frame'], wait=False)
  if newer is not None:
   sample = newer
   if sample['sim_time'] + 1e-6 >= newest:
    return sample
  time.sleep(0.005)
 return sample

class PlannerTransition(RuntimeError):pass
class RenewedRain(RuntimeError):pass
class WeatherStageTimeout(RuntimeError):pass
class ShoulderPathUnconfirmed(RuntimeError):pass
class Executor:
 def __init__(self):
  self.co=Coordinator(ROOT);self.epoch=self.co.ticket();session_verified(ROOT)
  self.context=json.loads((ROOT/'selected-goal-pose.json').read_text());g=self.context['selected_goal'];self.destination=[g['x'],g['y'],g['yaw_rad']]
  state=self.co.snapshot()
  if state['state']!='DRIVING' or state['pending'] or state.get('drive_inhibit') or not verify_permit(ROOT,self.epoch):raise RuntimeError('GUI driving admission absent')
  self.mission='gui-'+str(self.context['iteration'])+'-'+str(self.context['goal_generation'])+'-'+uuid.uuid4().hex[:8]
  self.passenger_event = os.environ.get('GUI_WEATHER_PRESET_EVENT')
  self.passenger_trip = None
  if self.passenger_event:
   from passenger.weather_handoff import scope
   self.passenger_trip = scope(state)
   if self.passenger_trip.get('id') != self.passenger_event:
    raise RuntimeError('Onboard passenger weather event changed before launch')
   self.destination = list(pose_tuple(self.passenger_trip['goal']))
  self.out=ROOT/self.mission;self.out.mkdir();self.tx=WeatherTransactions(self.co,self.mission,self.destination)
  self.tx.start(self.epoch, preset_event=self.passenger_event);self.tx.suspend(self.epoch)
  rclpy.init();self.n=rclpy.create_node('gui_weather_executor');self.n.set_parameters([rclpy.parameter.Parameter('use_sim_time',value=True)])
  from route_ownership import observe_routes
  observe_routes(self.n,self.co)
  self.obs={};q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
  for key,topic,cls,qq in [('route','/planning/mission_planning/route',LaneletRoute,q),('state','/api/routing/state',RouteState,q),('mode','/api/operation_mode/state',OperationModeState,q),('odom','/localization/kinematic_state',Odometry,qos_profile_sensor_data),('path','/planning/scenario_planning/lane_driving/behavior_planning/path_with_lane_id',PathWithLaneId,qos_profile_sensor_data),('trajectory','/planning/trajectory',Trajectory,qos_profile_sensor_data),('objects','/perception/object_recognition/objects',PredictedObjects,qos_profile_sensor_data),('odd','/project/odd/weather/status',String,10),('start_info','/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/info/start_planner',MarkerArray,qos_profile_sensor_data),('start_candidate','/planning/path_candidate/start_planner',AutowarePath,qos_profile_sensor_data)]:
   self.n.create_subscription(cls,topic,lambda m,k=key:self.obs.update({k:(m,time.monotonic())}),qq)
  self.route=self.n.create_client(SetWaypointRoute,'/planning/set_waypoint_route');self.corridor_route=self.n.create_client(SetLaneletRoute,'/planning/set_lanelet_route');self.stop=self.n.create_client(ChangeOperationMode,'/api/operation_mode/change_to_stop');self.clear=self.n.create_client(ClearRoute,'/api/routing/clear_route')
  self.uncap=self.n.create_publisher(VelocityLimitClearCommand,'/planning/scenario_planning/clear_velocity_limit',q)
  self.n.create_subscription(VelocityLimit,'/planning/scenario_planning/max_velocity',lambda m:self.obs.update(limit=(m,time.monotonic())),qos_profile_sensor_data)
  for key,topic in [('control','/control/command/control_cmd'),('follower','/control/trajectory_follower/control_cmd')]:
   self.n.create_subscription(Control,topic,lambda m,k=key:self.obs.update({k:(m,time.monotonic())}),qos_profile_sensor_data)
  self.n.create_subscription(ActuationCommandStamped,'/control/command/actuation_cmd',
   lambda m:self.obs.update(actuation=(m,time.monotonic())),qos_profile_sensor_data)
  client=carla.Client('localhost',2000);client.set_timeout(2);self.world=client.get_world();self.frame=None;self.physical=None
  self.map='/home/aw/autoware_map/Town03/lanelet2_map.osm';self.selected=None;self.started=time.monotonic();self.last_validation=0
  self.original_native_route=None;self.original_native_map_sha=None;self.stop_strategy=None
  self.rightmost_plan=None
  self.recovery_armed=False;self.pending_recovery_route=None;self.drive_process=None
  self.resuming=False;self.manoeuvre_armed=False
  self.weather_path_cursor=0;self.weather_path_uuid=None
  self.weather_remaining_path_m=None
  self.original_speed_settings=None
  self.original_recovery_policy=None
  self.original_recovery_enable_back=None;self.recovery_back_search_disabled=False
  self.original_parking_distance=None
  self.config_sha=hashlib.sha256(Path('/project/config/odd.yaml').read_bytes()).hexdigest()
  self.started_wall=time.time()
  self.panel_status={'current_state':'NORMAL_DRIVING','weather':'UNKNOWN',
   'route_status':'UNKNOWN','path_status':'UNKNOWN','drive_status':'UNKNOWN',
   'parking_status':'NOT COMPLETED','stop_status':'UNKNOWN','recovery_status':'IDLE',
   'failure_reason':'','candidate_count':0,'candidate_index':0,'search_elapsed_s':0.0}
  self.last_panel_heartbeat=0.0;self.last_panel_transition_wall=time.time()
  self.event('START',destination=self.destination)
 def event(self,kind,**kw):
  record=dict(event=kind,mission_id=self.mission,epoch=self.epoch,wall=time.time(),**kw)
  with (self.out/'events.jsonl').open('a') as f:f.write(json.dumps(record)+'\n')
  atomic(ROOT/'gui-weather-status.json',record)
  states={
   'START':'NORMAL_DRIVING','SHOULDER_SEARCH_STARTED':'SHOULDER_SEARCHING','SHOULDER_SEARCH_SCOPE':'SHOULDER_SEARCHING',
   'SHOULDER_CANDIDATE_SELECTED':'SHOULDER_FOUND','SHOULDER_ROUTE_REQUESTED':'SHOULDER_PATH_VALIDATING',
   'DRIVE_PRECHECK_READY':'WAITING_DRIVE_APPROVAL','PULL_OVER_DRIVE_REQUEST':'MOVING_TO_SHOULDER',
   'SHOULDER_STOP_CONFIRMED':'SHOULDER_PARKED','MINIMUM_RISK_STOP_CONFIRMED':'MINIMUM_RISK_STOP',
   'WEATHER_HOLD':'WEATHER_HOLD','ORIGINAL_ROUTE_REQUESTED':'RECOVERY_VALIDATING',
   'AUTO_RESUME_REQUEST':'WAITING_RECOVERY_DRIVE',
   'DRIVE_ADMISSION_RESULT':'WAITING_RECOVERY_DRIVE','RECOVERY_NO_MOTION':'RECOVERY_NO_MOTION',
   'AUTO_RESUMED':'AUTO_RESUMED','ORIGINAL_DESTINATION_ARRIVED':'ORIGINAL_DESTINATION_ARRIVED',
   'RIGHTMOST_STOP_CONFIRMED':'RIGHTMOST_LANE_STOP',
   'RERAIN_DETECTED':'WEATHER_STOPPING','RERAIN_STOP_CONFIRMED':'WEATHER_STOPPING',
   'BLOCKED':'ERROR'}
  self.panel_status.update(last_event=kind,last_transition_wall=record['wall'])
  if kind in states and not (kind=='BLOCKED' and self.panel_status.get('current_state')=='갓길 진입 검증 실패'):
   self.panel_status['current_state']=states[kind]
  if kind=='BLOCKED' and self.panel_status.get('recovery_status')=='BLOCKED':
   self.panel_status['current_state']='RECOVERY_BLOCKED'
  if kind=='DRIVE_PRECHECK_READY':self.panel_status['current_state']='WAITING_RECOVERY_DRIVE' if kw.get('resume') else 'WAITING_DRIVE_APPROVAL'
  if kind=='DRIVE_ADMISSION_RESULT':self.panel_status['current_state']='WAITING_RECOVERY_DRIVE' if kw.get('resume') else 'MOVING_TO_SHOULDER'
  if getattr(self,'rightmost_plan',None) and kind in ('PULL_OVER_DRIVE_REQUEST','DRIVE_ADMISSION_RESULT') and not kw.get('resume'):
   self.panel_status['current_state']='오른쪽 차선 이동 중'
  if kind=='SHOULDER_SEARCH_SCOPE':
   self.panel_status.update(candidate_count=int(kw.get('total_proposals',0)),candidate_index=0,
    search_elapsed_s=round(record['wall']-getattr(self,'shoulder_search_started_wall',self.started_wall),1))
  elif kind=='SHOULDER_CANDIDATE_SELECTED':
   self.panel_status.update(selected_shoulder=kw.get('candidate'),candidate_index=kw.get('candidate_index',0),
    candidate_count=kw.get('candidate_count',self.panel_status.get('candidate_count',0)),route_status='REQUESTING',path_status='WAITING',failure_reason='')
  elif kind=='SHOULDER_ROUTE_REQUESTED':
   self.panel_status.update(selected_shoulder=self.selected,route_status='ACCEPTED',path_status='VALIDATING')
  elif kind=='DRIVE_PRECHECK_READY':self.panel_status.update(path_status='VALID',drive_status='AWAITING_COORDINATOR')
  elif kind=='PULL_OVER_DRIVE_REQUEST':self.panel_status.update(drive_status='REQUESTED')
  elif kind=='DRIVE_ADMISSION_RESULT':self.panel_status.update(drive_status='APPROVED')
  elif kind=='SHOULDER_STOP_CONFIRMED':self.panel_status.update(parking_status='SHOULDER_PARKED',body_check='PASS',stop_status='CONFIRMED')
  elif kind=='RIGHTMOST_STOP_CONFIRMED':self.panel_status.update(parking_status='RIGHTMOST_LANE_STOP',body_check='PASS',stop_status='CONFIRMED',stop_strategy='RIGHTMOST_LANE_STOP',rightmost_lane_status='LANE_CHANGE_AND_STOP_CONFIRMED' if kw.get('lane_change_executed') else 'ALREADY_RIGHTMOST_CONFIRMED',current_lanelet=kw['current_lanelet'],target_lanelet=kw['target_lanelet'])
  elif kind=='MINIMUM_RISK_STOP_CONFIRMED':self.panel_status.update(parking_status='FAILED',body_check='N/A',stop_status='CONFIRMED',stop_strategy='MINIMUM_RISK_STOP',rightmost_lane_status='NOT_EXECUTED')
  elif kind=='IN_LANE_WEATHER_STOP_CONFIRMED':self.panel_status.update(
   parking_status='NOT COMPLETED',body_check='N/A',stop_status='CONFIRMED',stop_strategy='IN_LANE_WEATHER_HOLD')
  elif kind=='WEATHER_HOLD':self.panel_status.update(stop_status='CONFIRMED',stop_strategy=kw.get('stop_strategy','UNKNOWN'),recovery_status='WAITING_FOR_WEATHER')
  elif kind=='ORIGINAL_ROUTE_REQUESTED':self.panel_status.update(recovery_status='ROUTE_REQUESTED',route_status='ACCEPTED',path_status='VALIDATING',drive_status='WAITING',failure_reason='')
  elif kind=='DRIVE_PRECHECK_REJECTED':
   self.panel_status.update(path_status='REJECTED',drive_status='BLOCKED',failure_reason=kw.get('reason',''))
   if kw.get('resume'):
    self.panel_status.update(current_state='RECOVERY_BLOCKED',recovery_status='BLOCKED')
   else:
    self.panel_status.update(current_state='갓길 진입 검증 실패',recovery_status='IDLE')
  elif kind=='RECOVERY_MOTION_CHECK_STARTED':self.panel_status.update(recovery_status='MOTION_CHECK',drive_status='APPROVED')
  elif kind=='RECOVERY_NO_MOTION':self.panel_status.update(recovery_status='NO_MOTION',failure_reason=kw.get('reason',''))
  elif kind=='AUTO_RESUMED':self.panel_status.update(recovery_status='MOVING',drive_status='APPROVED')
  elif kind=='ORIGINAL_DESTINATION_ARRIVED':self.panel_status.update(recovery_status='ARRIVED',parking_status='ORIGINAL_DESTINATION_ARRIVED',stop_status='CONFIRMED')
  elif kind=='CANDIDATE_REJECTED':self.panel_status.update(path_status='REJECTED',failure_reason=kw.get('reason',''))
  elif kind=='SHOULDER_SEARCH_EXHAUSTED':self.panel_status.update(current_state='MINIMUM_RISK_STOP',parking_status='FAILED')
  elif kind=='BLOCKED':self.panel_status.update(failure_reason=kw.get('reason',''))
  if kind in ('SHOULDER_SEARCH_STARTED','SHOULDER_SEARCH_SCOPE','SHOULDER_CANDIDATE_SELECTED'):
   self.panel_status['search_elapsed_s']=round(record['wall']-getattr(self,'shoulder_search_started_wall',record['wall']),1)
  self._write_panel_status(record['wall'])
 def _write_panel_status(self,wall=None):
  now=time.time() if wall is None else wall
  coordinator=self.co.snapshot()
  status=dict(self.panel_status,mission_id=self.mission,epoch=self.epoch,wall=now,
   last_transition_wall=self.panel_status.get('last_transition_wall',now),
   coordinator_state=coordinator.get('state','UNKNOWN'),coordinator_epoch=coordinator.get('epoch'),
   coordinator_confirmed=coordinator.get('confirmed',False),
   user_or_unspecified_stop=(coordinator.get('last_stop_source') or {}).get('source') in ('user','user_or_unspecified'),
   stop_strategy=self.panel_status.get('stop_strategy',coordinator.get('weather_mission',{}).get('stop_strategy','UNKNOWN')))
  atomic(ROOT/'pull-over-status.json',status)
  self.last_panel_heartbeat=time.monotonic()
 def geometry_rejection(self,reason,resume,**kw):
  """Audit the first geometry rejection for each native Route and reason.

  Purely diagnostic: all existing geometry/Planner safety gates remain intact.
  """
  key=(tuple(getattr(self,'expected_uuid',())),reason)
  if not hasattr(self,'geometry_audits'):self.geometry_audits=set()
  if key in self.geometry_audits:return
  self.geometry_audits.add(key)
  try:
   self.event('PLANNER_GEOMETRY_REJECTED',reason=reason,
              route_uuid=list(key[0]),stage='recovery' if resume else 'shoulder',
              candidate=None if resume else self.selected,**kw)
  except Exception:
   pass  # Diagnostic logging must never change STOP/DRIVE admission.
 @staticmethod
 def outside_area(body,area):
  try:return round(body.difference(area).area,5)
  except Exception:return None
 def speed_profile(self,restore=False):
  """Apply the existing low-acceleration weather tuning without overriding max_vel."""
  from rcl_interfaces.srv import GetParameters,SetParametersAtomically
  from rclpy.parameter import Parameter
  node='/planning/scenario_planning/velocity_smoother'
  get=self.n.create_client(GetParameters,node+'/get_parameters');put=self.n.create_client(SetParametersAtomically,node+'/set_parameters_atomically')
  def wait(f):
   end=time.monotonic()+5
   while not f.done() and time.monotonic()<end:rclpy.spin_once(self.n,timeout_sec=.02)
   if not f.done():
    self.speed_profile_uncertain=True
    self.co.inhibit_drive('weather speed parameter outcome unknown',self.mission)
    raise RuntimeError('weather speed parameter response unknown')
   return f.result()
  try:
   if not get.wait_for_service(timeout_sec=2) or not put.wait_for_service(timeout_sec=2):raise RuntimeError('native speed parameter service unavailable')
   req=GetParameters.Request();req.names=['engage_acceleration','normal.max_acc','normal.max_jerk','engage_velocity']
   current={name:value.double_value for name,value in zip(req.names,wait(get.call_async(req)).values)}
   if self.original_speed_settings is None:self.original_speed_settings=current
   values=self.original_speed_settings if restore else dict(zip(req.names,[.5,.5,.5,.25]))
   with self.co.locked() as state:
    if state['state']!='HOLD' or not state['confirmed'] or state['pending']:raise RuntimeError('speed profile requires confirmed HOLD')
    if not restore:self.tx.check(state,self.epoch)
    atomic(self.out/'speed-profile.json',dict(original=self.original_speed_settings,requested=values,state='PENDING'))
    request=SetParametersAtomically.Request();request.parameters=[Parameter(name,value=float(v)).to_parameter_msg() for name,v in values.items()]
    future=put.call_async(request)
   result=wait(future)
   if not result.result.successful:raise RuntimeError(result.result.reason)
   measured={name:v.double_value for name,v in zip(req.names,wait(get.call_async(req)).values)}
   if any(abs(measured[name]-v)>1e-9 for name,v in values.items()):raise RuntimeError('native speed parameter readback mismatch')
   atomic(self.out/'speed-profile.json',dict(original=self.original_speed_settings,requested=values,readback=measured,state='RESTORED' if restore else 'APPLIED'))
   self.event('SPEED_PROFILE_RESTORED' if restore else 'WEATHER_SPEED_PROFILE',settings=measured)
  finally:self.n.destroy_client(get);self.n.destroy_client(put)
 def recovery_profile(self,restore=False):
  """Scope a forward-only Start Planner search to weather recovery.

  A planner score is not execution approval. Disable backward start search
  only while this weather-owned recovery is active, and still reject any
  reverse velocity in the emitted candidate or active Route path. The normal
  policy and enable_back value are restored in physical HOLD.
  """
  self.hold_planner_profile(restore=restore)
 def parking_decision_profile(self,restore=False):
  """Decide within the native request horizon while the safety STOP is held.

  Native 0.52 otherwise publishes only an approach stop Path until the Ego is
  within decide_path_distance (10m) of the parking start. The GUI requires the
  full adopted manoeuvre before Drive. Expand only that decision horizon to
  the smaller native request/path cap; retain stable-safe time, stopline,
  collision, lane departure and all external full-body admission checks.
  """
  self.hold_planner_profile(restore=restore,parking=True)
 def hold_planner_profile(self,restore=False,parking=False):
  from rcl_interfaces.srv import GetParameters,SetParametersAtomically
  from rclpy.parameter import Parameter
  node='/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner'
  names=(['goal_planner.pull_over.decide_path_distance'] if parking else
         ['start_planner.search_policy','start_planner.enable_back'])
  attr='original_parking_distance' if parking else 'original_recovery_policy'
  label='parking-decision' if parking else 'recovery'
  event_prefix='PARKING_DECISION_PROFILE' if parking else 'RECOVERY_PROFILE'
  def value(msg,index=0):
   if parking:return msg.double_value
   return msg.string_value if index==0 else msg.bool_value
  get=self.n.create_client(GetParameters,node+'/get_parameters');put=self.n.create_client(SetParametersAtomically,node+'/set_parameters_atomically')
  def wait(f):
   end=time.monotonic()+5
   while not f.done() and time.monotonic()<end:rclpy.spin_once(self.n,timeout_sec=.02)
   if not f.done():
    setattr(self,attr+'_uncertain',True)
    self.co.inhibit_drive(label+' planner parameter outcome unknown',self.mission)
    raise RuntimeError(label+' planner parameter response unknown')
   return f.result()
  try:
   if not get.wait_for_service(timeout_sec=2) or not put.wait_for_service(timeout_sec=2):raise RuntimeError('native recovery parameter service unavailable')
   req=GetParameters.Request();req.names=names
   if parking:req.names.append('goal_planner.pull_over.minimum_request_length')
   values=wait(get.call_async(req)).values
   current=value(values[0]);current_back=None if parking else value(values[1],1)
   if parking:
    request_length=values[1].double_value
    if not all(math.isfinite(v) and v>0 for v in (current,request_length,self.active_route_cap)):raise RuntimeError('invalid native parking decision horizon')
    desired=max(current,min(request_length,self.active_route_cap))
   else:
    if current not in ('planner_priority','distance_priority'):raise RuntimeError('unknown native recovery search policy')
    if not isinstance(current_back,bool):raise RuntimeError('invalid native backward-search parameter')
    desired='distance_priority'
   if getattr(self,attr,None) is None:setattr(self,attr,current)
   original=getattr(self,attr);target=original if restore else desired
   if not parking:
    if getattr(self,'original_recovery_enable_back',None) is None:
     self.original_recovery_enable_back=current_back
    target_back=self.original_recovery_enable_back if restore else False
   with self.co.locked() as state:
    if state['state']!='HOLD' or not state['confirmed'] or state['pending']:raise RuntimeError('recovery profile requires confirmed HOLD')
    if not restore:self.tx.check(state,self.epoch)
    atomic(self.out/(label+'-profile.json'),dict(original=original,requested=target,state='PENDING'))
    request=SetParametersAtomically.Request()
    request.parameters=([Parameter(names[0],value=target).to_parameter_msg()] if parking else
      [Parameter(names[0],value=target).to_parameter_msg(),
       Parameter(names[1],value=target_back).to_parameter_msg()])
    future=put.call_async(request)
   result=wait(future)
   if not result.result.successful:raise RuntimeError(result.result.reason)
   measured_values=wait(get.call_async(req)).values
   measured=value(measured_values[0]);measured_back=None if parking else value(measured_values[1],1)
   if measured!=target or (not parking and measured_back!=target_back):raise RuntimeError('native recovery planner profile readback mismatch')
   record=dict(original=original,requested=target,readback=measured,state='RESTORED' if restore else 'APPLIED')
   if not parking:record.update(original_enable_back=self.original_recovery_enable_back,
      requested_enable_back=target_back,readback_enable_back=measured_back)
   atomic(self.out/(label+'-profile.json'),record)
   if not parking:self.recovery_back_search_disabled=not restore
   self.event(event_prefix+('_RESTORED' if restore else '_APPLIED'),parameters=names,
      value=measured,enable_back=measured_back)
  finally:self.n.destroy_client(get);self.n.destroy_client(put)
 def shoulder_goal_arrived(self):
  route=self.obs.get('route')
  state=self.obs.get('state')
  return bool(route and state and state[1]>=route[1]
              and list(route[0].uuid.uuid)==self.expected_uuid
              and state[0].state==RouteState.ARRIVED)

 def pump(self):
  for _ in range(96):rclpy.spin_once(self.n,timeout_sec=0.)
  s=self.co.snapshot()
  if json.loads((ROOT/'selected-goal-pose.json').read_text())!=self.context:
   raise RuntimeError('new mission superseded weather executor')
  if s['epoch']!=self.epoch and getattr(self,'awaiting_shoulder_arrival_stop',False):
   source=s.get('last_stop_source',{})
   if (s['epoch']!=self.epoch+1 or source.get('epoch')!=s['epoch']
       or source.get('source')!='route_arrival' or s['state'] not in ('STOPPING','HOLD')
       or s.get('weather_mission',{}).get('mission_id')!=self.mission):
    raise RuntimeError('user STOP/new mission superseded weather executor')
   if not self.shoulder_goal_arrived():
    # The manager may see ARRIVED and issue STOP before this subscriber sees
    # the matching RouteState. Never adopt the epoch without that evidence.
    now=time.monotonic()
    started=getattr(self,'arrival_stop_seen_at',None)
    if started is None:self.arrival_stop_seen_at=now
    elif now-started>=2.:raise RuntimeError('arrival STOP without matching shoulder Route arrival')
    self.observations_fresh=False
    return s
   self.epoch=self.tx.arrival_stop_epoch(self.epoch,True)
   self.adopted_shoulder_stop_epoch=self.epoch
   self.event('SHOULDER_ARRIVAL_STOP_ADOPTED',route_uuid=self.expected_uuid)
   s=self.co.snapshot()
  elif s['epoch']!=self.epoch:
   odom=self.obs.get('odom',(None,))[0]
   at_goal=False
   if odom is not None and abs(odom.twist.twist.linear.x)<.1:
    if self.resuming:at_goal=math.dist((odom.pose.pose.position.x,odom.pose.pose.position.y),self.destination[:2])<1
    elif self.rightmost_plan:
     p=odom.pose.pose
     at_goal=(math.dist((p.position.x,p.position.y),self.rightmost_plan['goal_pose'][:2])<1 and
              self.rightmost_detector.arrived(self.actual_rear_pose(),self.rightmost_plan['target_lanelet']))
    elif self.selected and hasattr(self,'validation'):
     at_goal=self.shoulder_goal_arrived()
   if at_goal:
    self.epoch=self.tx.arrival_stop_epoch(self.epoch, 'route' in self.obs and [int(v)for v in self.obs['route'][0].uuid.uuid]==self.expected_uuid)
    s=self.co.snapshot()
  if s['epoch']!=self.epoch:raise RuntimeError('user STOP/new mission superseded weather executor')
  if self.passenger_event:
   from passenger.weather_handoff import weather_bound
   if not weather_bound(s, self.mission):raise RuntimeError('Onboard passenger weather event revoked')
  if s.get('drive_inhibit') or s.get('passenger_mission',{}).get('holds') or s.get('passenger_route_pending'):raise RuntimeError('safety/passenger HOLD')
  sample=carla_ego_snapshot(self.world,self.frame)
  if sample is None:raise RuntimeError('CARLA pause or observation unavailable')
  self.frame=sample['frame'];self.physical=sample
  # Snapshot reception can precede the bridge's ROS callbacks for that frame.
  # Drain again before comparing headers with the newly received simulator time.
  for _ in range(96):rclpy.spin_once(self.n,timeout_sec=0.)
  self.observations_fresh=True
  if 'odd' not in self.obs or time.monotonic()-self.obs['odd'][1]>1:raise RuntimeError('weather monitor stale')
  odd=json.loads(self.obs['odd'][0].data)
  weather_gate=weather_monitor_gate(odd,self.config_sha,s['state'])
  if weather_gate=='WAIT_STOPPED':
   # The monitor publishes UNKNOWN before its first CARLA sample.  A weather-
   # owned STOP has already been requested: wait for a valid observation, but
   # do not confirm a stage, send a Route, or authorize DRIVE in the meantime.
   self.observations_fresh=False
   return s
  if weather_gate!='ACCEPT':raise RuntimeError('weather monitor context invalid')
  if recovery_weather_interrupted(odd,float(self.world.get_weather().precipitation),self.recovery_armed):
   raise RenewedRain('weather violation during original-destination recovery')
  stamps={}
  for key in ('odom','objects'):
   if key not in self.obs or time.monotonic()-self.obs[key][1]>1:raise RuntimeError(key+' stale')
   stamp=self.obs[key][0].header.stamp
   stamps[key]=stamp.sec+stamp.nanosec*1e-9
  newest_age=sample['sim_time']-max(stamps.values())
  if newest_age < 0.0:
   sample=align_weather_snapshot(self.world,sample,stamps)
   self.frame=sample['frame'];self.physical=sample
   # A new user STOP or mission must be handled by the ordinary epoch checks.
   current=self.co.snapshot()
   if current['epoch']!=s['epoch'] or current['state']!=s['state']:
    self.observations_fresh=False
    return current
  for key,stamp in stamps.items():
   if time.monotonic()-self.obs[key][1]>1:raise RuntimeError(key+' stale')
   age=sample['sim_time']-stamp
   # A one-frame lead is usable only after the matching frame arrives.
   if not (-1e-6<=age<.5 if newest_age<0.0 else 0.0<=age<.5):
    if s['state'] in ('HOLD','STOPPING'):
     self.observations_fresh=False
     return s  # No stop confirmation, Route send or resume on this sample.
    raise RuntimeError(key+' timestamp invalid: sim_age='+str(age))
  self.update_weather_remaining_path(s)
  if s['state']=='DRIVING' and time.monotonic()-self.last_validation>.5:
   self.last_validation=time.monotonic()
   if self.rightmost_plan:self.validation=self.validate_rightmost()
   if self.selected and not self.resuming and not self.rightmost_plan:
    if 'route' not in self.obs or list(self.obs['route'][0].uuid.uuid)!=self.expected_uuid:
     raise RuntimeError('shoulder Route changed while driving')
   if self.resuming:
    route=self.obs['route'][0]
    if [int(v)for v in route.uuid.uuid]!=self.expected_uuid or math.dist((route.goal_pose.position.x,route.goal_pose.position.y),self.destination[:2])>1e-6:raise RuntimeError('original destination Route changed during resume')
   if self.resuming and ('path' not in self.obs or len(self.obs['path'][0].points)<2):
    self.event('RESUME_PATH_TRANSITION')
    raise PlannerTransition('native resume Path temporarily unavailable')
   if (self.resuming or self.rightmost_plan) and not self.scene():raise RuntimeError('current predicted-object corridor blocked')
  row=dict(sim=sample['sim_time'],frame=sample['frame'],speed=sample['speed'],x=sample['position'].x,y=-sample['position'].y,odom_speed=self.obs['odom'][0].twist.twist.linear.x,
           plan_max=max((p.longitudinal_velocity_mps for p in self.obs['trajectory'][0].points),default=0) if 'trajectory' in self.obs else None,
           selected_limit=self.obs['limit'][0].max_velocity if 'limit' in self.obs else None,
           weather_remaining_path_m=self.weather_remaining_path_m)
  for key in ('control','follower'):
   if key in self.obs:row[key+'_speed']=self.obs[key][0].longitudinal.velocity;row[key+'_stamp']=self.obs[key][0].stamp.sec+self.obs[key][0].stamp.nanosec*1e-9
  with (self.out/'trajectory.jsonl').open('a') as f:f.write(json.dumps(row)+'\n')
  if time.monotonic()-self.last_panel_heartbeat>=1.0:
   self.panel_status['weather']=odd.get('state','UNKNOWN')
   self.panel_status['vehicle_speed_mps']=sample['speed']
   self.panel_status['search_elapsed_s']=round(time.time()-self.started_wall,1)
   self._write_panel_status()
  return s
 def update_weather_remaining_path(self,state):
  """Record remaining distance on the current Native path."""
  remaining=None
  if (self.manoeuvre_armed and not self.resuming and (self.selected or self.rightmost_plan) and
      getattr(self,'validation',None) and state.get('state')=='DRIVING'):
   try:
    route,route_at=self.obs['route'];path,path_at=self.obs['path'];odom,odom_at=self.obs['odom']
    path_stamp=path.header.stamp.sec+path.header.stamp.nanosec*1e-9
    if not shoulder_path_evidence_fresh(
        [int(v) for v in route.uuid.uuid],self.expected_uuid,
        time.monotonic()-path_at,time.monotonic()-odom_at,
        self.route_sim,path_stamp,self.physical['sim_time']):
     raise ValueError('stale shoulder path')
    if self.weather_path_uuid!=tuple(self.expected_uuid):
     self.weather_path_uuid=tuple(self.expected_uuid);self.weather_path_cursor=0
    points=[(p.point.pose.position.x,p.point.pose.position.y) for p in path.points]
    pose=odom.pose.pose
    self.weather_path_cursor,remaining=remaining_polyline_distance(
     points,(pose.position.x,pose.position.y),self.weather_path_cursor)
   except (KeyError,ValueError,IndexError):
    remaining=None
  self.weather_remaining_path_m=remaining
 def actual_rear_pose(self):
  egos=[e for e in self.world.get_actors().filter('vehicle.*')if e.attributes.get('role_name')=='ego_vehicle']
  if len(egos)!=1:raise RuntimeError('actual Ego identity unavailable')
  transform=egos[0].get_transform();rear=transform.transform(carla.Location(x=-1.14294))
  return [rear.x,-rear.y,-math.radians(transform.rotation.yaw)]
 def wait(self,predicate,seconds):
  until=time.monotonic()+seconds
  while time.monotonic()<until:
   self.pump()
   if self.observations_fresh and predicate():return
  raise WeatherStageTimeout('weather stage timed out')
 def wait_for_shoulder_arrival_stop(self,budget):
  self.awaiting_shoulder_arrival_stop=True
  self.arrival_stop_seen_at=None
  self.adopted_shoulder_stop_epoch=None
  try:
   window=PhysicalStopWindow(speed_limit=.01)
   commanded_stop=PhysicalStopWindow(speed_limit=.01)
   braked_stall=PhysicalStopWindow(seconds=5.,speed_limit=.01)
   moved=False

   def arrived_or_stopped():
    nonlocal moved
    if self.adopted_shoulder_stop_epoch==self.epoch:
     return True
    moved=moved or self.physical['speed']>.1
    route=self.obs.get('route')
    fresh_stop=True
    for key in ('follower','control'):
     command,received=self.obs.get(key,(None,0.))
     if command is None or time.monotonic()-received>=1.:
      fresh_stop=False
      break
     stamp=command.stamp.sec+command.stamp.nanosec*1e-9
     if not -.05<=self.physical['sim_time']-stamp<.5 or abs(command.longitudinal.velocity)>=.01:
      fresh_stop=False
      break
    on_route=bool(moved and route and list(route[0].uuid.uuid)==self.expected_uuid
                  and abs(self.obs['odom'][0].twist.twist.linear.x)<.01)
    stopped=commanded_stop.update(self.physical,on_route and fresh_stop,time.monotonic())
    actuation,received=self.obs.get('actuation',(None,0.))
    braking=False
    if actuation is not None and time.monotonic()-received<1.:
     stamp=actuation.header.stamp.sec+actuation.header.stamp.nanosec*1e-9
     braking=(-.05<=self.physical['sim_time']-stamp<.5 and actuation.actuation.brake_cmd>0.
              and actuation.actuation.accel_cmd<=0.)
    stalled=braked_stall.update(self.physical,on_route and braking,time.monotonic())
    if stalled and not stopped:
     self.event('SHOULDER_BRAKED_STALL',remaining_path_m=self.weather_remaining_path_m)
    return stopped or stalled

   self.wait(arrived_or_stopped,budget)
   if self.adopted_shoulder_stop_epoch!=self.epoch:
    self.awaiting_shoulder_arrival_stop=False
    self.own_stop()
    return False

   def settled():
    state=self.co.snapshot()
    mode=self.obs.get('mode',(None,))[0]
    return (state['epoch']==self.epoch and not state['pending']
            and state.get('last_stop_ok') and state.get('final_stop')
            and self.shoulder_goal_arrived() and mode is not None
            and mode.mode==OperationModeState.STOP and not mode.is_in_transition
            and window.update(self.physical,abs(self.obs['odom'][0].twist.twist.linear.x)<.01,
                              time.monotonic()))

   self.wait(settled,12)
   if not self.co.confirm_hold(True,expected_epoch=self.epoch):
    raise RuntimeError('shoulder arrival HOLD not confirmed')
   (ROOT/'mode-coordinator.enabled').unlink(missing_ok=True)
   return True
  finally:self.awaiting_shoulder_arrival_stop=False

 def own_stop(self,settle_retry=0):
  if not self.stop.wait_for_service(timeout_sec=2):raise RuntimeError('STOP service unavailable')
  for attempt in range(2):
   try:
    ident,f=self.co.submit('stop',lambda:self.stop.call_async(ChangeOperationMode.Request()),ticket=self.epoch,source='weather_workflow')
    self.epoch+=1
    break
   except RuntimeError:
    if attempt:raise
    # Consume a proven arrival STOP first. pump rejects user/unknown STOP;
    # no late automatic submission may overwrite their command generation.
    self.pump()
  f.add_done_callback(lambda done:self.co.complete(ident,done.result().status.success))
  self.wait(lambda:f.done(),5)
  if not f.result().status.success:raise RuntimeError('STOP rejected')
  window=PhysicalStopWindow(speed_limit=.01)
  self.wait(lambda:window.update(self.physical,self.obs.get('mode',(None,))[0] is not None and self.obs['mode'][0].mode==1 and abs(self.obs['odom'][0].twist.twist.linear.x)<.01,time.monotonic()),12)
  if not self.co.confirm_hold(True):
   state=self.co.snapshot()
   if settle_retry<1 and not state['pending'] and state['epoch']==self.epoch and state['state']=='STOPPING':
    return self.own_stop(settle_retry+1)
   raise RuntimeError('HOLD not confirmed')
  if self.passenger_event:
   self.tx.bind_confirmed_passenger_stop(self.epoch)
  (ROOT/'mode-coordinator.enabled').unlink(missing_ok=True)
 def set_route(self,goal,resume=False):
  restore_corridor=bool(resume and self.stop_strategy=='MINIMUM_RISK_STOP' and self.original_native_route)
  route_client=self.corridor_route if restore_corridor else self.route
  if not route_client.wait_for_service(timeout_sec=2):raise RuntimeError('route service unavailable for selected recovery strategy')
  req=SetLaneletRoute.Request() if restore_corridor else SetWaypointRoute.Request();req.header.frame_id='map';req.header.stamp=self.n.get_clock().now().to_msg();req.uuid.uuid=list(uuid.uuid4().bytes);set_message_fields(req.goal_pose,goal);req.allow_modification=not resume and not getattr(self,'rightmost_plan',None)
  if resume:
   # Clearing an ARRIVED route can also clear its native Path. This is only
   # permission to request a replacement Route in confirmed HOLD, not to Drive.
   # Check fresh objects in the current stationary departure corridor here;
   # drive() separately requires the NEW UUID, full Path and native boundaries.
   self.wait(lambda:True,3)
   p=self.obs['odom'][0].pose.pose;t=yaw(p)
   corridor=[(p.position.x,p.position.y),(p.position.x+5*math.cos(t),p.position.y+5*math.sin(t))]
   clear,_=scene_clear(doc(self.obs['objects'][0]),corridor)
   kwargs=dict(weather_clear=self.clear_weather(),simulation_advancing=True,observations_fresh=self.observations_fresh,route_valid=bool(self.context.get('valid')),obstacles_clear=clear)
   self.event('RECOVERY_ROUTE_GATES',conditions=kwargs,stop_source=self.co.snapshot().get('last_stop_source'))
   self.tx.authorize_gui_recovery(self.epoch,**kwargs)
   self.recovery_profile()
   if restore_corridor:
    from dynamic_routing.lanelet_graph import LaneletGraph
    from pull_over.recovery_corridor import original_corridor_for_stationary_recovery
    if hashlib.sha256(Path(self.map).read_bytes()).hexdigest()!=self.original_native_map_sha:
     raise RuntimeError('original corridor map changed since accepted Route capture')
    evidence=original_corridor_for_stationary_recovery(self.original_native_route,self.destination,
        self.actual_rear_pose(),self.stop_strategy,LaneletGraph(self.map).lanelets)
    set_message_fields(req,{'segments':copy.deepcopy(evidence['segments'])})
    self.event('ORIGINAL_CORRIDOR_RESTORE_REQUEST',source_route_uuid=evidence['source_route_uuid'],
        preferred_lanelets=[s['preferred_primitive']['id'] for s in evidence['segments']],
        scope=evidence['scope'],native_path_regeneration_required=True)
   token,f=self.tx.gui_recovery_route(lambda:route_client.call_async(req),self.epoch,request=req,**kwargs)
  else:
   self.route_requested_at=time.monotonic()
   self.route_sim=self.physical['sim_time']
   token,f=self.tx.route(lambda:self.route.call_async(req),self.epoch,[*pose_tuple(goal)],False,request=req)
  if resume:self.pending_recovery_route=(token,self.epoch,f)
  service_started=time.monotonic()
  try:self.wait(lambda:f.done(),8)
  except RuntimeError as error:
   # A missing response is not proof that this shoulder is unreachable.
   # Keep the transaction journal and physical HOLD; do not try another Goal.
   raise RuntimeError('native Route response unconfirmed; HOLD retained: '+str(error)) from error
  if not self.tx.route_done(token,self.epoch,f.result().status.success):raise RuntimeError('native Route rejected: '+f.result().status.message)
  if resume:self.pending_recovery_route=None
  self.expected_uuid=[int(v) for v in req.uuid.uuid]
  if resume:self.route_sim=self.physical['sim_time']
  self.expected_goal=pose_tuple(goal)
  self.event('ORIGINAL_ROUTE_REQUESTED' if resume else 'SHOULDER_ROUTE_REQUESTED',
             goal=goal,route_uuid=self.expected_uuid,allow_modification=req.allow_modification,
             route_service_elapsed_s=round(time.monotonic()-service_started,3))
 def scene(self):
  if 'path' not in self.obs:return False
  path=self.obs['path'][0]
  clear,details=scene_clear(doc(self.obs['objects'][0]),[(p.point.pose.position.x,p.point.pose.position.y)for p in path.points])
  if not clear:
   from pull_over.scene_geometry import swept_scene_clear
   poses=[(p.point.pose.position.x,p.point.pose.position.y,yaw(p.point.pose))for p in path.points]
   current=pose_tuple(doc(self.obs['odom'][0].pose.pose))
   clear,precise=swept_scene_clear(doc(self.obs['objects'][0]),poses,current,[d['object_radius_m']for d in details])
   atomic(self.out/'scene-clearance-audit.json',dict(objects=doc(self.obs['objects'][0]),path=doc(path),bounding_disk=details,padded_body=precise,clear=clear))
  return clear
 def validate_shoulder_drive(self):
  if any(key not in self.obs for key in ('route','state','mode','path','trajectory')):
   raise ValueError('waiting for current Route and planning')
  route,received=self.obs['route']
  if (list(route.uuid.uuid)!=self.expected_uuid or received<self.route_requested_at
      or self.obs['state'][0].state!=RouteState.SET):
   raise ValueError('waiting for requested route UUID and SET state')
  for key in ('path','trajectory'):
   msg,at=self.obs[key];stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
   route_stamp=route.header.stamp.sec+route.header.stamp.nanosec*1e-9
   if (msg.header.frame_id!='map' or at<received or time.monotonic()-at>1
       or stamp<max(self.route_sim,route_stamp) or not 0<=self.physical['sim_time']-stamp<.5):
    raise ValueError('waiting for fresh planning for the requested Route')
  path=self.obs['path'][0]
  route_ids={int(p.id) for segment in route.segments
             for p in [segment.preferred_primitive,*segment.primitives]}
  if not any(int(lid) in route_ids for point in path.points for lid in point.lane_ids):
   raise ValueError('waiting for planning on the requested Route')
  points=self.obs['trajectory'][0].points
  if len(points)<2 or any(not all(math.isfinite(v) for v in (
     p.pose.position.x,p.pose.position.y,p.longitudinal_velocity_mps)) for p in points):
   raise ValueError('waiting for a driveable trajectory')
  ego=self.actual_rear_pose()
  nearest=min(range(len(points)),key=lambda i:math.dist(
   ego[:2],(points[i].pose.position.x,points[i].pose.position.y)))
  closest=points[nearest].pose.position
  if math.dist(ego[:2],(closest.x,closest.y))>2.:
   raise ValueError('waiting for trajectory at the Ego pose')
  if not any(abs(p.longitudinal_velocity_mps)>.01 for p in points[nearest:]):
   raise ValueError('waiting for a moving trajectory')
  if not self.obs['mode'][0].is_autonomous_mode_available:
   raise ValueError('waiting for normal Autoware autonomous availability')
  return dict(trajectory_points=len(points),route_uuid=self.expected_uuid)

 def validate(self,resume,admission=False):
  if not resume:
   if self.rightmost_plan:return self.validate_rightmost(admission)
   return self.validate_shoulder_drive()
  validation_started=time.perf_counter();timings={}
  if any(k not in self.obs for k in ('route','path','trajectory')):raise ValueError('planning inputs absent')
  route=self.obs['route'][0];path=self.obs['path'][0]
  if [int(v)for v in route.uuid.uuid]!=self.expected_uuid:raise ValueError('waiting for requested route UUID')
  for key in ('path','trajectory'):
   msg,at=self.obs[key];stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
   if time.monotonic()-at>1 or stamp<self.route_sim or not 0<=self.physical['sim_time']-stamp<.5:raise ValueError('waiting for fresh route-matched planning')
  if resume:
   path_ids=sorted({int(lane_id) for point in path.points for lane_id in point.lane_ids})
   route_start_ids=sorted({int(primitive.id) for primitive in route.segments[0].primitives}) if route.segments else []
   start_info=self.obs.get('start_info',(None,))[0]
   candidate_pair=self.obs.get('start_candidate')
   start_candidate=candidate_pair[0] if candidate_pair else None
   candidate_received=candidate_pair[1] if candidate_pair else None
   candidate_points=getattr(start_candidate,'points',()) if start_candidate is not None else ()
   candidate_poses=[getattr(point,'pose',None) for point in candidate_points]
   candidate_poses=[pose for pose in candidate_poses if pose is not None]
   candidate_speeds=[float(point.longitudinal_velocity_mps) for point in candidate_points
                     if hasattr(point,'longitudinal_velocity_mps')]
   candidate_brief=None if start_candidate is None else dict(
    frame=start_candidate.header.frame_id,stamp_sec=start_candidate.header.stamp.sec,
    stamp_nanosec=start_candidate.header.stamp.nanosec,points=len(candidate_points),
    first_xy=([candidate_poses[0].position.x,candidate_poses[0].position.y] if candidate_poses else None),
    last_xy=([candidate_poses[-1].position.x,candidate_poses[-1].position.y] if candidate_poses else None),
    negative_velocity_points=sum(v<-.01 for v in candidate_speeds),
    velocity_min_mps=min(candidate_speeds) if candidate_speeds else None,
    velocity_max_mps=max(candidate_speeds) if candidate_speeds else None)
   route_path_binding='PathWithLaneId has no Route UUID; require current Route lane, fresh candidate and matching recovery goal'
   recovery_evidence=None
   try:
    if not getattr(self,'recovery_back_search_disabled',False):
     raise ValueError('weather recovery backward Start Planner search is not confirmed disabled')
    if path.header.frame_id!='map':raise ValueError('recovery PathWithLaneId frame is not map')
    if start_candidate is None or candidate_received is None:
     raise ValueError('fresh recovery Start Planner candidate unavailable')
    candidate_stamp=start_candidate.header.stamp.sec+start_candidate.header.stamp.nanosec*1e-9
    candidate_age=self.physical['sim_time']-candidate_stamp
    if (start_candidate.header.frame_id!='map' or time.monotonic()-candidate_received>1 or
        candidate_stamp<self.route_sim or not 0<=candidate_age<.5):
     raise ValueError('recovery Start Planner candidate is stale or not current Route planning')
    recovery_evidence=recovery_forward_candidate_evidence(
     path,start_candidate,route,pose_tuple(doc(self.obs['odom'][0].pose.pose)),
     pose_tuple(doc(route.goal_pose)),allow_path_prefix=self.passenger_event is not None,
     candidate_is_pullout_only=self.passenger_event is not None)
   except ValueError as error:
    self.geometry_rejection(str(error),True,path_frame=path.header.frame_id,
     path_lane_ids=path_ids,route_start_lane_ids=route_start_ids,path_points=len(path.points),
     path_negative_velocity_points=sum(p.point.longitudinal_velocity_mps<-.01 for p in path.points),
     start_planner_info=([m.text for m in start_info.markers if m.text] if start_info else None),
     start_planner_candidate=candidate_brief,recovery_candidate_evidence=recovery_evidence,
     route_path_binding=route_path_binding)
    raise
  timings['route_path_freshness_s']=round(time.perf_counter()-validation_started,6)
  stage_started=time.perf_counter()
  if not self.scene():raise ValueError('obstacle corridor blocked')
  timings['scene_s']=round(time.perf_counter()-stage_started,6)
  # Full padded body inside current native bounds and the unchanged map union.
  from shapely.geometry import Polygon
  map_started=time.perf_counter()
  if not hasattr(self,'map_area'):
   self.map_area,self.invalid_map_lanelets,map_sha=drivable_area(self.map)
   self.event('MAP_GEOMETRY_LOADED',invalid_lanelets=list(self.invalid_map_lanelets),map_sha256=map_sha,
              source='exact_unbuffered_osm_lanelet_boundaries')
  timings['map_geometry_s']=round(time.perf_counter()-map_started,6)
  if any(int(s.preferred_primitive.id) in self.invalid_map_lanelets for s in route.segments):raise ValueError('requested route contains invalid map polygon')
  native=Polygon([(p.x,p.y)for p in path.left_bound]+[(p.x,p.y)for p in reversed(path.right_bound)])
  if not native.is_valid:raise ValueError('invalid native bounds')
  cur=pose_tuple(doc(self.obs['odom'][0].pose.pose));points=[(p.point.pose.position.x,p.point.pose.position.y,yaw(p.point.pose))for p in path.points];i=min(range(len(points)),key=lambda i:math.dist(points[i][:2],cur[:2]));points=[cur]+points[i+1:]
  geometry_started=time.perf_counter()
  from pull_over.native_swept_validation import validate_swept_body
  def swept_rejection(i,j,count,t,a,b,pose,body,map_ok,native_ok):
   # Preserve the actual rejected planner output for replay. Do not repair
   # its orientation or bounds in the admission checker.
   if resume:
    atomic(self.out/'recovery-rejected-native-path.json',dict(
     route_uuid=self.expected_uuid,path=doc(path),route=doc(route)))
   self.geometry_rejection('padded body outside native/map area',resume,
     path_segment=i,sample_in_segment=j,segment_samples=count,
     interpolation_fraction=round(t,8),segment_start_pose=a,segment_end_pose=b,
     geometry_elapsed_s=round(time.perf_counter()-geometry_started,6),
     failing_pose=pose,actual_start_pose=cur,final_path_pose=points[-1],
     map_contains_body=map_ok,native_contains_body=native_ok,
     map_outside_area_m2=self.outside_area(body,self.map_area) if not map_ok else 0.,
     native_outside_area_m2=self.outside_area(body,native) if not native_ok else 0.,
     body_corners=list(body.exterior.coords)[:-1],
     native_left_bound=[(p.x,p.y) for p in path.left_bound],
     native_right_bound=[(p.x,p.y) for p in path.right_bound],
     native_bounds=list(native.bounds),path_points=len(path.points))
  validate_swept_body(points,native,self.map_area,on_rejection=swept_rejection)
  timings['full_path_footprint_s']=round(time.perf_counter()-geometry_started,6)
  timings['total_s']=round(time.perf_counter()-validation_started,6)
  return {'resume_path_valid':True,'validation_timings_s':timings}
 def clear_unconfirmed_shoulder_attempt(self):
  old_uuid=list(self.expected_uuid)
  if (not old_uuid or 'route' not in self.obs or 'state' not in self.obs
      or list(self.obs['route'][0].uuid.uuid)!=old_uuid
      or self.obs['state'][0].state!=RouteState.SET):
   raise RuntimeError('current accepted shoulder Route not confirmed for clear; HOLD retained')
  if not self.clear.wait_for_service(timeout_sec=2):
   raise RuntimeError('shoulder Route clear service unavailable; HOLD retained')
  requested=time.monotonic()
  token,future=self.tx.clear_shoulder_attempt(
   lambda:self.clear.call_async(ClearRoute.Request()),self.epoch,old_uuid)
  self.event('SHOULDER_ATTEMPT_CLEAR_REQUESTED',route_uuid=old_uuid)
  self.wait(future.done,5)
  if not self.tx.route_done(token,self.epoch,future.result().status.success):
   raise RuntimeError('shoulder Route clear rejected; HOLD retained')
  def cleared():
   route,received=self.obs['route']
   state,state_at=self.obs['state']
   ownership=self.co.snapshot().get('route_ownership') or {}
   return (received>=requested and state_at>=requested and state.state==RouteState.UNSET
           and not route.segments and not any(route.uuid.uuid)
           and not ownership.get('pending')
           and (not ownership.get('awaiting_route') or
                (ownership['awaiting_route'].get('action')=='clear'
                 and ownership.get('route_uuid')==list(route.uuid.uuid))))
  self.wait(cleared,5)
  self.expected_uuid=[]
  self.event('SHOULDER_ATTEMPT_CLEARED',route_uuid=old_uuid)
 def drive(self,resume=False):
  error=None
  validation_started=time.monotonic()
  def valid():
   nonlocal error
   try:self.validation=self.validate(resume,admission=True);return True
   except (ValueError,RuntimeError) as e:error=str(e);return False
  try:self.wait(valid,20)
  except WeatherStageTimeout:
   reason='planner/scene validation: '+str(error)
   if not resume and not self.rightmost_plan:
    raise ShoulderPathUnconfirmed(reason)
   self.event('DRIVE_PRECHECK_REJECTED',resume=resume,reason=str(error),
              wait_elapsed_s=round(time.monotonic()-validation_started,3))
   raise RuntimeError(reason)
  self.event('DRIVE_PRECHECK_READY',resume=resume,
             route_to_validation_s=round(time.monotonic()-validation_started,3),
             validation=self.validation)
  session,manager=session_verified(ROOT)
  with self.co.locked() as state:
   self.tx.check(state,self.epoch)
   if state['state']!='HOLD' or not state['confirmed'] or state['pending']:raise RuntimeError('Drive requires physical HOLD')
   atomic(ROOT/'mode-coordinator.enabled',dict(init=session['init'],manager=manager['process'],hashes=hashes(),created=time.monotonic(),epoch=self.epoch,checks_passed=True,scope='gui_weather',mission_id=self.mission,route_uuid=self.expected_uuid))
  self.event('AUTO_RESUME_REQUEST' if resume else 'PULL_OVER_DRIVE_REQUEST',validation=self.validation)
  self.resuming=resume
  admission_started=time.monotonic()
  proc=subprocess.Popen([sys.executable,'/project/scripts/run/mode_command.py','drive','--ticket',str(self.epoch)],stdout=(self.out/('resume-drive.log' if resume else 'pull-over-drive.log')).open('w'),stderr=subprocess.STDOUT)
  self.drive_process=proc
  self.wait(lambda:proc.poll() is not None,35)
  if proc.returncode:raise RuntimeError('Coordinator Drive rejected; see drive log')
  self.event('DRIVE_ADMISSION_RESULT',resume=resume,accepted=True,
             coordinator_elapsed_s=round(time.monotonic()-admission_started,3))
  with self.co.locked() as state:
   self.tx.check(state,self.epoch);state['weather_mission']['phase']='WEATHER_RESUMING' if resume else 'WEATHER_PULL_OVER_DRIVING';self.co.write(state)
 def clear_weather(self):
  if 'odd' not in self.obs or time.monotonic()-self.obs['odd'][1]>1:return False
  status=json.loads(self.obs['odd'][0].data)
  return status.get('state')=='NORMAL' and self.world.get_weather().precipitation<10.
 @staticmethod
 def shoulder_motion_budget(distance_m):
  """Bound completion time by the validated path and staged low-speed profile.

  120s was sufficient for the old ~20m demonstrations. Keep a conservative
  allowance for curved entry and final low-speed stopping. Include acceleration/stop
  time and a 2x travel allowance. All per-frame safety checks stay active.
  """
  if not math.isfinite(distance_m) or not 0<distance_m<=200.:
   raise ValueError('invalid validated shoulder path length')
  return min(600.,max(120.,30.+2.*distance_m/WEATHER_BUDGET_AVERAGE_MPS))
 def classify_stopped_fallback(self,actual):
  """Shoulder-exhaustion fallback; movement is explicitly opt-in and guarded."""
  from dynamic_routing.lanelet_graph import LaneletGraph
  from pull_over.rightmost_lane import RightmostLaneDetector
  detector=RightmostLaneDetector(LaneletGraph(self.map))
  detection=detector.detect(actual)
  with self.co.locked() as state:
   self.tx.check(state,self.epoch)
   if (state['state']!='HOLD' or not state['confirmed'] or state['pending'] or
       not self.tx._gui_stop_owned(state,self.epoch) or
       not math.isfinite(self.physical['speed']) or self.physical['speed']>=.01):
    raise RuntimeError('rightmost classification requires current owned physical HOLD')
  if detection['already_rightmost'] and detector.arrived(actual,detection['target_lanelet']):
   self.event('RIGHTMOST_STOP_CONFIRMED',actual_rear=actual,already_rightmost=True,
       current_lanelet=detection['current_lanelet'],target_lanelet=detection['target_lanelet'],
       body_margin015=True,lane_change_executed=False)
   return 'RIGHTMOST_LANE_STOP'
  reason='NO_LEGAL_RIGHT_LANE_CHANGE'
  if detection['all_changes_legal']:
   if getattr(self,'rightmost_execution_enabled',False):
    return self.execute_rightmost_fallback(detector,actual)
   reason='RIGHTMOST_EXECUTION_CANDIDATE_DISABLED'
  self.event('RIGHTMOST_FALLBACK_UNAVAILABLE',reason=reason,detection=detection,
             rightmost_lane_status='NOT_EXECUTED',motion_requested=False)
  return 'MINIMUM_RISK_STOP'
 def validate_rightmost(self,admission=False):
  """Ordinary-road Native geometry + post-request BPP/RTC/Validator evidence."""
  from front_vehicle_response.live_inputs import LiveInputs,planner_evidence
  plan=self.rightmost_plan
  # Reuse full native/map +0.15m and predicted-object corridor checks. The
  # recovery flag here selects ordinary-road geometry, not recovery admission.
  evidence=self.validate(True,admission=False)
  route=self.obs['route'][0];goal=pose_tuple(doc(route.goal_pose))
  if math.dist(goal[:2],plan['goal_pose'][:2])>.01 or abs((goal[2]-plan['goal_pose'][2]+math.pi)%(2*math.pi)-math.pi)>.01:
   raise ValueError('RIGHTMOST_NATIVE_GOAL_CHANGED')
  allowed=set(plan.get('route_lanelets',plan['right_chain']))
  if any(int(s.preferred_primitive.id) not in allowed for s in route.segments):
   raise ValueError('RIGHTMOST_NATIVE_ROUTE_LEFT_VALIDATED_CORRIDOR')
  path=self.obs['path'][0]
  if not path.points:raise ValueError('RIGHTMOST_PATH_EMPTY')
  endpoint=pose_tuple(doc(path.points[-1].point.pose))
  if (math.dist(endpoint[:2],goal[:2])>1 or
      not self.rightmost_detector.arrived(endpoint,plan['target_lanelet'])):
   raise ValueError('RIGHTMOST_PATH_TERMINAL_BODY_NOT_CONFIRMED')
  if ('limit' not in self.obs or time.monotonic()-self.obs['limit'][1]>1 or
      self.obs['limit'][0].max_velocity>WEATHER_TARGET_MPS+.01):
   raise ValueError('RIGHTMOST_WEATHER_SPEED_CAP_NOT_CONFIRMED')
  if admission and max((p.longitudinal_velocity_mps for p in self.obs['trajectory'][0].points),default=99)>WEATHER_TARGET_MPS+.2:
   raise ValueError('RIGHTMOST_ADMISSION_SPEED_TOO_HIGH')
  # Once the complete actual body is in the target lane, lane-change RTC may
  # disappear normally. Until then require fresh approved execution evidence.
  from shapely.geometry import Polygon
  from shapely.ops import unary_union
  from pull_over.rightmost_lane import polygon,angle
  from pull_over.automatic_selection import project
  targets=plan.get('target_chain',[plan['target_lanelet']]);rear=self.actual_rear_pose()
  area=unary_union([Polygon(polygon(self.rightmost_detector.graph.lanelets[lid]))for lid in targets])
  nearest=min((project(self.rightmost_detector.graph.lines[lid],rear)[0]for lid in targets),key=lambda v:v[0])
  on_target=area.covers(Polygon(footprint(*rear))) and angle(nearest[2],rear[2])<.35
  if on_target:self.rightmost_lane_change_confirmed=True
  elif getattr(self,'rightmost_lane_change_confirmed',False):raise ValueError('LEFT_RIGHTMOST_CORRIDOR_AFTER_COMPLETION')
  if not on_target:
   cache=LiveInputs();cache.values=dict(self.obs);cache.values['behavior']=self.obs['path']
   ok,reason=planner_evidence(cache,now=time.monotonic(),ros_now=self.physical['sim_time'],
       after=self.route_requested_at,side='right',target_lane=plan['target_lanelet'],
       ego_xy=pose_tuple(doc(self.obs['odom'][0].pose.pose))[:2],require_rtc_execution=True)
   if not ok:raise ValueError(reason)
  distance=sum(math.dist((a.point.pose.position.x,a.point.pose.position.y),(b.point.pose.position.x,b.point.pose.position.y))for a,b in zip(path.points,path.points[1:]))
  if distance>plan.get('maximum_route_distance_m',float('inf')):raise ValueError('RIGHTMOST_NATIVE_PATH_EXCEEDS_CORRIDOR_BUDGET')
  evidence.update(native_path_distance_m=distance,rightmost_target=plan['target_lanelet'])
  return evidence
 def execute_rightmost_fallback(self,detector,actual):
  """Reuse Native BPP route-based lane change and normal weather admission."""
  from rcl_interfaces.srv import GetParameters
  from autoware_planning_msgs.msg import Path as AutowarePath
  from autoware_planning_validator.msg import PlanningValidatorStatus
  from tier4_rtc_msgs.msg import CooperateStatusArray
  from preemptive_lane_change import lane_change_space_assessment
  from pull_over.rightmost_scene import validate_stop_scene
  client=self.n.create_client(GetParameters,'/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/get_parameters')
  try:
   if not client.wait_for_service(timeout_sec=2):raise ValueError('BPP_PROFILE_SERVICE_UNAVAILABLE')
   req=GetParameters.Request();req.names=['lane_change.trajectory.min_lane_changing_velocity','lane_change.lateral_acceleration.max_values','lane_change.trajectory.lateral_jerk','lane_change.lane_change_finish_judge_buffer','lane_change.trajectory.min_prepare_duration']
   f=client.call_async(req);self.wait(lambda:f.done(),5);values=f.result().values
   if len(values)!=5 or any(v.type!=3 for i,v in enumerate(values) if i!=1) or values[1].type!=8 or not values[1].double_array_value:
    raise ValueError('BPP_PROFILE_SCHEMA_UNAVAILABLE')
   profile=dict(zip(('min_velocity_mps','max_lateral_accel_mps2','max_lateral_jerk_mps3','finish_buffer_m','min_prepare_duration_s'),[values[0].double_value,max(values[1].double_array_value),values[2].double_value,values[3].double_value,values[4].double_value]))
  finally:self.n.destroy_client(client)
  graph=detector.graph
  def assess(source,target,goal,start):
   return lane_change_space_assessment(graph.lanelets,graph.lanelets[source],graph.lanelets[target],'right',[target],[source],goal,start,profile)
  try:plan=detector.lane_change_stop_goal(actual,assess_space=assess)
  except ValueError as error:
   if str(error)not in ('INSUFFICIENT_REMAINING_CHANGE_AND_STOP_SPACE','INSUFFICIENT_REMAINING_LEGAL_CHANGE_SECTION'):raise
   from pull_over.automatic_selection import project
   detected=detector.detect(actual);a,b=detected['current_lanelet'],detected['target_lanelet']
   projection,length=project(graph.lines[a],actual)
   self.event('RIGHTMOST_SAME_LANELET_SPACE_INSUFFICIENT',reason=str(error),actual_rear=actual,bpp_profile=profile,
       source_remaining_m=length-projection[1],space=assess(a,b,graph.lines[b][-1][:2],actual[:2]))
   plan=detector.lane_change_stop_corridor(actual,assess_space=assess,
       maximum_distance=self.rightmost_max_route_m)
  scene=validate_stop_scene(self.world,plan['goal_pose'],self.physical['position'].z,self.map)
  self.event('RIGHTMOST_PLAN_SELECTED',plan=plan,scene=scene,bpp_profile=profile)
  subscriptions=[]
  for key,topic,cls in [('candidate_right','/planning/path_candidate/lane_change_right',AutowarePath),('rtc_right','/planning/cooperate_status/lane_change_right',CooperateStatusArray),('validator','/planning/planning_validator/validation_status',PlanningValidatorStatus)]:
   subscriptions.append(self.n.create_subscription(cls,topic,lambda m,k=key:self.obs.update({k:(m,time.monotonic())}),qos_profile_sensor_data))
  self.rightmost_plan=plan;self.rightmost_detector=detector;self.rightmost_lane_change_confirmed=False
  motion_requested=False
  try:
   x,y,t=plan['goal_pose'];goal={'position':{'x':x,'y':y,'z':self.obs['odom'][0].pose.pose.position.z},'orientation':{'x':0.,'y':0.,'z':math.sin(t/2),'w':math.cos(t/2)}}
   self.set_route(goal)
   motion_requested=True
   self.drive(False);self.manoeuvre_armed=True
   def stopped_at_target():
    return (self.obs['state'][0].state==3 and self.physical['speed']<.01 and
            math.dist(self.actual_rear_pose()[:2],plan['goal_pose'][:2])<1 and
            detector.arrived(self.actual_rear_pose(),plan['target_lanelet']))
   self.wait(stopped_at_target,self.shoulder_motion_budget(self.validation['native_path_distance_m']))
   self.own_stop();rear=self.actual_rear_pose()
   if not detector.arrived(rear,plan['target_lanelet']):raise RuntimeError('RIGHTMOST_ACTUAL_BODY_NOT_CONFIRMED')
   self.event('RIGHTMOST_STOP_CONFIRMED',actual_rear=rear,already_rightmost=False,current_lanelet=plan['current_lanelet'],target_lanelet=plan['target_lanelet'],body_margin015=True,lane_change_executed=True)
   return 'RIGHTMOST_LANE_STOP'
  except Exception as error:
   if motion_requested:
    # Never let the caller classify a potentially moving failed manoeuvre as
    # an already confirmed minimum-risk stop. Main's normal STOP handles it.
    raise RuntimeError('RIGHTMOST_EXECUTION_ABORTED:'+str(error)) from error
   raise
  finally:
   # Keep the target fence until the next ordinary recovery route is sent.
   # An exception is handled by the executor's existing owned STOP cleanup.
   self.manoeuvre_armed=False
   for subscription in subscriptions:self.n.destroy_subscription(subscription)
 def restart_after_rain(self):
  previous=self.mission
  self.event('RERAIN_DETECTED',destination=self.destination)
  self.recovery_armed=False;self.resuming=False;self.manoeuvre_armed=False
  with self.co.locked() as state:
   self.tx.check(state,self.epoch)
   state['weather_mission'].update(phase='RERAIN_STOPPING',auto_resume_eligible=False)
   self.co.write(state)
  # New STOP increments the epoch before old Drive work can authorize progress.
  self.own_stop()
  self.rightmost_plan=None
  self.event('RERAIN_STOP_CONFIRMED',previous_mission_id=previous)
  process=self.drive_process
  if process is not None and process.poll() is None:
   process.send_signal(signal.SIGINT)
   try:process.wait(timeout=3.)
   except subprocess.TimeoutExpired:raise RuntimeError('old recovery Drive process cleanup unconfirmed')
  if self.pending_recovery_route is not None:
   token,epoch,future=self.pending_recovery_route
   self.wait(lambda:future.done(),8)
   self.tx.settle_interrupted_route(token,epoch,self.epoch,future.result().status.success)
   self.pending_recovery_route=None
  # Restore only original profiles, while still in confirmed weather-owned HOLD.
  if self.original_parking_distance is not None:self.parking_decision_profile(restore=True)
  if self.original_recovery_policy is not None:self.recovery_profile(restore=True)
  self.mission='gui-'+str(self.context['iteration'])+'-'+str(self.context['goal_generation'])+'-'+uuid.uuid4().hex[:8]
  tx=WeatherTransactions(self.co,self.mission,self.destination)
  tx.rearm_after_weather_stop(previous,self.epoch);self.tx=tx
  self.out=ROOT/self.mission;self.out.mkdir()
  self.selected=None;self.expected_uuid=[];self.last_validation=0
  self.weather_path_cursor=0;self.weather_path_uuid=None
  self.weather_remaining_path_m=None
  self.panel_status.update(parking_status='NOT COMPLETED',selected_shoulder=None,
      candidate_count=0,candidate_index=0,route_status='UNKNOWN',path_status='UNKNOWN',
      drive_status='BLOCKED',body_check='UNKNOWN',stop_status='CONFIRMED',
      stop_strategy='UNDETERMINED',recovery_status='WAITING',failure_reason='')
  self.event('START',destination=self.destination,previous_mission_id=previous)
 def run(self):
  while True:
   try:
    self.run_cycle()
    return
   except RenewedRain:
    if self.passenger_event:raise RuntimeError('New rain during passenger recovery; HOLD retained')
    self.restart_after_rain()
 def try_shoulder_candidates(self,options):
  success=False;rejections=[]
  for candidate_index,(key,f,lower_bound) in enumerate(options,1):
   self.selected=f['candidate_id']
   self.event('SHOULDER_CANDIDATE_SELECTED',candidate=self.selected,candidate_index=candidate_index,
              candidate_count=len(options),lower_bound_m=round(lower_bound,3))
   candidate_started=time.monotonic();stage='route_request'
   try:
    self.set_route(f['goal_pose'])
    stage='path_scene_validation_and_drive_admission'
    self.drive();success=True;break
   except ShoulderPathUnconfirmed as error:
    self.event('SHOULDER_ATTEMPT_ENDED_UNCONFIRMED',candidate=self.selected,
               request_key=key,reason=str(error),route_uuid=self.expected_uuid)
    self.clear_unconfirmed_shoulder_attempt()
    rejections.append(dict(request_key=key,candidate=self.selected,reason=str(error),
                           failed_stage=stage,outcome='UNCONFIRMED'))
   except (ValueError,RuntimeError) as e:
    reason=str(e);rejections.append(dict(request_key=key,candidate=self.selected,reason=reason,failed_stage=stage))
    self.event('CANDIDATE_REJECTED',request_key=key,candidate=self.selected,lower_bound_m=lower_bound,
               reason=reason,failed_stage=stage,attempt_elapsed_s=round(time.monotonic()-candidate_started,3))
    state=self.co.snapshot()
    if (self.co.ticket()!=self.epoch or state['state']!='HOLD' or
        state.get('weather_route_pending') or state.get('drive_inhibit') or
        (state.get('route_ownership') or {}).get('pending') or
        (state.get('route_ownership') or {}).get('awaiting_route')):raise
    if candidate_probe_disposition(reason)!='REJECTED':
     # No timeout, missing/stale planner output, cancellation, or unresolved
     # Route send may be converted into "no shoulder" or rightmost fallback.
     self.event('CANDIDATE_OUTCOME_UNCONFIRMED',request_key=key,candidate=self.selected,
                reason=reason,failed_stage=stage,fallback='HOLD_RETAINED')
     raise RuntimeError('candidate outcome unconfirmed; HOLD retained: '+reason) from e
  return success,rejections
 def rain_transition_display_road(self):
  """Match the captured map pose on the active map, then use the panel's edge IDs."""
  from dynamic_routing.lanelet_graph import LaneletGraph
  try:
   x,y,z,heading=json.loads(os.environ.get('GUI_WEATHER_TRANSITION_POSE','null'))
   if not all(math.isfinite(v) for v in (x,y,z,heading)):return None
   directory=ROOT/'dynamic-routing'
   ready=json.loads((directory/'ready.json').read_text())
   if ready['search_map_sha256']!=hashlib.sha256(Path(self.map).read_bytes()).hexdigest():return None
   edges=json.loads((directory/'display_network.json').read_text())['edges']
   lanelet=LaneletGraph(self.map).nearest(x,y,0.,yaw=heading,z=z)
   roads=[int(road) for road,edge in edges.items() if lanelet in edge['lanelets']]
   return roads[0] if len(roads)==1 else None
  except (OSError,ValueError,TypeError,KeyError,RuntimeError) as error:
   self.event('WEATHER_TRANSITION_ROAD_UNCONFIRMED',reason=str(error))
   return None

 def run_cycle(self):
  # Establish inputs before taking ownership of a weather-only STOP.
  until=time.monotonic()+5
  while time.monotonic()<until and not all(k in self.obs for k in ('odom','objects','odd','route')):rclpy.spin_once(self.n,timeout_sec=.05)
  if self.original_native_route is None:
   route=self.obs.get('route',(None,))[0]
   if route is not None:
    candidate=doc(route);goal=pose_tuple(candidate['goal_pose'])
    delta=(goal[2]-self.destination[2]+math.pi)%(2*math.pi)-math.pi
    if math.dist(goal[:2],self.destination[:2])<=.001 and abs(delta)<=.001:
     self.original_native_route=candidate
     self.original_native_map_sha=hashlib.sha256(Path(self.map).read_bytes()).hexdigest()
     atomic(self.out/'original-accepted-native-route.json',dict(route=candidate,map_sha256=self.original_native_map_sha))
     self.event('ORIGINAL_CORRIDOR_CAPTURED',route_uuid=list(candidate['uuid']['uuid']),
         preferred_lanelets=[s['preferred_primitive']['id'] for s in candidate['segments']])
  route=self.obs.get('route',(None,))[0]
  original_uuid=bytes(route.uuid.uuid).hex() if route and any(route.uuid.uuid) else None
  if self.passenger_event:
   from passenger.weather_handoff import same_goal
   if (route is None or list(route.uuid.uuid) != self.passenger_trip['route_uuid']
       or not same_goal(self.passenger_trip['goal'], doc(route.goal_pose))):
    raise RuntimeError('Onboard passenger Route or destination changed before weather STOP')
  self.own_stop()
  road=self.rain_transition_display_road()
  if road==72:
   stop_strategy='IN_LANE_WEATHER_HOLD'
   actual=self.actual_rear_pose()
   self.event('IN_LANE_WEATHER_STOP_CONFIRMED',display_road=road,
              actual_rear=actual,route_uuid=original_uuid)
  else:
   self.speed_profile()
   self.manoeuvre_armed=True
   cfg=yaml.safe_load(Path('/project/config/pull_over_selection.yaml').read_text())
   self.rightmost_execution_enabled=cfg.get('gui_rightmost_lane_change_enabled',False) is True
   self.rightmost_max_route_m=float(cfg.get('gui_max_native_shoulder_path_m',80.))
   route_cap=cfg.get('max_shoulder_route_distance_m')
   if route_cap is not None:route_cap=float(route_cap)
   goal_cap=float(cfg.get('gui_max_goal_distance_m',45.))
   if route_cap is not None:goal_cap=min(goal_cap,route_cap)
   self.shoulder_search_started_wall=time.time()
   initial_pose=self.actual_rear_pose()
   self.event('SHOULDER_SEARCH_STARTED',current_pose=initial_pose)
   direction=direction_policy({
    'min_forward_m':cfg.get('gui_min_forward_m',10.),
    'max_heading_difference_deg':cfg.get('gui_max_heading_difference_deg',60.),
    'min_right_lateral_m':cfg.get('gui_min_right_lateral_m',-2.5),
    'max_right_lateral_m':cfg.get('gui_max_right_lateral_m',12.),
   })
   inventory=map_inventory(self.map)
   options=inventory.weather_centerline_goals(initial_pose,direction,goal_cap)
   # Near the end of a shoulder every pull-out path leaves the lanes, so the car
   # could not depart once the rain stops. Keep such stops only as a last resort.
   def room(option):
    pose=option[1]['goal_pose']['position']
    return min(20.,inventory.room_ahead(option[1]['candidate_id'][3:],(pose['x'],pose['y'])))
   last_resort=[option for option in options if room(option)<20.]
   options=[option for option in options if room(option)>=20.]
   if len(options)<5 and self.original_native_route is not None:
    # The shoulder beside the Ego ends or is out of reach (bend, gap): follow the Route.
    sections=[[v['id'] for v in s['primitives']] for s in self.original_native_route['segments']]
    for option in inventory.weather_route_goals(initial_pose,sections,limit=20):
     x,y,_=pose_tuple(option[1]['goal_pose'])
     if room(option)<20.:
      last_resort.append(option)
     elif len(options)<5 and all(math.dist((x,y),pose_tuple(o[1]['goal_pose'])[:2])>=3. for o in options):
      options.append(option)
      goal_cap=max(goal_cap,option[2])
   for option in sorted(last_resort,key=room,reverse=True)[:max(0,5-len(options))]:
    options.append(option)
    goal_cap=max(goal_cap,option[2])
   if self.passenger_event:
    # Parking on the destination itself ends the restored Route as ARRIVED and
    # cancels the trip; parking past it forces a detour. Stop short of it.
    gx,gy,gyaw=self.destination[:3]
    def short_of_destination(option):
     x,y,_=pose_tuple(option[1]['goal_pose'])
     gap=math.hypot(x-gx,y-gy)
     return gap>=8. and (gap>60. or (x-gx)*math.cos(gyaw)+(y-gy)*math.sin(gyaw)<0)
    options=[option for option in options if short_of_destination(option)]
   # In a bend the planner finds no entry to a stop this close; try 30 m and beyond first.
   def too_close_in_bend(option):
    pose=option[1]['goal_pose']['position']
    return option[2]<30. and inventory.curve_radius(option[1]['candidate_id'][3:],(pose['x'],pose['y']))<60.
   options.sort(key=lambda option:(-room(option),too_close_in_bend(option)))
   selection=dict(total_proposals=len(options),max_goal_distance_m=goal_cap)
   self.event('SHOULDER_SEARCH_SCOPE',**selection)
   success,rejections=self.try_shoulder_candidates(options)
   if success:
    budget=self.shoulder_motion_budget(goal_cap)
    self.event('SHOULDER_MOTION_BUDGET',target_speed_mps=WEATHER_TARGET_MPS,timeout_s=budget)
    arrived=self.wait_for_shoulder_arrival_stop(budget)
    actual=self.actual_rear_pose()
    if arrived:
     if not self.shoulder_goal_arrived():
      raise RuntimeError('current shoulder Route arrival not confirmed after STOP')
     stop_strategy='SHOULDER_STOP'
     self.event('SHOULDER_STOP_CONFIRMED',candidate=self.selected,actual_rear=actual,body_margin015=False,
                route_uuid=self.expected_uuid,final_route_goal=doc(self.obs['route'][0].goal_pose))
    else:
     stop_strategy='IN_LANE_WEATHER_HOLD'
     self.event('IN_LANE_WEATHER_STOP_CONFIRMED',candidate=self.selected,actual_rear=actual,
                route_uuid=self.expected_uuid,arrival_confirmed=False)
   else:
    # No valid manoeuvre among the bounded candidates. Never invent a shoulder
    # or authorize a lane change. Preserve a verified weather-owned safety STOP
    # and consider original-route recovery only after the weather clears.
    self.event('SHOULDER_SEARCH_EXHAUSTED',**selection,rejections=rejections,
               fallback='MINIMUM_RISK_STOP',rightmost_lane_stop='NO_MOTION_REQUESTED')
    self.selected=None
    self.own_stop()
    actual=self.actual_rear_pose()
    stop_strategy='MINIMUM_RISK_STOP'
    if stop_strategy=='MINIMUM_RISK_STOP':
     self.event('MINIMUM_RISK_STOP_CONFIRMED',actual_rear=actual,
                explanation='No verified shoulder or connected rightmost manoeuvre; current owned physical STOP retained')
  self.stop_strategy=stop_strategy
  if self.original_parking_distance is not None:self.parking_decision_profile(restore=True)
  with self.co.locked() as s:
   self.tx.check(s,self.epoch)
   if s['state']!='HOLD' or not s['confirmed'] or s['pending']:raise RuntimeError('WEATHER_HOLD requires settled physical STOP')
   s['weather_mission'].update(phase='WEATHER_HOLD',epoch=self.epoch,stop_strategy=stop_strategy)
   self.co.write(s)
  self.event('WEATHER_HOLD',stop_strategy=stop_strategy,candidate=self.selected,
             actual_rear=actual,body_margin015=stop_strategy=='RIGHTMOST_LANE_STOP')
  hold_sim=self.physical['sim_time'];dry=None
  def recovered():
   nonlocal dry
   if self.clear_weather():dry=self.physical['sim_time'] if dry is None else dry
   else:dry=None
   return dry is not None and self.physical['sim_time']-dry>=5 and self.physical['sim_time']-hold_sim>=5
  self.wait(recovered,3600)
  # Teardown restores the weather speed limits and releases our Route lease.
  # The GUI manager will submit the saved Goal using its ordinary entrypoint.
  self.pump()
  if not self.clear_weather():raise RenewedRain()
  with self.co.locked() as state:
   self.tx.check(state,self.epoch)
   if (state['state']!='HOLD' or not state['confirmed'] or state['pending']
       or state.get('weather_route_pending')):
    raise RuntimeError('normal Goal handoff requires settled weather HOLD')
  if self.passenger_event:
   self.restore_passenger_route()
   self.completed=True
   return
  preserve=stop_strategy=='IN_LANE_WEATHER_HOLD' and self.selected is None
  if preserve:
   current=self.obs.get('route',(None,))[0]
   route_state=self.obs.get('state',(None,))[0]
   if (not original_uuid or current is None or bytes(current.uuid.uuid).hex()!=original_uuid
       or route_state is None or route_state.state!=RouteState.SET):
    raise RuntimeError('original Route not confirmed for in-lane weather resume')
  atomic(ROOT/'weather-normal-goal-handoff.json',dict(
   mission_id=self.mission,epoch=self.epoch,iteration=self.context['iteration'],
   goal_generation=self.context['goal_generation'],pose=self.context_to_pose(),
   shoulder_lanelet=self.selected[3:] if stop_strategy=='SHOULDER_STOP' else None,
   retained_route_uuid=original_uuid if preserve else None))
  if preserve:self.event('IN_LANE_ROUTE_RESUME_READY',display_road=road,route_uuid=original_uuid)
  else:self.event('NORMAL_GOAL_HANDOFF_READY',destination=self.destination)
  self.completed=True
 def restore_passenger_route(self):
  from passenger.weather_handoff import return_route_locked, same_goal

  def current_destination():
   route=self.obs.get('route',(None,))[0]
   state=self.obs.get('state',(None,))[0]
   return (route is not None and state is not None and state.state==RouteState.SET
           and list(route.uuid.uuid)==self.expected_uuid
           and same_goal(self.passenger_trip['goal'],doc(route.goal_pose)))

  self.expected_uuid=self.passenger_trip['route_uuid']
  if not current_destination():
   state=self.obs.get('state',(None,))[0]
   if state is not None and state.state==RouteState.ARRIVED:
    if not self.clear.wait_for_service(timeout_sec=2):
     raise RuntimeError('Weather arrival Route clear service unavailable')
    requested=time.monotonic()
    token,future=self.tx.clear_arrived_route(lambda:self.clear.call_async(ClearRoute.Request()),self.epoch)
    self.wait(future.done,5)
    if not self.tx.route_done(token,self.epoch,future.result().status.success):
     raise RuntimeError('Weather arrival Route could not be cleared')
    # ClearRoute can publish UNSET while LaneletRoute retains its last payload.
    # A fresh API state plus the accepted, owned clear establishes the barrier.
    self.wait(lambda:self.obs['state'][1]>=requested and
              self.obs['state'][0].state==RouteState.UNSET,5)
    self.event('PASSENGER_SHOULDER_ROUTE_CLEARED')
   self.set_route(self.passenger_trip['goal'],resume=True)
   self.wait(current_destination,12)
   if self.stop_strategy=='SHOULDER_STOP':
    def valid_recovery():
     try:
      self.validate(True)
      return True
     except ValueError as error:
      self.last_passenger_path_rejection=str(error)
      return False
    try:
     self.wait(valid_recovery,30)
    except WeatherStageTimeout as error:
     raise RuntimeError(getattr(self,'last_passenger_path_rejection',str(error))) from error
  self.pump()
  if not self.clear_weather() or not current_destination():
   raise RuntimeError('Weather or passenger destination changed before handoff')
  with self.co.locked() as state:
   return_route_locked(state,event_id=self.passenger_event,mission_id=self.mission,
                       route_uuid=list(self.obs['route'][0].uuid.uuid),
                       goal=doc(self.obs['route'][0].goal_pose))
   self.co.write(state)
  atomic(ROOT/'weather-normal-goal-handoff.json',dict(
      preset_event=self.passenger_event, mission_id=self.mission, epoch=self.epoch,
      iteration=self.context['iteration'], goal_generation=self.context['goal_generation'],
      retained_route_uuid=bytes(self.expected_uuid).hex()))
  self.event('PASSENGER_DESTINATION_HANDOFF_READY',route_uuid=self.expected_uuid)

 def context_to_pose(self):
  g=self.context['selected_goal'];return {'position':{'x':g['x'],'y':g['y'],'z':g['z']},'orientation':g['quaternion']}
 def close(self):
  if (self.original_parking_distance is not None and not getattr(self,'original_parking_distance_uncertain',False)
      and self.co.snapshot()['state']=='HOLD'):self.parking_decision_profile(restore=True)
  if (self.original_recovery_policy is not None and not getattr(self,'original_recovery_policy_uncertain',False)
      and self.co.snapshot()['state']=='HOLD'):self.recovery_profile(restore=True)
  if (self.original_speed_settings is not None and not getattr(self,'speed_profile_uncertain',False)
      and self.co.snapshot()['state']=='HOLD'):self.speed_profile(restore=True)
  m=VelocityLimitClearCommand();m.stamp=self.n.get_clock().now().to_msg();m.sender='gui_weather_executor';m.command=True
  for _ in range(5):self.uncap.publish(m);rclpy.spin_once(self.n,timeout_sec=.02)
  self.tx.finish(completed=getattr(self,'completed',False));self.n.destroy_node();rclpy.shutdown()

def main():
 executor=None
 try:
  executor=Executor();executor.run()
 except Exception as error:
  if executor:
   executor.event('BLOCKED',reason=str(error));(ROOT/'mode-coordinator.enabled').unlink(missing_ok=True)
   subprocess.run([sys.executable,'/project/scripts/run/mode_command.py','stop'],timeout=40,check=False)
  raise
 finally:
  if executor:executor.close()
if __name__=='__main__':main()
