"""Disabled weather mission orchestration. No ROS, CARLA or motion transport.

Intents are NOT commands or acknowledgements. A future executor must atomically
replace the normal route and use the shared command boundary. A plan, service
response or zero speed alone never establishes a physical HOLD.
"""
from dataclasses import dataclass
from enum import Enum
import math


class WeatherState(str, Enum):
    NORMAL = 'NORMAL_DRIVING'
    PLANNING = 'WEATHER_PULL_OVER_PLANNING'
    DRIVING = 'WEATHER_PULL_OVER_DRIVING'
    FALLBACK = 'WEATHER_FALLBACK_STOP'
    HOLD = 'WEATHER_HOLD'
    RECOVERY = 'WEATHER_RECOVERY_CHECK'
    RESUMING = 'WEATHER_RESUMING'
    USER_HOLD = 'USER_HOLD'


@dataclass(frozen=True)
class Readiness:
    context: str
    route_uuid: str
    route_accepted: bool
    planner_valid: bool
    obstacles_clear: bool
    vehicle_healthy: bool
    travel_safe: bool
    observed_at: float
    goal_pose: tuple[float, float, float]
    def valid(self, context, now):
        return (self.context==context and bool(self.route_uuid) and
                all((self.route_accepted,self.planner_valid,self.obstacles_clear,
                     self.vehicle_healthy,self.travel_safe)) and 0<=now-self.observed_at<1.)


class WeatherWorkflow:
    """Single serialized policy owner; deployment and all execution remain disabled.

    Epoch returned by common Coordinator must be supplied on every response.
    Evidence providers own freshness and actual route/path/obstacle verification.
    Passenger destination order is deliberately outside this module.
    """
    execution_enabled = False
    def __init__(self, mission_id, destination, *, epoch, recovery_seconds=5., planning_timeout=3.):
        if not mission_id or len(destination)!=3 or not all(math.isfinite(v) for v in destination):
            raise ValueError('mission id and map destination x/y/yaw required')
        if recovery_seconds<=0 or planning_timeout<=0:raise ValueError('positive durations required')
        self.mission_id=mission_id;self.destination=tuple(destination);self.epoch=epoch
        self.state=WeatherState.NORMAL;self.generation=0;self.weather_owned=False
        self.rain=False;self.dry_since=None;self.started=None;self.candidate=None
        self.route_uuid=None;self.recovery_seconds=recovery_seconds;self.planning_timeout=planning_timeout
        self.intents=[];self.hold_confirmed=False;self.error=None
        self.stop_strategy='SHOULDER_STOP'

    @property
    def context(self):return f'{self.mission_id}:{self.epoch}:{self.generation}'

    def emit(self, kind, **payload):
        item={'kind':kind,'context':self.context,'mission_id':self.mission_id,
              'expected_epoch':self.epoch,'execution_enabled':False,**payload}
        self.intents.append(item);return item

    def observe_odd(self, status, *, expected_config_sha256, received_at, now,
                    safe_to_plan, deceleration_cap):
        """Consume the existing ODDPolicy schema, without clearing its STOP latch.

        Caller authenticates the session and advances sequence observations.
        Missing/stale status is never weather recovery. Non-weather STOP has
        priority over a possible shoulder movement.
        """
        if (not expected_config_sha256 or status.get('schema_version')!=1 or
                status.get('config_sha256')!=expected_config_sha256 or
                not 0<=now-received_at<1.):
            self.fallback('ODD_OBSERVATION_UNCONFIRMED');return
        reasons=status.get('reasons',[])
        hard=[r.get('code','UNKNOWN') for r in reasons if r.get('severity')=='STOP']
        if any(not code.startswith('WEATHER_') for code in hard):
            self.fallback('NON_WEATHER_SAFETY_STOP');return
        if hard:
            self.weather(True,now=now,safe_to_plan=safe_to_plan,deceleration_cap=deceleration_cap)
        elif status.get('state')=='NORMAL' and status.get('admission_allowed') is True:
            self.weather(False,now=now)
        else:
            self.dry_since=None  # ODD latch/warnings must be resolved by its owner.

    def weather(self, exceeded, *, now, safe_to_plan=True, deceleration_cap=None):
        self.rain=bool(exceeded)
        if exceeded:
            self.dry_since=None
            if self.state==WeatherState.NORMAL:
                self.generation+=1;self.weather_owned=True;self.started=now
                self.state=WeatherState.PLANNING
                self.emit('SUSPEND_NORMAL_MISSION', preserved_destination=self.destination)
                # cap is scene-specific input; no fixed 15 km/h safety assertion.
                if deceleration_cap is not None and math.isfinite(deceleration_cap) and deceleration_cap>0:
                    self.emit('DECELERATE_FOR_MRM', cap_mps=deceleration_cap)
                else:safe_to_plan=False
                if safe_to_plan:self.emit('PLAN_REACHABLE_SHOULDER')
                else:self.fallback('TRAVEL_SAFETY_UNCONFIRMED')
            elif self.state==WeatherState.RESUMING:
                self.fallback('WEATHER_RETURNED_DURING_RESUME')
            elif self.state==WeatherState.RECOVERY:
                self.state=WeatherState.HOLD
            elif self.state in (WeatherState.PLANNING,WeatherState.DRIVING) and not safe_to_plan:
                self.fallback('TRAVEL_SAFETY_LOST')
            # Dry during planning/driving does not restore the passenger route.
        elif self.dry_since is None:
            self.dry_since=now

    def planning_result(self, proposal, evidence, *, context, now, pending_requests,
                        normal_mission_suspended, route_replacement_confirmed):
        if context!=self.context or self.state!=WeatherState.PLANNING:return False
        if (pending_requests or not normal_mission_suspended or not route_replacement_confirmed or
                proposal.get('result')!='CANDIDATE_PREPARED' or
                proposal.get('reachability')!='NATIVE_ROUTE_ACCEPTED_FOR_OBSERVATION' or
                proposal.get('accepted_route_uuid')!=evidence.route_uuid or
                tuple(proposal.get('goal_map',{}).get(k) for k in ('x','y','yaw'))!=evidence.goal_pose or
                not evidence.valid(self.context,now)):
            self.fallback('PULL_OVER_ROUTE_OR_SAFETY_UNCONFIRMED');return False
        self.stop_strategy='SHOULDER_STOP';self.candidate=proposal['candidate_id'];self.route_uuid=evidence.route_uuid
        self.state=WeatherState.DRIVING
        self.emit('FOLLOW_PULL_OVER_ROUTE',candidate_id=self.candidate,route_uuid=self.route_uuid)
        return True

    def prepare_pull_over(self, manager, *, current_pose, observation_token,
                          search_radius, route_evidence, obstacle_context,
                          travel_safe, now):
        """Reuse the current manager; an absent safe alternative requests STOP.

        This prepares data only. Route acceptance and historical path success
        are deliberately insufficient to enter WEATHER_PULL_OVER_DRIVING.
        """
        from .manager import Request, RequestType
        if self.state!=WeatherState.PLANNING:
            raise RuntimeError('no active weather planning generation')
        request=Request(self.context,RequestType.WEATHER_MRM,tuple(current_pose),search_radius,
                        current_pose=tuple(current_pose),route_token=observation_token,
                        require_planner=True,require_obstacles=True,
                        obstacle_context=obstacle_context,travel_safe=travel_safe)
        proposal=manager.prepare_reachable(request,route_evidence,now=now)
        if proposal['result']!='CANDIDATE_PREPARED':self.fallback(proposal['reason'])
        else:self.emit('VALIDATE_CURRENT_GOAL_PLANNER',candidate_id=proposal['candidate_id'],
                       route_uuid=proposal['accepted_route_uuid'])
        return proposal

    def tick(self, *, now):
        if self.state==WeatherState.PLANNING and now-self.started>=self.planning_timeout:
            self.fallback('PLANNING_TIMEOUT')

    def rightmost_planning_result(self, proposal, evidence, *, context, now,
                                  pending_requests, normal_mission_suspended,
                                  route_replacement_confirmed, actual_target_lane_confirmed):
        """Optional fallback handoff; same readiness/epoch barrier as shoulder stop."""
        if context!=self.context or self.state!=WeatherState.PLANNING:return False
        if (proposal.get('result')!='RIGHTMOST_LANE_STOP' or
                proposal.get('state')!='VALIDATE_STOP_ROUTE' or
                not actual_target_lane_confirmed or pending_requests or
                not normal_mission_suspended or not route_replacement_confirmed or
                tuple(proposal.get('plan',{}).get('goal_pose',()))!=evidence.goal_pose or
                not evidence.valid(self.context,now)):
            self.fallback('RIGHTMOST_ROUTE_OR_SAFETY_UNCONFIRMED');return False
        self.stop_strategy='RIGHTMOST_LANE_STOP';self.candidate=proposal['detection']['target_lanelet']
        self.route_uuid=evidence.route_uuid;self.state=WeatherState.DRIVING
        self.emit('FOLLOW_RIGHTMOST_STOP_ROUTE',target_lanelet=self.candidate,route_uuid=self.route_uuid)
        return True

    def prepare_automatic_fallback(self, manager, selection, *, detector, current_pose,
                                   speed, now, pose_observed_at, lane_change_adapter=None, goal_validator=None, minimum_stop_distance=10.):
        """ODD executor handoff after its current-pose shoulder search completes.

        Preserve the original mission. Unavailable lane-change transport uses
        the existing minimum-risk STOP intent; never continue the original trip.
        """
        if self.state!=WeatherState.PLANNING:raise RuntimeError('NO_ACTIVE_WEATHER_PLANNING')
        result=manager.prepare_automatic_stop(selection,detector=detector,
            lane_change_adapter=lane_change_adapter,purpose='WEATHER',
            request_id=self.context,mission_id=self.mission_id,pose=current_pose,
            speed=speed,epoch=self.epoch,now=now,pose_observed_at=pose_observed_at,goal_validator=goal_validator,minimum_stop_distance=minimum_stop_distance)
        if result.get('stop_strategy')=='SHOULDER_STOP':return result
        if result.get('state')=='VALIDATE_STOP_ROUTE':
            self.emit('VALIDATE_RIGHTMOST_STOP_ROUTE',proposal=result)
        elif result.get('fallback')=='AWAIT_LANE_CHANGE':
            self.emit('AWAIT_TEAM_LANE_CHANGE',request=result['lane_change'])
        else:self.fallback(result.get('reason',result.get('state','RIGHTMOST_UNAVAILABLE')))
        return result

    def fallback(self, reason):
        self.generation+=1;self.state=WeatherState.FALLBACK;self.hold_confirmed=False;self.stop_strategy='MINIMUM_RISK_STOP'
        self.error=reason;self.emit('INVALIDATE_WEATHER_REQUESTS')
        self.emit('MINIMUM_RISK_STOP',reason=reason)

    def observe_hold(self, *, context, epoch, pending_requests, coordinator_hold,
                     mode_stop, telemetry_fresh, ros_speed, carla_speed, position_drift,
                     stable_seconds, inside_selected_shoulder, inside_selected_rightmost_lane=False):
        if context!=self.context or epoch!=self.epoch or self.state not in (WeatherState.DRIVING,WeatherState.FALLBACK):return False
        valid=(not pending_requests and coordinator_hold and mode_stop and telemetry_fresh and
               all(math.isfinite(v) for v in (ros_speed,carla_speed,position_drift,stable_seconds)) and
               abs(ros_speed)<.1 and abs(carla_speed)<.1 and 0<=position_drift<=.05 and stable_seconds>=2.)
        inside_stop_area=(inside_selected_rightmost_lane if self.stop_strategy=='RIGHTMOST_LANE_STOP' else inside_selected_shoulder)
        if self.state==WeatherState.DRIVING and not inside_stop_area:valid=False
        if not valid:return False
        self.state=WeatherState.HOLD;self.hold_confirmed=True
        self.emit('WEATHER_HOLD_CONFIRMED',in_shoulder=inside_selected_shoulder,stop_strategy=self.stop_strategy)
        return True

    def recover(self, evidence, *, now, pending_requests, coordinator_hold, epoch):
        if not self.weather_owned or self.state not in (WeatherState.HOLD,WeatherState.RECOVERY):return False
        self.state=WeatherState.RECOVERY
        if (self.rain or self.dry_since is None or now-self.dry_since<self.recovery_seconds or
                not self.hold_confirmed or pending_requests or not coordinator_hold or epoch!=self.epoch or
                evidence.goal_pose!=self.destination or
                not evidence.valid(self.context,now)):return False
        self.route_uuid=evidence.route_uuid;self.state=WeatherState.RESUMING
        self.emit('REQUEST_WEATHER_RESUME',destination=self.destination,route_uuid=self.route_uuid)
        return True

    def resume_result(self, *, context, epoch, success, server_autonomous, pending_requests):
        if context!=self.context or epoch!=self.epoch or self.state!=WeatherState.RESUMING:return False
        if pending_requests:return False
        if not success or not server_autonomous or self.rain:
            self.fallback('RESUME_NOT_CONFIRMED');return False
        self.state=WeatherState.NORMAL;self.weather_owned=False;self.hold_confirmed=False
        return True

    def user_stop(self, *, epoch):
        self.epoch=epoch;self.generation+=1;self.weather_owned=False;self.hold_confirmed=False
        self.state=WeatherState.USER_HOLD
        self.emit('USER_STOP')

    def new_mission(self, mission_id, destination, *, epoch):
        # Changes revoke weather ownership; do not start a new passenger mission.
        if not mission_id or len(destination)!=3 or not all(math.isfinite(v) for v in destination):raise ValueError('invalid mission')
        self.user_stop(epoch=epoch);self.mission_id=mission_id;self.destination=tuple(destination)

    def normal_drive_allowed(self):
        return self.state==WeatherState.NORMAL and not self.rain and not self.weather_owned
