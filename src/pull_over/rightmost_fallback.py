"""WEATHER-only extension after the existing current-pose shoulder selector.

This policy returns requests, never control commands. A missing teammate
executor requests the existing minimum-risk STOP, never fabricates completion.
"""
from .lane_change_adapter import LaneChangeAdapter
import math

class RightmostFallback:
    def __init__(self,detector,adapter=None):
        self.detector=detector;self.adapter=adapter or LaneChangeAdapter()

    def prepare(self,shoulder_result,*,purpose,request_id,mission_id,pose,speed,epoch,now,pose_observed_at,goal_validator=None,minimum_stop_distance=10.):
        if purpose not in ('WEATHER','WEATHER_MRM','PICKUP','DROPOFF','PASSENGER_PICKUP','PASSENGER_DROPOFF'):
            raise ValueError('INVALID_PURPOSE')
        if not request_id or not mission_id:raise ValueError('REQUEST_AND_MISSION_ID_REQUIRED')
        if shoulder_result.get('result')=='SHOULDER_PLAN_SELECTED':
            return dict(shoulder_result,stop_strategy='SHOULDER_STOP')
        if shoulder_result.get('result')!='NO_AVAILABLE_SHOULDER':raise ValueError('SHOULDER_SEARCH_NOT_COMPLETED')
        if purpose not in ('WEATHER','WEATHER_MRM'):
            return dict(shoulder_result,stop_strategy=None,fallback='DEFER_PASSENGER_REQUEST')
        if not 0<=now-pose_observed_at<1:raise ValueError('STALE_EGO_POSE')
        try:d=self.detector.detect(pose)
        except ValueError as error:
            return dict(result='RIGHTMOST_LANE_STOP',state='BLOCKED',reason=str(error),fallback='REQUEST_MINIMUM_RISK_STOP',execution_authorized=False)
        base=dict(result='RIGHTMOST_LANE_STOP',stop_strategy='RIGHTMOST_LANE_STOP',request_id=request_id,
                  mission_id=mission_id,epoch=epoch,execution_authorized=False,detection=d)
        if not d['already_rightmost']:
            if not d['all_changes_legal']:return dict(base,state='BLOCKED',reason='NO_LEGAL_RIGHT_LANE_CHANGE',fallback='REQUEST_MINIMUM_RISK_STOP')
            change=self.adapter.request(request_id,mission_id,d['target_lanelet'],epoch,now,current_lanelet=d['current_lanelet'])
            return dict(base,state=change['state'],lane_change=change,fallback='REQUEST_MINIMUM_RISK_STOP' if change['state']=='LANE_CHANGE_NOT_AVAILABLE' else 'AWAIT_LANE_CHANGE')
        # Search farther along the same ordinary lane when the nearest braking
        # goal is too close to a junction/crosswalk/stop line. The callback is a
        # current scene check, not authority to bypass native path validation.
        if not math.isfinite(minimum_stop_distance) or minimum_stop_distance<=0:raise ValueError("INVALID_MINIMUM_STOP_DISTANCE")
        attempts=[]
        for offset in (0.,2.,4.,6.,8.,10.):
            ahead=max(10.,minimum_stop_distance)+offset
            try:
                plan=self.detector.stop_goal(pose,speed,minimum_distance=ahead)
                scene=goal_validator(plan['goal_pose']) if goal_validator else None
                attempts.append(dict(minimum_distance=ahead,goal_pose=plan['goal_pose'],result='SCENE_VALID' if goal_validator else 'REQUIRES_SCENE_CHECK'))
                return dict(base,state='VALIDATE_STOP_ROUTE',plan=plan,lane_change_requested=False,goal_attempts=attempts,scene_evidence=scene)
            except ValueError as error:attempts.append(dict(minimum_distance=ahead,result='REJECTED',reason=str(error)))
        return dict(base,state='BLOCKED',reason='NO_SAFE_SAME_LANE_STOP_GOAL',goal_attempts=attempts,fallback='REQUEST_MINIMUM_RISK_STOP')
