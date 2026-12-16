"""Transaction contract for a teammate executor, not a lane-change implementation.

Transport: existing project std_msgs/String JSON pattern. Absent executor is
explicitly unavailable. Completion alone never authorizes driving or stopping.
"""
import math

# Project-local draft endpoints, NOT an agreed teammate interface.
REQUEST_TOPIC='/project/pull_over/lane_change/request'
STATUS_TOPIC='/project/pull_over/lane_change/status'
CANCEL_TOPIC='/project/pull_over/lane_change/cancel'

class LaneChangeAdapter:
    def __init__(self, send=None, timeout=15.):
        self.send=send;self.timeout=timeout;self.pending=None;self.seen=set()

    def request(self,request_id,mission_id,target_lanelet,epoch,now,*,current_lanelet=None):
        if not request_id or not mission_id or not math.isfinite(now):raise ValueError('INVALID_LANE_CHANGE_REQUEST')
        if request_id in self.seen:raise ValueError('DUPLICATE_REQUEST')
        if self.pending:raise ValueError('REQUEST_ALREADY_PENDING')
        self.seen.add(request_id)
        request=dict(request_id=request_id,mission_id=mission_id,target_lanelet=int(target_lanelet),epoch=epoch,requested_at=now,current_lanelet=current_lanelet,direction='RIGHT',purpose='RIGHTMOST_LANE_STOP')
        if self.send is None:return dict(request,state='LANE_CHANGE_NOT_AVAILABLE',accepted=False,reason='TEAM_EXECUTOR_NOT_CONNECTED',execution_authorized=False)
        self.pending=dict(request,state='REQUESTED',accepted=False)
        try:self.send(request)
        except Exception:
            self.pending=None;raise
        return dict(self.pending)

    def update(self,event,*,epoch,now,pose,pose_observed_at,detector):
        p=self.pending
        if p is None:raise ValueError('NO_PENDING_REQUEST')
        if epoch!=p['epoch']:
            self.pending=None;return dict(p,state='CANCELLED',reason='STOP_OR_GENERATION_CHANGED')
        if not 0<=now-p['requested_at']<self.timeout:
            self.pending=None;return dict(p,state='FAILED',reason='TIMEOUT')
        if any(event.get(k)!=p[k] for k in ('request_id','mission_id','target_lanelet','epoch')):
            raise ValueError('STALE_OR_MISMATCHED_RESPONSE')
        state={'ACCEPTED':'REQUEST_ACCEPTED','EXECUTING':'IN_PROGRESS'}.get(event.get('state'),event.get('state'))
        if state not in ('REQUEST_ACCEPTED','IN_PROGRESS','COMPLETED','FAILED','REJECTED','CANCELLED'):raise ValueError('INVALID_STATE')
        if state in ('IN_PROGRESS','COMPLETED') and not p['accepted']:raise ValueError('COMPLETION_WITHOUT_ACCEPTANCE')
        if state=='COMPLETED':
            if not 0<=now-pose_observed_at<1 or not detector.arrived(pose,p['target_lanelet']):
                return dict(p,state='AWAITING_ACTUAL_TARGET_LANE',reason='POSE_NOT_CONFIRMED')
            self.pending=None;return dict(p,state='COMPLETED',actual_pose_confirmed=True,execution_authorized=False)
        p.update(state=state,accepted=state in ('REQUEST_ACCEPTED','IN_PROGRESS') or p['accepted'],reason=event.get('reason',''))
        if state in ('FAILED','REJECTED','CANCELLED'):self.pending=None
        return dict(p)

    def cancel(self,reason):
        p=self.pending;self.pending=None
        return dict(p,state='CANCELLED',reason=reason) if p else None
