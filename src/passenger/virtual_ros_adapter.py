"""Non-actuating ROS preparation port for the stationary virtual service.

This port deliberately cannot register ownership, send routes, or operate actors.
Selection is injected from VirtualMeetingPointSelector; no second mission FSM.
"""
import copy
import time
from .npc import validate_request


class VirtualRosPreparation:
    def __init__(self, *, enabled=False, selector=None, scope_provider=None, clock=time.monotonic):
        self.enabled = enabled
        self.selector = selector
        self.scope_provider = scope_provider
        self.clock = clock
        self.request = None
        self.context = None
        self.seen = {}
        self.generation = 0
        self.reason = 'PASSENGER_DEFAULT_OFF' if not enabled else 'WAITING_REQUEST'

    def receive(self, data, context):
        if not self.enabled:
            return self.status()
        validate_request(data)
        key = data['request_id']
        if key in self.seen:
            if self.seen[key] != data:
                raise ValueError('REQUEST_ID_PAYLOAD_CONFLICT')
            return self.status()
        if self.request is not None:
            raise ValueError('PASSENGER_REQUEST_ALREADY_ACTIVE')
        self.generation += 1
        self.request = copy.deepcopy(data)
        self.seen[key] = copy.deepcopy(data)
        self.context = copy.deepcopy(context)
        self.reason = 'RECEIVED_PREPARATION_ONLY'
        return self.status()

    def invalidate(self, context, reason='USER_STOP_WEATHER_OR_GOAL_CHANGED'):
        if self.request is not None and context != self.context:
            self.cancel(self.request['request_id'], reason)
        return self.status()

    def cancel(self, request_id, reason='USER_CANCELLED'):
        if self.request and self.request['request_id'] == request_id:
            self.generation += 1
            self.request = None
            self.reason = reason
        return self.status()

    def prepare(self, kind='PICKUP'):
        if not self.enabled or not self.request:
            return self.status()
        if kind not in ('PICKUP', 'DROPOFF'):
            raise ValueError('INVALID_VIRTUAL_LEG')
        if self.selector is None or self.scope_provider is None:
            return dict(self.status(), reason='BOUND_NATIVE_PROVIDERS_AND_PASSENGER_OWNERSHIP_REQUIRED')
        generation = self.generation
        scope = self.scope_provider()
        p = self.request['pickup' if kind == 'PICKUP' else 'dropoff']
        selection = self.selector.select(tuple(p[k] for k in ('x', 'y', 'z')), scope, kind=kind)
        if generation != self.generation or scope != self.scope_provider():
            return dict(self.status(), reason='STALE_SELECTION_DISCARDED')
        return dict(self.status(), selection=selection.as_dict())

    def status(self):
        return dict(state='DISABLED' if not self.enabled else 'PREPARATION_ONLY',
                    request=copy.deepcopy(self.request), generation=self.generation,
                    reason=self.reason, execution_authorized=False,
                    route_sent=False, npc_mutation=False, drive_sent=False)

    def preview_native_intent(self, service_intent, route_intent, goal_pose, stamp, lease, context):
        """Consume StationaryVirtualPassenger.prepare_route() output, no send.

        No service or NPC method is invoked here. Matching the proposed lease
        remains design-only until every production writer enforces it.
        """
        if not self.enabled or self.request is None:
            raise RuntimeError('NO_ENABLED_PASSENGER_REQUEST')
        from .route_contract import evaluate_route_contract, native_route_preview, native_goal_fingerprint
        scope=service_intent.get('scope',{})
        expected=(scope.get('session_id'),scope.get('epoch'),scope.get('mission_id'),
                  scope.get('request_generation'),scope.get('map_sha256'),scope.get('vehicle_sha256'))
        actual=(route_intent.session_id,route_intent.epoch,route_intent.mission_id,
                route_intent.generation,route_intent.map_sha256,route_intent.vehicle_sha256)
        if (scope.get('request_id')!=self.request['request_id'] or expected!=actual or
            route_intent.owner!='passenger' or service_intent.get('request_token')!=route_intent.token):
            raise RuntimeError('SERVICE_ROUTE_INTENT_SCOPE_MISMATCH')
        import math
        native_goal_fingerprint(goal_pose)
        pose=service_intent.get('stop_goal')
        q=goal_pose['orientation']; yaw=math.atan2(2*(q['w']*q['z']+q['x']*q['y']),1-2*(q['y']**2+q['z']**2))
        supplied=(goal_pose['position']['x'],goal_pose['position']['y'],goal_pose['position']['z'])
        if (not pose or math.dist(pose[:3],supplied)>1e-8 or
            abs((yaw-pose[3]+math.pi)%(2*math.pi)-math.pi)>1e-8):
            raise RuntimeError('NATIVE_GOAL_CHANGED_FROM_VALIDATED_STOP')
        contract=evaluate_route_contract(route_intent,lease,context)
        if contract['contract_check']!='MATCH':return dict(self.status(),contract=contract)
        return dict(self.status(),contract=contract,
                    native_request=native_route_preview(route_intent,goal_pose,stamp))

    def dispatch_native_intent(self, service, request, send, *, validate_current=None):
        """Explicit transport port, never invoked by the observation ROS node.

        Uses the existing service's pending plan; no second mission state machine.
        Live path/scene/permission providers remain mandatory and default missing.
        The returned Future is a response receipt, not an APPLIED Route proof.
        """
        if not self.enabled or not service.settings.enabled or self.request is None:
            raise RuntimeError('VIRTUAL_PASSENGER_DEFAULT_OFF')
        from route_ownership import RouteOwnership, claim_passenger_locked, send_route
        from .virtual_meeting_point_selection import SafetyCheck, CandidateBinding
        from .route_contract import native_goal_fingerprint
        from rosidl_runtime_py.convert import message_to_ordereddict
        import math,uuid
        with service.lock:
            scope=service.scope;plan=service.pending_plan
            if (scope is None or scope.request_id!=self.request['request_id'] or plan is None or
                service.phase not in ('PICKUP_ROUTE_PENDING','DROPOFF_ROUTE_PENDING')):
                raise RuntimeError('NO_CURRENT_SERVICE_ROUTE_INTENT')
            if list(request.uuid.uuid)!=list(uuid.UUID(service.pending_token).bytes) or request.header.frame_id!='map':
                raise RuntimeError('NATIVE_REQUEST_TOKEN_OR_FRAME_CHANGED')
            x,y,z,yaw=plan.candidate.rear_axle_pose
            expected=dict(position=dict(x=x,y=y,z=z),orientation=dict(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2)))
            if native_goal_fingerprint(message_to_ordereddict(request.goal_pose))!=native_goal_fingerprint(expected):
                raise RuntimeError('NATIVE_REQUEST_GOAL_CHANGED')
            plan.validate(service.settings)
            binding=CandidateBinding(scope,plan.kind,plan.candidate,plan.target_map)
            proof=validate_current(binding,request) if validate_current else None
            if not isinstance(proof,SafetyCheck) or proof.binding!=binding or proof.state!='PASS' or not proof.source or not proof.reason:
                raise RuntimeError('CURRENT_NATIVE_PATH_SCENE_PERMISSION_UNCONFIRMED')
            co=service.authority.co;guard=RouteOwnership(co);cfg=guard.settings()
            if cfg is None:raise RuntimeError('SHARED_ROUTE_FENCE_REQUIRED')
            if cfg['session_id']!=scope.session_id:raise RuntimeError('ROUTE_FENCE_SESSION_CHANGED')
            if (cfg['map_sha256'],cfg['vehicle_sha256'])!=(scope.map_sha256,scope.vehicle_sha256):
                raise RuntimeError('ROUTE_FENCE_MAP_OR_VEHICLE_SCOPE_CHANGED')
            with service.authority.locked(scope) as state:
                inhibit=state.get('drive_inhibit') or {}
                if inhibit.get('owner')!='passenger' or inhibit.get('mission_id')!=scope.mission_id:
                    raise RuntimeError('PASSENGER_PLANNING_HOLD_OWNERSHIP_REQUIRED')
                lease=state.get('route_ownership',{}).get('lease') or {}
                if not (lease.get('family')=='passenger' and lease.get('mission_id')==scope.mission_id and lease.get('phase')=='ACTIVE'):
                    claim_passenger_locked(co,state,scope.mission_id,scope.request_generation);co.write(state)
                return send_route(co,'passenger',send,state=state,mission_id=scope.mission_id,
                                  generation=scope.request_generation,goal=request.goal_pose,request=request)

    def preview_candidate_native(self,binding,preparation,**kwargs):
        """Pre-route geometry preview, separate from a fully validated stop plan.

        Native paths do not exist before Route submission. Never fabricate a
        VirtualStopPlan PASS to get around that ordering. This port cannot send.
        """
        if not self.enabled or self.request is None:raise RuntimeError('NO_ENABLED_PASSENGER_REQUEST')
        if binding.scope.request_id!=self.request['request_id']:raise RuntimeError('STALE_PASSENGER_CANDIDATE')
        target=self.request['pickup' if binding.kind=='PICKUP' else 'dropoff']
        if tuple(target[k] for k in ('x','y','z'))!=tuple(binding.target_map):
            raise RuntimeError('ORIGINAL_PASSENGER_TARGET_CHANGED')
        return preparation.preview(binding,**kwargs)

    def validate_candidate_native(self,intent,observation,preparation):
        """Candidate-specific receipt/path observation; never accepts a Route.

        Existing service.accept_route/authority and GUI admission remain separate.
        A cancelled or replaced RViz call cannot consume an old Native result.
        """
        if not self.enabled or self.request is None:raise RuntimeError('NO_ENABLED_PASSENGER_REQUEST')
        binding=intent.binding
        if binding.scope.request_id!=self.request['request_id']:raise RuntimeError('STALE_PASSENGER_CANDIDATE')
        target=self.request['pickup' if binding.kind=='PICKUP' else 'dropoff']
        if tuple(target[k]for k in ('x','y','z'))!=tuple(binding.target_map):raise RuntimeError('ORIGINAL_PASSENGER_TARGET_CHANGED')
        return preparation.validate_observation(intent,observation)
