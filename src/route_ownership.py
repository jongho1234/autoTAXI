"""Session-wide, opt-in Route transport fence using the existing Coordinator lock.

Absent session config = exact legacy transport. Never sends STOP/Drive. Unknown
sends survive exceptions/cancellation. External ROS clients are not controlled.
"""
import copy
import hashlib
import json
import uuid
import threading
import array
import math
import time
from pathlib import Path


class RouteOwnershipError(RuntimeError): pass


_BPP_MODIFIED_GOAL_TOPIC='/planning/scenario_planning/modified_goal'
_BPP_NODE_NAME='behavior_path_planner'
_BPP_NODE_NAMESPACE='/planning/scenario_planning/lane_driving/behavior_planning'
_PICKUP_GOAL_EVIDENCE_TIMEOUT_S=2.0


def _plain(value):
    if value is None or isinstance(value,(str,int,float,bool)):return value
    if isinstance(value,dict):return {str(k):_plain(v) for k,v in value.items()}
    if isinstance(value,(tuple,list,bytes,bytearray,array.array)):return [_plain(v) for v in value]
    if type(value).__module__.split('.')[0]=='numpy' and hasattr(value,'tolist'):
        return _plain(value.tolist())
    if hasattr(value,'get_fields_and_field_types'):
        return {k:_plain(getattr(value,k)) for k in value.get_fields_and_field_types()}
    raise TypeError('ROUTE_METADATA_MUST_BE_SERIALIZABLE')


def _digest(value):
    return hashlib.sha256(json.dumps(_plain(value),sort_keys=True,allow_nan=False,separators=(',',':')).encode()).hexdigest()


def publisher_gid_digest(message_info):
    try:
        gid=bytes(message_info.publisher_gid)
        return hashlib.sha256(gid).hexdigest() if gid and any(gid) else None
    except (AttributeError,TypeError,ValueError):return None


def _cancel_passenger(s,reason):
    m=s.get('passenger_mission',{})
    if m and m.get('phase') not in ('COMPLETED','CANCELLED'):
        m.update(phase='CANCELLED',holds=['USER_STOP'],automatic_departure_eligible=False,
                 route_ownership_reason=reason)
        # Preserve the existing inhibit and unresolved legacy route journals.


class RouteOwnership:
    def __init__(self,coordinator,*,directory=None):
        self.co=coordinator
        self.directory=Path(directory) if directory is not None else coordinator.directory
        if directory is not None and hasattr(coordinator,'directory') and self.directory.resolve()!=coordinator.directory.resolve():
            raise RouteOwnershipError('COORDINATOR_DIRECTORY_MISMATCH')

    def settings(self):
        path=self.directory/'route-ownership-config.json'
        armed=self.directory/'route-ownership.armed'
        if not path.exists():
            if armed.exists():raise RouteOwnershipError('ARMED_ROUTE_CONFIG_MISSING')
            return None
        try:
            cfg=json.loads(path.read_text())
            if not isinstance(cfg.get('enabled'),bool):raise ValueError('boolean enabled required')
            if not cfg['enabled']:
                if armed.exists():raise ValueError('use a new session to disable an armed fence')
                return None
            if cfg.get('schema_version')!=1 or not cfg.get('session_id'):raise ValueError('session configuration required')
            for key in ('map_sha256','vehicle_sha256'):
                if len(cfg.get(key,''))!=64 or any(c not in '0123456789abcdef' for c in cfg[key]):raise ValueError(key)
            cfg['fingerprint']=_digest(cfg)
            return cfg
        except (ValueError,TypeError,KeyError) as e:raise RouteOwnershipError('INVALID_ROUTE_OWNERSHIP_CONFIG: '+str(e)) from e

    def _journal(self,s,cfg):
        j=s.setdefault('route_ownership',dict(config=cfg['fingerprint'],session_id=cfg['session_id'],revision=0,pending=None,lease=None,history=[]))
        if j['config']!=cfg['fingerprint']:raise RouteOwnershipError('ROUTE_CONFIG_CHANGED_DURING_SESSION')
        (self.directory/'route-ownership.armed').write_text(cfg['fingerprint'])
        return j

    def send(self,owner,send,*,state=None,mission_id=None,generation=None,goal=None,action='set',request=None,source_uuid=None,expected_epoch=None,selected_goal_lanelet=None,pickup_context=None):
        cfg=self.settings()
        if cfg is None:
            if pickup_context is not None:raise RouteOwnershipError('PICKUP_REQUIRES_ROUTE_OWNERSHIP')
            return send()  # same Future, exceptions and callback ordering
        if state is None:
            with self.co.locked() as s:
                return self._send_locked(s,cfg,owner,send,mission_id,generation,goal,action,request,source_uuid,expected_epoch,selected_goal_lanelet,pickup_context)
        return self._send_locked(state,cfg,owner,send,mission_id,generation,goal,action,request,source_uuid,expected_epoch,selected_goal_lanelet,pickup_context)

    def _send_locked(self,s,cfg,owner,send,mission_id,generation,goal,action,request,source_uuid,expected_epoch,selected_goal_lanelet=None,pickup_context=None):
        if owner not in ('gui','dijkstra','weather','passenger','preferred'):raise RouteOwnershipError('UNKNOWN_ROUTE_WRITER')
        family='normal' if owner in ('gui','dijkstra','preferred') else owner
        j=self._journal(s,cfg)
        if expected_epoch is not None and s['epoch']!=expected_epoch:raise RouteOwnershipError('ROUTE_DISPATCH_EPOCH_CHANGED')
        if source_uuid is not None:
            source_uuid=[int(v) for v in source_uuid]
            if j.get('route_uuid') is not None and source_uuid!=j['route_uuid']:raise RouteOwnershipError('SOURCE_ROUTE_UUID_CHANGED')
            j['route_uuid']=source_uuid
        if j['pending']:raise RouteOwnershipError('UNRESOLVED_ROUTE_REQUEST')
        if s.get('pending'):raise RouteOwnershipError('MODE_COMMAND_PENDING')
        pickup=j.get('pickup') or {}
        initializing=pickup_context is not None and action in ('clear','set')
        if initializing:
            context=copy.deepcopy(pickup_context)
            if (owner!='passenger' or mission_id!=context.get('request_id') or
                generation!=context.get('generation') or expected_epoch!=s['epoch'] or
                context.get('epoch')!=s['epoch'] or s['state']!='HOLD' or
                not context.get('selected_goal') or context.get('selected_goal_lanelet') is None or
                not context.get('pickup_map')):
                raise RouteOwnershipError('PICKUP_INITIAL_CONTEXT_MISMATCH')
            if action=='set':
                # Lanelet IDs arrive as OSM strings or Native integers. Accept
                # only positive integer IDs; do not coerce floats/bools/bad text.
                ids=(selected_goal_lanelet,context['selected_goal_lanelet'])
                valid_ids=all((type(v) is int and v>0) or
                    (type(v) is str and v.isascii() and v.isdecimal() and int(v)>0)
                    for v in ids)
                if (not valid_ids or int(ids[0])!=int(ids[1]) or
                        _digest(goal)!=_digest(context['selected_goal'])):
                    raise RouteOwnershipError('PICKUP_SELECTED_GOAL_CHANGED')
            if pickup.get('phase')=='ACTIVE' and pickup.get('request_id')!=mission_id:
                raise RouteOwnershipError('OTHER_PICKUP_MISSION')
            if pickup.get('phase')!='ACTIVE':
                pickup=dict(context,phase='ACTIVE',active_uuid=None,transitions=[])
                j['pickup']=pickup
            elif any(pickup.get(k)!=context.get(k) for k in context):
                raise RouteOwnershipError('PICKUP_INITIAL_CONTEXT_CHANGED')
            # Keep the permission granted on the initial, context-validated
            # Pickup Route. Dijkstra may later update this same Route, but it
            # must not silently revoke Goal Planner's permission to adjust the
            # selected stop pose. This value is never supplied by a reroute
            # caller; it is captured only from the authorized initial set.
            if action=='set' and request is not None and hasattr(request,'option'):
                pickup['point_goal_modification_allowed']=bool(
                    request.option.allow_goal_modification)
        pickup_owned=pickup.get('phase')=='ACTIVE'
        if pickup_owned:
            if owner!='passenger':raise RouteOwnershipError('PICKUP_ROUTE_REQUIRES_PASSENGER_AUTHORITY')
            if (mission_id!=pickup['request_id'] or generation!=pickup['generation'] or
                s['epoch']!=pickup['epoch']):raise RouteOwnershipError('PICKUP_MISSION_OR_EPOCH_CHANGED')
            if action=='change':
                if (not pickup.get('active_uuid') or source_uuid!=pickup['active_uuid'] or
                    _digest(goal)!=_digest(pickup.get('native_goal')) or
                    selected_goal_lanelet!=pickup['selected_goal_lanelet']):
                    raise RouteOwnershipError('PICKUP_REROUTE_CONTEXT_MISMATCH')
            elif not initializing:raise RouteOwnershipError('PICKUP_ROUTE_ACTION_UNAUTHORIZED')
        weather=s.get('weather_mission',{})
        passenger=s.get('passenger_mission',{})
        if weather.get('phase') not in (None,'NORMAL_DRIVING','COMPLETED','CANCELLED') and family!='weather':
            raise RouteOwnershipError('WEATHER_ROUTE_HAS_PRIORITY')
        if passenger.get('phase') not in (None,'COMPLETED','CANCELLED') and family!='passenger':
            raise RouteOwnershipError('PASSENGER_ROUTE_OWNED')
        if family in ('passenger','weather'):
            m=(dict(mission_id=pickup['request_id'],epoch=pickup['epoch'],phase=pickup['phase']) if pickup_owned else passenger) if family=='passenger' else weather
            if not mission_id or m.get('mission_id')!=mission_id or (family=='passenger' and m.get('epoch')!=s['epoch']) or m.get('phase') in (None,'CANCELLED','COMPLETED'):
                raise RouteOwnershipError('MISSION_OR_STOP_EPOCH_CHANGED')
        if family=='passenger' and generation is not None and generation!=(pickup['generation'] if pickup_owned else passenger.get('request_generation',0)):
            raise RouteOwnershipError('PASSENGER_GENERATION_CHANGED')
        if family=='normal' and generation is not None:
            if 'normal_generation' in j and j['normal_generation']!=generation:
                raise RouteOwnershipError('NORMAL_GOAL_GENERATION_CHANGED')
            j.setdefault('normal_generation',generation)
        mission_id=mission_id or j.get('normal_mission','normal')
        generation=generation if generation is not None else j.get('normal_generation',0)
        lease=j['lease']
        weather_handoff=(family=='weather' and lease and lease['family']=='normal' and weather.get('normal_suspended') is True)
        if lease and lease['phase']=='ACTIVE' and not weather_handoff and (lease['family'],lease['mission_id'])!=(family,mission_id):
            raise RouteOwnershipError('OTHER_ROUTE_LEASE_OWNER')
        if lease and lease['phase']=='REVOKED' and family=='passenger' and not initializing:raise RouteOwnershipError('PASSENGER_LEASE_REVOKED')
        goal_hash=_digest(goal)
        from passenger.route_contract import RouteWriteIntent,evaluate_route_contract
        intent=RouteWriteIntent(cfg['session_id'],s['epoch'],
            'gui' if owner=='preferred' else owner,mission_id,generation,uuid.uuid4().hex,
            j.get('route_uuid',''),goal_hash,cfg['map_sha256'],cfg['vehicle_sha256'],
            'change' if action=='preferred' else action)
        proposal=dict(owner=intent.owner,session_id=intent.session_id,epoch=intent.epoch,
                      mission_id=mission_id,generation=generation,goal_fingerprint=goal_hash,phase='ACTIVE')
        contract=evaluate_route_contract(intent,proposal,dict(session_id=cfg['session_id'],epoch=s['epoch'],
                    route_uuid=j.get('route_uuid',''),map_sha256=cfg['map_sha256'],vehicle_sha256=cfg['vehicle_sha256']))
        if contract['contract_check']!='MATCH':raise RouteOwnershipError(contract['reason'])
        payload=_plain(request)
        if isinstance(payload,dict):
            payload=copy.deepcopy(payload);payload.pop('header',None);payload.pop('uuid',None)
        signature=_digest([family,mission_id,generation,action,j.get('route_uuid',''),goal_hash,payload])
        if any(h.get('signature')==signature and h.get('outcome')=='ACCEPTED' for h in j['history']):
            raise RouteOwnershipError('DUPLICATE_ACCEPTED_ROUTE_REQUEST')
        j['revision']+=1
        j['lease']=dict(family=family,mission_id=mission_id,generation=generation,epoch=s['epoch'],
                        phase='ACTIVE',revision=j['revision'],goal_fingerprint=goal_hash)
        expected=None
        if request is not None and hasattr(request,'uuid'):expected=[int(v) for v in request.uuid.uuid]
        if expected is not None and any(h.get('expected_uuid')==expected and h.get('outcome')=='ACCEPTED' for h in j['history']):
            raise RouteOwnershipError('DUPLICATE_NATIVE_ROUTE_UUID')
        token=uuid.uuid4().hex
        j['pending']=dict(token=token,epoch=s['epoch'],revision=j['revision'],owner=owner,
                          family=family,mission_id=mission_id,generation=generation,action=action,
                          source_uuid=j.get('route_uuid',''),goal_fingerprint=goal_hash,
                          expected_uuid=expected,signature=signature,outcome='UNKNOWN')
        if pickup_owned:
            j['pending']['pickup_request_id']=pickup['request_id']
            j['pending']['pickup_binding_hash']=_digest({k:pickup[k]for k in ('request_id','generation','epoch','pickup_map','selected_goal','selected_goal_lanelet')})
            j['pending']['selected_goal_lanelet']=pickup['selected_goal_lanelet']
            if request is not None and hasattr(request,'segments'):
                j['pending']['pickup_segments']=[dict(preferred=int(section.preferred.id),
                    primitives=sorted({int(section.preferred.id)}|{int(v.id)for v in section.alternatives}))for section in request.segments]
        segment_set = (request is not None and owner=='gui' and action=='set' and
                       type(request).__module__=='autoware_adapi_v1_msgs.srv._set_route')
        segment_change = (request is not None and owner=='dijkstra' and action=='change' and
                          type(request).__module__=='autoware_adapi_v1_msgs.srv._set_route')
        if segment_change:
            # Match the exact submitted corridor and timestamp. Native can
            # renormalize the goal quaternion when publishing a new UUID.
            j['pending']['normal_change_segments']=[
                dict(preferred=int(section.preferred.id),
                     primitives=sorted({int(section.preferred.id)}|{int(v.id) for v in section.alternatives}))
                for section in request.segments]
        if (request is not None and (type(request).__module__=='autoware_adapi_v1_msgs.srv._set_route_points' or segment_set or segment_change or (pickup_owned and hasattr(request,'goal'))) and
                (not request.option.allow_goal_modification or owner=='gui' or pickup_owned)):
            j['pending']['point_goal_modification_allowed']=bool(request.option.allow_goal_modification)
            j['pending']['point_goal_request']=_plain(goal)
            j['pending']['point_goal_stamp']=_plain(request.header.stamp)
            j['pending']['point_goal_frame']=request.header.frame_id
            if selected_goal_lanelet is not None:
                j['pending']['selected_goal_lanelet']=int(selected_goal_lanelet)
            if segment_set or segment_change:j['pending']['segment_goal_exact']=True
        self.co.write(s)  # before send: an exception remains durably uncertain
        future=send()
        return FencedRouteFuture(self,future,token)

    def result(self,token,raw):
        response=raw.result()  # exception/cancel: keep pending, never retry blindly
        if response is None or not hasattr(response,'status') or not hasattr(response.status,'success'):
            raise RouteOwnershipError('ROUTE_RESPONSE_SCHEMA_UNCONFIRMED')
        with self.co.locked() as s:
            j=s.get('route_ownership',{});p=j.get('pending');lease=j.get('lease') or {}
            if not p or p['token']!=token:raise RouteOwnershipError('UNKNOWN_ROUTE_RESPONSE_TOKEN')
            try:config_current=self.settings()['fingerprint']==j['config']
            except Exception:config_current=False
            mission_current=True
            if p['family'] in ('passenger','weather'):
                mission=(dict(mission_id=j['pickup']['request_id'],phase=j['pickup']['phase']) if p.get('pickup_request_id') else s.get(p['family']+'_mission',{}))
                mission_current=(mission.get('mission_id')==p['mission_id'] and
                                 mission.get('phase') not in (None,'CANCELLED','COMPLETED'))
            current=(mission_current and config_current and p['epoch']==s['epoch'] and lease.get('phase')=='ACTIVE' and
                     lease.get('revision')==p['revision'])
            if p.get('pickup_request_id'):current=current and self._pickup_current(s,p)
            record=dict(p,outcome='ACCEPTED' if response.status.success else 'REJECTED',current=current)
            if not current:
                record['stale_context']=dict(mission_current=mission_current,config_current=config_current,
                    request_epoch=p['epoch'],current_epoch=s['epoch'],lease=copy.deepcopy(lease))
            j['history']=(j['history']+[record])[-256:];j['pending']=None
            if current and response.status.success and not p.get('observed_uuid'):
                j['awaiting_route']=record
            elif current:j.pop('awaiting_route',None)
            if p.get('pickup_request_id') and current:
                if response.status.success and p.get('observed_uuid'):self._adopt_pickup(s,record)
                elif not response.status.success and p.get('observed_uuid'):
                    self.revoke_locked(s,'REJECTED_PICKUP_ROUTE_WAS_OBSERVED')
            self.co.write(s)
        if not current:
            response=copy.deepcopy(response);response.status.success=False
            response.status.message='STALE_ROUTE_RESPONSE_DISCARDED'
        return response

    def selection(self,reason,generation,*,invalidate_mode=True):
        if self.settings() is None:return
        # Existing mode-generation invalidation fences already-approved Drive
        # tickets too; it never declares physical HOLD or submits a mode call.
        if invalidate_mode:self.co.invalidate()
        with self.co.locked() as s:
            j=self._journal(s,self.settings());self.revoke_locked(s,reason)
            j['normal_mission']='gui-'+uuid.uuid4().hex;j['normal_generation']=generation
            self.co.write(s)

    @staticmethod
    def revoke_locked(s,reason):
        j=s.get('route_ownership')
        if not j:return
        if j.get('lease'):
            j['lease'].setdefault('first_revoke_reason',reason)
            j['lease']['phase']='REVOKED';j['lease']['reason']=reason
        j['revision']+=1;j.pop('awaiting_route',None)
        if j.get('pickup'):j['pickup']['phase']='CANCELLED';j['pickup']['cancel_reason']=reason
        _cancel_passenger(s,reason)

    def release(self,owner,mission_id,*,state=None):
        if self.settings() is None:return
        def apply(s):
            j=s.get('route_ownership',{});lease=j.get('lease') or {}
            if j.get('pending'):raise RouteOwnershipError('UNRESOLVED_ROUTE_CANNOT_RELEASE')
            if s.get('state')!='HOLD' or not s.get('confirmed') or s.get('pending'):
                raise RouteOwnershipError('RELEASE_REQUIRES_EXISTING_CONFIRMED_HOLD')
            if lease.get('family')!=owner or lease.get('mission_id')!=mission_id:
                raise RouteOwnershipError('RELEASE_OWNER_MISMATCH')
            j['lease']=None;j.pop('awaiting_route',None);self.co.write(s)
        if state is not None:return apply(state)
        with self.co.locked() as s:return apply(s)

    @staticmethod
    def _native_point_goal_identity(record,msg,cfg):
        if not record.get('point_goal_request') or not getattr(msg,'segments',None):return False
        try:
            stamp=record['point_goal_stamp'];sent=int(stamp['sec'])*1000000000+int(stamp['nanosec'])
            observed=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
            if record.get('point_goal_frame')!='map'or msg.header.frame_id!='map'or observed<sent:
                record['point_goal_identity_error']=dict(reason='FRAME_OR_REQUEST_STAMP_MISMATCH',
                    request_frame=record.get('point_goal_frame'),observed_frame=msg.header.frame_id,
                    request_stamp_ns=sent,observed_stamp_ns=observed)
                return False
            # Native normalizes quaternions, which can change their serialized
            # bits by a couple of ULPs without changing the requested Pose.
            # q and -q also encode the same rotation. Exact XYZ + this unit-
            # quaternion equivalence is the same pose identity as the
            # existing exact-digest branch; no map projection is involved.
            requested=record['point_goal_request'];actual=msg.goal_pose
            qa=[float(requested['orientation'][k])for k in ('x','y','z','w')]
            qb=[float(getattr(actual.orientation,k))for k in ('x','y','z','w')]
            if (all(math.isfinite(v)for v in qa+qb)
                    and all(math.isfinite(float(requested['position'][k]))for k in ('x','y','z'))
                    and all(float(requested['position'][k])==getattr(actual.position,k)for k in ('x','y','z'))
                    and abs(sum(v*v for v in qa)-1.)<1e-12 and abs(sum(v*v for v in qb)-1.)<1e-12
                    and any(all(abs(a-sign*b)<=2*max(math.ulp(a),math.ulp(b))for a,b in zip(qa,qb))
                            for sign in (1.,-1.))):
                return True
            if record.get('segment_goal_exact'):
                record['point_goal_identity_error']=dict(reason='SEGMENT_GOAL_POSE_MISMATCH')
                return False
            from route_goal_identity import native_height_identity
            last=msg.segments[-1]
            terminal={int(last.preferred_primitive.id)}
            matched=native_height_identity(record['point_goal_request'],msg.goal_pose,terminal,
                '/home/aw/autoware_map/Town03/lanelet2_map.osm',cfg['map_sha256'],
                allow_goal_modification=record.get('point_goal_modification_allowed',False),
                selected_goal_lanelet=record.get('selected_goal_lanelet'))
            if not matched:record['point_goal_identity_error']={'reason':'NATIVE_GOAL_IDENTITY_MISMATCH'}
            return matched
        except Exception as error:
            record['point_goal_identity_error']=dict(reason='NATIVE_GOAL_IDENTITY_UNAVAILABLE',
                exception_type=type(error).__name__,message=str(error))
            return False # missing geometry/unknown layers retain the fence

    @staticmethod
    def _pickup_current(s,record):
        j=s.get('route_ownership',{});m=j.get('pickup') or {};lease=j.get('lease') or {}
        return (m.get('phase')=='ACTIVE' and record.get('pickup_request_id')==m.get('request_id')
            and record.get('mission_id')==m.get('request_id') and record.get('generation')==m.get('generation')
            and record.get('epoch')==s['epoch']==m.get('epoch') and lease.get('phase')=='ACTIVE'
            and lease.get('family')=='passenger' and lease.get('mission_id')==m.get('request_id')
            and lease.get('revision')==record.get('revision') and lease.get('generation')==record.get('generation')
            and record.get('pickup_binding_hash')==_digest({k:m.get(k)for k in ('request_id','generation','epoch','pickup_map','selected_goal','selected_goal_lanelet')}))

    def pickup_reroute_authority(self,state,generation,source_uuid,goal):
        """Dijkstra delegates through the SAME final send fence, never GUI ownership."""
        j=state.get('route_ownership',{});m=j.get('pickup') or {}
        if m.get('phase')!='ACTIVE':return None
        if (m['generation']!=generation or m['epoch']!=state['epoch'] or
            list(source_uuid)!=m.get('active_uuid') or _digest(goal)!=_digest(m.get('native_goal'))):
            raise RouteOwnershipError('PICKUP_REROUTE_AUTHORITY_CHANGED')
        return dict(mission_id=m['request_id'],selected_goal_lanelet=m['selected_goal_lanelet'],
            point_goal_modification_allowed=bool(m.get('point_goal_modification_allowed',False)))

    @staticmethod
    def _adopt_pickup(s,record):
        j=s['route_ownership'];m=j['pickup'];new=record['observed_uuid'];old=m.get('active_uuid')
        if new==old:return
        m['transitions']=(m.get('transitions',[])+[dict(source_uuid=old,route_uuid=new,
            token=record['token'],generation=record['generation'],epoch=record['epoch'],adopted_at=time.time())])[-32:]
        m.update(active_uuid=new,native_goal=record['observed_goal'],native_segments=record['observed_segments'])
        if 'point_goal_modification_allowed' in record:
            m['point_goal_modification_allowed']=bool(record['point_goal_modification_allowed'])
        if record.get('observed_route_publisher_gid_sha256'):
            m['route_publisher_gid_sha256']=record['observed_route_publisher_gid_sha256']
        for entry in j['history']:
            if entry['token']==record['token']:entry.update(observed_uuid=new,observed_goal=record['observed_goal'],observed_segments=record['observed_segments'],pickup_adopted=True)
        j['route_uuid']=new
        record['pickup_adopted']=True

    @staticmethod
    def _verified_bpp_source(source):
        if not isinstance(source,dict):return False
        gid=source.get('publisher_gid_sha256','')
        return (source.get('topic')==_BPP_MODIFIED_GOAL_TOPIC and
            source.get('node_name')==_BPP_NODE_NAME and
            source.get('node_namespace','').rstrip('/')==_BPP_NODE_NAMESPACE and
            len(gid)==64 and all(c in '0123456789abcdef' for c in gid))

    @staticmethod
    def _modified_goal_matches_route(evidence,msg,sections,*,now=None):
        if not isinstance(evidence,dict) or now is None:now=time.monotonic()
        if not evidence:return False
        stamp=evidence.get('stamp') or {}
        return (0.0<=now-float(evidence.get('received_monotonic',-1))<=_PICKUP_GOAL_EVIDENCE_TIMEOUT_S and
            evidence.get('source_verified') is True and
            evidence.get('uuid')==[int(v) for v in msg.uuid.uuid] and
            evidence.get('frame_id')==msg.header.frame_id=='map' and
            stamp.get('sec')==msg.header.stamp.sec and
            stamp.get('nanosec')==msg.header.stamp.nanosec and
            evidence.get('pose_digest')==_digest(msg.goal_pose) and
            evidence.get('segments')==sections)

    @staticmethod
    def _modified_goal_matches_pending(evidence,pending,*,now=None):
        if not isinstance(evidence,dict) or not isinstance(pending,dict):return False
        now=time.monotonic() if now is None else now
        stamp=evidence.get('stamp') or {};route_stamp=pending.get('header_stamp') or {}
        return (0.0<=now-float(evidence.get('received_monotonic',-1))<=_PICKUP_GOAL_EVIDENCE_TIMEOUT_S and
            evidence.get('source_verified') is True and
            evidence.get('uuid')==pending.get('uuid') and
            evidence.get('frame_id')=='map' and pending.get('frame_id')=='map' and
            stamp==route_stamp and evidence.get('pose_digest')==pending.get('goal_fingerprint') and
            evidence.get('segments')==pending.get('sections'))

    @staticmethod
    def _adopt_modified_pickup_goal(s,j,m,msg,sections,evidence):
        previous=_digest(m.get('native_goal'))
        current=_digest(msg.goal_pose)
        m.update(native_goal=_plain(msg.goal_pose),native_segments=sections)
        m['last_modified_goal_adoption']=dict(
            route_uuid=[int(v) for v in msg.uuid.uuid],
            header_stamp=dict(sec=msg.header.stamp.sec,nanosec=msg.header.stamp.nanosec),
            previous_goal_fingerprint=previous,new_goal_fingerprint=current,
            planner_source=evidence.get('source'),
            adopted_at=time.time(),segments_unchanged=True)
        m.pop('pending_goal_change',None)
        m.pop('modified_goal_evidence',None)
        j['route_uuid']=[int(v) for v in msg.uuid.uuid]
        lease=j.get('lease') or {}
        if lease.get('phase')=='ACTIVE' and lease.get('family')=='passenger':
            lease['goal_fingerprint']=current

    def observe_modified_goal(self,msg,source):
        """Record only an exact, publisher-identified BPP goal for this pickup Route.

        The observation alone never changes a Route. A later same-UUID Route
        update is accepted only if UUID, header stamp, complete goal pose, and
        every Route segment match this evidence exactly.
        """
        if not self._verified_bpp_source(source):return 'UNTRUSTED_PUBLISHER'
        try:
            observed_uuid=[int(v) for v in msg.uuid.uuid]
            pose_digest=_digest(msg.pose)
            evidence=dict(uuid=observed_uuid,frame_id=msg.header.frame_id,
                stamp=dict(sec=int(msg.header.stamp.sec),nanosec=int(msg.header.stamp.nanosec)),
                pose=_plain(msg.pose),pose_digest=pose_digest,source_verified=True,
                source=dict(topic=source['topic'],node_name=source['node_name'],
                    node_namespace=source['node_namespace'],
                    publisher_gid_sha256=source['publisher_gid_sha256']),
                received_monotonic=time.monotonic())
        except (AttributeError,TypeError,ValueError):return 'INVALID_MODIFIED_GOAL'
        if msg.header.frame_id!='map':return 'UNEXPECTED_MODIFIED_GOAL_FRAME'
        cfg=self.settings()
        if cfg is None:return 'ROUTE_OWNERSHIP_DISABLED'
        with self.co.locked() as s:
            j=self._journal(s,cfg);m=j.get('pickup') or {}
            lease=j.get('lease') or {}
            if (m.get('phase')!='ACTIVE' or not m.get('point_goal_modification_allowed') or
                observed_uuid!=m.get('active_uuid') or
                lease.get('phase')!='ACTIVE' or lease.get('family')!='passenger' or
                lease.get('mission_id')!=m.get('request_id') or
                lease.get('generation')!=m.get('generation') or
                lease.get('epoch')!=s.get('epoch') or m.get('epoch')!=s.get('epoch')):
                return 'NO_ACTIVE_MODIFIABLE_PICKUP_ROUTE'
            evidence['segments']=copy.deepcopy(m.get('native_segments'))
            m['modified_goal_evidence']=evidence
            pending=m.get('pending_goal_change')
            result='STORED'
            if pending and self._modified_goal_matches_pending(evidence,pending):
                previous=_digest(m.get('native_goal'))
                m.update(native_goal=pending['goal'],native_segments=pending['sections'])
                m['last_modified_goal_adoption']=dict(
                    route_uuid=pending['uuid'],header_stamp=pending['header_stamp'],
                    previous_goal_fingerprint=previous,
                    new_goal_fingerprint=pending['goal_fingerprint'],
                    planner_source=evidence.get('source'),adopted_at=time.time(),
                    segments_unchanged=True)
                j['route_uuid']=pending['uuid']
                lease=j.get('lease') or {}
                if lease.get('phase')=='ACTIVE' and lease.get('family')=='passenger':
                    lease['goal_fingerprint']=pending['goal_fingerprint']
                m.pop('pending_goal_change',None);m.pop('modified_goal_evidence',None)
                result='ADOPTED_PENDING_ROUTE_GOAL'
            self.co.write(s)
            return result

    def expire_pending_pickup_goal_change(self,*,now=None):
        """Revoke an uncorrelated same-UUID goal mutation after a short DDS race window."""
        now=time.monotonic() if now is None else float(now)
        cfg=self.settings()
        if cfg is None:return 'ROUTE_OWNERSHIP_DISABLED'
        snapshot=self.co.snapshot()
        snapshot_pending=((snapshot.get('route_ownership',{}).get('pickup') or {})
                          .get('pending_goal_change'))
        if not snapshot_pending:return 'NO_PENDING_GOAL_CHANGE'
        if now-float(snapshot_pending.get('observed_monotonic',now))<_PICKUP_GOAL_EVIDENCE_TIMEOUT_S:
            return 'WAITING_FOR_VERIFIED_MODIFIED_GOAL'
        with self.co.locked() as s:
            j=self._journal(s,cfg);m=j.get('pickup') or {}
            pending=m.get('pending_goal_change')
            if not pending:return 'NO_PENDING_GOAL_CHANGE'
            if now-float(pending.get('observed_monotonic',now))<_PICKUP_GOAL_EVIDENCE_TIMEOUT_S:
                return 'WAITING_FOR_VERIFIED_MODIFIED_GOAL'
            j['last_rejected_observation']=dict(
                reason='ACTIVE_PICKUP_ROUTE_CONTENT_CHANGED',
                route_uuid=pending.get('uuid'),
                goal_fingerprint=pending.get('goal_fingerprint'),
                evidence='NO_MATCHING_VERIFIED_BPP_MODIFIED_GOAL',
                observed_at=pending.get('observed_wall'))
            m.pop('pending_goal_change',None)
            m.pop('modified_goal_evidence',None)
            self.revoke_locked(s,'ACTIVE_PICKUP_ROUTE_CONTENT_CHANGED')
            self.co.write(s)
            return 'REVOKED_UNVERIFIED_GOAL_CHANGE'

    def _early_goal_refinement(self,s,record,msg,new,sections):
        """Our own Route, already identified, whose Goal the planner nudged before the API reply.

        On the lane of the pickup itself the Goal Planner answers within 0.1 s.
        """
        if not (record and record.get('pickup_request_id') and record.get('observed_uuid')==new
                and record.get('point_goal_modification_allowed') is True
                and record.get('observed_segments')==sections and msg.header.frame_id=='map'
                and self._pickup_current(s,record)):return False
        return self._goal_nudged(record['point_goal_request'],msg.goal_pose)

    @staticmethod
    def _goal_nudged(asked,actual):
        """The planner only shifts the stop along the same shoulder (8 m window on tight bends)."""
        p,q=asked['position'],asked['orientation'];o=actual.orientation
        turn=2*math.acos(min(1.,abs(q['x']*o.x+q['y']*o.y+q['z']*o.z+q['w']*o.w)))
        return math.dist((p['x'],p['y']),(actual.position.x,actual.position.y))<=10. and turn<=math.radians(60)

    def _observe_pickup(self,s,msg,route_publisher_gid_sha256=None):
        j=s['route_ownership'];m=j.get('pickup') or {}
        record=j.get('pending') or j.get('awaiting_route')
        if not (m.get('phase')=='ACTIVE' or record and record.get('pickup_request_id')):return False
        new=[int(v)for v in msg.uuid.uuid];j['observed_native_uuid']=new
        sections=[dict(preferred=int(v.preferred_primitive.id),primitives=sorted({int(p.id)for p in v.primitives}))for v in msg.segments]
        if new==m.get('active_uuid'):
            goal_changed=_digest(msg.goal_pose)!=_digest(m.get('native_goal'))
            segments_changed=sections!=m.get('native_segments')
            if segments_changed:
                self.revoke_locked(s,'ACTIVE_PICKUP_ROUTE_CONTENT_CHANGED')
            elif (goal_changed and not route_publisher_gid_sha256 and m.get('point_goal_modification_allowed') is True
                    and m.get('selected_goal') and self._goal_nudged(m['selected_goal'],msg.goal_pose)):
                # rclpy on Jazzy delivers no publisher GID, so the evidence below can never
                # exist. UUID and segments are still ours; only the stop moved slightly.
                self._adopt_modified_pickup_goal(s,j,m,msg,sections,{})
            elif goal_changed:
                active_route_gid=m.get('route_publisher_gid_sha256')
                if (not route_publisher_gid_sha256 or not active_route_gid or
                        route_publisher_gid_sha256!=active_route_gid):
                    self.revoke_locked(s,'ACTIVE_PICKUP_ROUTE_CONTENT_CHANGED')
                    return True
                evidence=m.get('modified_goal_evidence')
                if (m.get('point_goal_modification_allowed') is True and
                        self._modified_goal_matches_route(evidence,msg,sections)):
                    self._adopt_modified_pickup_goal(s,j,m,msg,sections,evidence)
                elif m.get('point_goal_modification_allowed') is True:
                    pending=m.get('pending_goal_change')
                    fingerprint=_digest(msg.goal_pose)
                    if pending and (pending.get('uuid')!=new or
                            pending.get('goal_fingerprint')!=fingerprint or
                            pending.get('sections')!=sections):
                        self.revoke_locked(s,'ACTIVE_PICKUP_ROUTE_CONTENT_CHANGED')
                    elif not pending:
                        m.pop('modified_goal_evidence',None)
                        m['pending_goal_change']=dict(uuid=new,goal_fingerprint=fingerprint,
                            route_publisher_gid_sha256=route_publisher_gid_sha256,
                            frame_id=msg.header.frame_id,
                            header_stamp=dict(sec=msg.header.stamp.sec,nanosec=msg.header.stamp.nanosec),
                            goal=_plain(msg.goal_pose),sections=sections,
                            observed_monotonic=time.monotonic(),observed_wall=time.time())
                else:
                    self.revoke_locked(s,'ACTIVE_PICKUP_ROUTE_CONTENT_CHANGED')
            elif route_publisher_gid_sha256 and not m.get('route_publisher_gid_sha256'):
                # A previously approved UUID/content may have been adopted by
                # the Passenger callback before this observer received it.
                # Pin the first publisher only after the content is identical.
                m['route_publisher_gid_sha256']=route_publisher_gid_sha256
            return True
        if record and record.get('pickup_request_id') and record['action']=='clear':
            if not msg.segments and not any(new) and self._pickup_current(s,record):
                j['route_uuid']=new;return True
        if (record and record.get('pickup_request_id') and m.get('active_uuid') is None
                and new==record.get('source_uuid')):return True  # unchanged previous Route during initial replacement
        matched=False
        if record and record.get('pickup_request_id') and self._pickup_current(s,record):
            stamp=record.get('point_goal_stamp',{})
            exact_header=(msg.header.frame_id==record.get('point_goal_frame') and
                msg.header.stamp.sec==stamp.get('sec') and msg.header.stamp.nanosec==stamp.get('nanosec'))
            expected=record.get('pickup_segments')
            matched=(exact_header and bool(msg.segments) and
                all(v.preferred_primitive.primitive_type=='lane' and all(p.primitive_type=='lane'for p in v.primitives)for v in msg.segments) and
                (expected is None or expected==sections) and
                new!=record.get('source_uuid') and
                (not record.get('observed_uuid') or new==record['observed_uuid']) and
                self._native_point_goal_identity(record,msg,self.settings()))
            if record['action']=='change':matched=matched and record.get('source_uuid')==m.get('active_uuid')
            if (not matched and exact_header and bool(msg.segments) and new!=record.get('source_uuid')
                    and not record.get('observed_uuid') and (expected is None or expected==sections)
                    and all(p.primitive_type=='lane' for v in msg.segments for p in (v.preferred_primitive,*v.primitives))
                    and record['action']=='set' and record.get('point_goal_modification_allowed') is True):
                # Close to the pickup the planner can nudge the Goal before this depth-1 topic
                # shows the original. Our own request stamp still identifies the Route.
                matched=self._goal_nudged(record['point_goal_request'],msg.goal_pose)
                if matched:record.pop('point_goal_identity_error',None)
        if not matched and self._early_goal_refinement(s,record,msg,new,sections):matched=True
        if not matched:
            j['last_rejected_observation']=dict(route=_plain(msg),identity_error='UNAPPROVED_PICKUP_ROUTE')
            self.revoke_locked(s,'UNAPPROVED_PICKUP_ROUTE');return True
        record.update(observed_uuid=new,observed_goal=_plain(msg.goal_pose),observed_segments=sections)
        record['observed_route_publisher_gid_sha256']=route_publisher_gid_sha256
        if record.get('outcome')=='ACCEPTED' and record.get('current'):
            self._adopt_pickup(s,record);j.pop('awaiting_route',None)
        return True

    def pickup_route_status(self,request_id,generation,epoch,tracked,observed):
        with self.co.locked()as s:
            j=s.get('route_ownership',{});m=j.get('pickup') or {}
            if (m.get('phase')!='ACTIVE' or m.get('request_id')!=request_id or
                m.get('generation')!=generation or m.get('epoch')!=epoch or s['epoch']!=epoch):
                raise RouteOwnershipError('PICKUP_ROUTE_AUTHORITY_CHANGED')
            target=list(bytes.fromhex(observed));old=list(bytes.fromhex(tracked))
            if target==m.get('active_uuid'):
                for transition in m.get('transitions',[]):
                    if transition['source_uuid']==old and transition['epoch']==epoch and transition['generation']==generation:
                        old=transition['route_uuid']
                if old==target:return 'ADOPTED'
            pending=j.get('pending') or j.get('awaiting_route') or {}
            if (self._pickup_current(s,pending) and pending.get('source_uuid')==old and
                pending.get('observed_uuid')==target):return 'WAITING'
            raise RouteOwnershipError('Active Passenger Route UUID changed without approved Pickup request')

    def _normal_change_matches(self,record,msg,cfg,old_uuid):
        stamp=record['point_goal_stamp']
        sections=[
            dict(preferred=int(section.preferred_primitive.id),
                 primitives=sorted({int(v.id) for v in section.primitives}))
            for section in msg.segments]
        return (old_uuid==record.get('source_uuid')
                and msg.header.stamp.sec==stamp['sec']
                and msg.header.stamp.nanosec==stamp['nanosec']
                and sections==record['normal_change_segments']
                and all(section.preferred_primitive.primitive_type=='lane'
                        and all(v.primitive_type=='lane' for v in section.primitives)
                        for section in msg.segments)
                and self._native_point_goal_identity(record,msg,cfg))

    def observe_route(self,msg,route_publisher_gid_sha256=None):
        cfg=self.settings()
        if cfg is None:return
        with self.co.locked() as s:
            j=self._journal(s,cfg);new=[int(v) for v in msg.uuid.uuid]
            if self._observe_pickup(s,msg,route_publisher_gid_sha256):
                self.co.write(s);return
            old=j.get('route_uuid');j['route_uuid']=new
            if old!=new and j.get('lease'):
                record=j.get('pending') or j.get('awaiting_route')
                last=j['history'][-1] if j['history'] else {}
                clear_receipt=(record if record and record['action']=='clear' else last)
                clear_event=bool(hasattr(msg,'segments') and not msg.segments and not any(new) and
                    clear_receipt.get('action')=='clear' and clear_receipt.get('epoch')==s['epoch'] and
                    clear_receipt.get('mission_id')==j['lease']['mission_id'] and
                    clear_receipt.get('generation')==j['lease']['generation'] and
                    (clear_receipt is j.get('pending') or
                     (clear_receipt.get('outcome')=='ACCEPTED' and clear_receipt.get('current') is True)) and
                    clear_receipt.get('revision')<=j['lease']['revision'])
                own=bool(clear_event or (record and record['action']!='clear' and (
                    record.get('expected_uuid')==new or
                    (record.get('expected_uuid') is None and (_digest(msg.goal_pose)==record['goal_fingerprint']or self._native_point_goal_identity(record,msg,cfg))))))
                if record and 'normal_change_segments' in record:
                    lease=j['lease']
                    own=(lease.get('phase')=='ACTIVE' and record['epoch']==s['epoch']
                         and all(record.get(key)==lease.get(key)
                                 for key in ('epoch','mission_id','generation','revision'))
                         and self._normal_change_matches(record,msg,cfg,old))
                if not own:
                    # Keep the actual rejected observation: later STOP must not
                    # erase the evidence explaining a stale API acknowledgement.
                    try:observed_route=_plain(msg)
                    except TypeError:observed_route={'uuid':new,'snapshot_error':'ROUTE_METADATA_MUST_BE_SERIALIZABLE'}
                    j['last_rejected_observation']=dict(route=observed_route,previous_uuid=old,
                        epoch=s['epoch'],request_token=record.get('token') if record else None,
                        identity_error=copy.deepcopy((record or {}).get('point_goal_identity_error')))
                    self.revoke_locked(s,'UNEXPECTED_ROUTE_UUID_CHANGED')
                elif j.get('pending') and not clear_event:j['pending']['observed_uuid']=new
                elif not j.get('pending'):
                    accepted=j.pop('awaiting_route',None)
                    if accepted and not clear_event:
                        for receipt in reversed(j['history']):
                            if receipt['token']==accepted['token']:
                                receipt['observed_uuid']=new
                                break
            self.co.write(s)


class FencedRouteFuture:
    """Lazy completion fence avoids reentering an outer Coordinator send lock."""
    def __init__(self,guard,raw,token):self.guard=guard;self.raw=raw;self.token=token;self.resolved=False;self.value=None;self.lock=threading.Lock()
    def done(self):return self.raw.done()
    def result(self):
        if not self.raw.done():raise RouteOwnershipError('ROUTE_RESPONSE_NOT_READY')
        with self.lock:
            if not self.resolved:
                self.value=self.guard.result(self.token,self.raw);self.resolved=True
            return self.value
    def add_done_callback(self,callback):return self.raw.add_done_callback(lambda _:callback(self))
    def cancel(self):return False  # local cancellation cannot cancel a server send
    def __getattr__(self,key):return getattr(self.raw,key)


def send_route(coordinator,owner,send,*,directory=None,legacy_pending=None,**kwargs):
    entered=False
    def transport():
        nonlocal entered
        entered=True
        return send()
    try:return RouteOwnership(coordinator,directory=directory).send(owner,transport,**kwargs)
    except Exception:
        # Remove only OUR legacy intent when transport was provably not entered.
        # An exception from call_async remains uncertain and is never cleared.
        if not entered and legacy_pending is not None:
            state=kwargs.get('state');key,token=legacy_pending
            if state is not None and state.get(key,{}).get('id')==token:
                del state[key];coordinator.write(state)
        raise


def observe_routes(node,coordinator):
    # Subscribe only when explicitly enabled in this session; OFF adds nothing.
    guard=RouteOwnership(coordinator)
    if guard.settings() is None:return
    from autoware_planning_msgs.msg import LaneletRoute
    from rclpy.qos import QoSProfile,DurabilityPolicy
    def observe(msg,message_info):
        try:guard.observe_route(msg,publisher_gid_digest(message_info))
        except Exception as error:node.get_logger().error('Route ownership observation blocked: '+str(error))
    node.create_subscription(LaneletRoute,'/planning/mission_planning/route',observe,
                             QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))


def invalidate_stop_locked(coordinator,state,source):
    # STOP must always retain priority, including corrupt/missing feature config.
    if source in ('route_arrival','hold_supervisor'):return
    guard=RouteOwnership(coordinator)
    try:
        cfg=guard.settings()
        if cfg is None:return
        guard._journal(state,cfg)
        guard.revoke_locked(state,'WEATHER_STOP' if source=='weather_workflow' else 'USER_OR_UNVERIFIED_STOP')
    except Exception as error:
        guard.revoke_locked(state,'STOP_WITH_ROUTE_CONFIG_ERROR')
        state['route_ownership_stop_error']=str(error)


def claim_passenger_locked(coordinator,state,mission_id,generation=0):
    guard=RouteOwnership(coordinator);cfg=guard.settings()
    if cfg is None:return
    j=guard._journal(state,cfg);m=state.get('passenger_mission',{})
    if (j.get('pending') or state.get('pending') or state.get('state')!='HOLD' or
        state.get('confirmed') is not True or m.get('mission_id')!=mission_id or
        m.get('epoch')!=state.get('epoch') or m.get('phase') in (None,'CANCELLED','COMPLETED')):
        raise RouteOwnershipError('PASSENGER_HANDOFF_REQUIRES_SETTLED_OWNED_HOLD')
    old=j.get('lease') or {}
    if old.get('phase')=='ACTIVE' and old.get('family') not in ('normal','passenger'):
        raise RouteOwnershipError('OTHER_ACTIVE_ROUTE_OWNER')
    if old.get('family')=='passenger' and old.get('phase')=='ACTIVE' and old.get('mission_id')!=mission_id:
        raise RouteOwnershipError('OTHER_PASSENGER_MISSION')
    j['suspended_normal']=copy.deepcopy(old) if old.get('family')=='normal' else j.get('suspended_normal')
    j['revision']+=1
    j['lease']=dict(family='passenger',mission_id=mission_id,generation=generation,
                    epoch=state['epoch'],revision=j['revision'],phase='ACTIVE')
    # Caller persists this atomic handoff with its existing mission registration.
