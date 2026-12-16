"""Bounded weather transaction journal using the existing process lock.

Route sends are serialized with STOP, never masquerade as mode requests.
No retry or clearing of uncertain sends; stale results cannot authorize resume.
The moving route transaction does not revoke the already-admitted native motion
command: caller must enforce its short deadline and request common STOP on loss.
"""
import uuid

class WeatherTransactions:
    @staticmethod
    def _gui_stop_owned(state, epoch):
        source=state.get('last_stop_source',{})
        return (source.get('epoch')==epoch and
                (source.get('source')=='weather_workflow' or
                 (source.get('source') in ('route_arrival','hold_supervisor') and
                  state.get('weather_mission',{}).get('validated_arrival_stop_epoch')==epoch)))
    def __init__(self, coordinator, mission_id, destination):
        self.co=coordinator;self.mission_id=mission_id;self.destination=destination
    def start(self, epoch, *, preset_event=None):
        with self.co.locked() as s:
            if s['epoch']!=epoch or s['pending'] or s.get('weather_route_pending'):
                raise RuntimeError('unsettled command/route')
            mission = dict(mission_id=self.mission_id, destination=self.destination,
                           epoch=epoch, phase='NORMAL_DRIVING', normal_suspended=False)
            if preset_event:
                from passenger.weather_handoff import scope, settled, source_matches
                event = scope(s)
                if not (event.get('id') == preset_event and event.get('phase') == 'ARMED'
                        and event.get('epoch') == epoch and s.get('state') == 'DRIVING'
                        and settled(s) and source_matches(s, event['route_uuid'], event['generation'])):
                    raise RuntimeError('Onboard passenger weather grant is no longer current')
                event.update(phase='WEATHER', weather_mission=self.mission_id)
                mission['preset_event'] = preset_event
            s['weather_mission'] = mission
            self.co.write(s)
    def suspend(self, epoch):
        with self.co.locked() as s:
            self.check(s,epoch)
            if s['state']!='DRIVING' or s['pending']:raise RuntimeError('not settled normal Drive')
            s['weather_mission'].update(phase='WEATHER_PULL_OVER_PLANNING',normal_suspended=True)
            self.co.write(s)
    def check(self,s,epoch):
        m=s.get('weather_mission',{})
        if s['epoch']!=epoch or m.get('mission_id')!=self.mission_id or m.get('destination')!=self.destination:
            raise RuntimeError('STOP/new mission superseded weather transaction')
    def authorize_gui_recovery(self, epoch, *, weather_clear, simulation_advancing,
                               observations_fresh, route_valid, obstacles_clear):
        """Check recovery ownership without issuing a route or Drive command.

        A weather-owned STOP must have reached confirmed physical HOLD. A user
        STOP, passenger HOLD, pending request or stale observation fails closed.
        The caller must still regenerate the original Route and obtain a fresh
        Coordinator Drive admission; this check is not itself authorization to
        move the vehicle.
        """
        with self.co.locked() as s:
            self.check(s, epoch)
            mission = s['weather_mission']
            source = s.get('last_stop_source', {})
            if (mission.get('phase') != 'WEATHER_HOLD' or
                    not self._gui_stop_owned(s, epoch) or
                    s['state'] != 'HOLD' or not s['confirmed'] or s['pending'] or
                    s.get('weather_route_pending') or s.get('passenger_route_pending') or
                    s.get('drive_inhibit') or s.get('passenger_mission', {}).get('holds') or
                    not all((weather_clear, simulation_advancing, observations_fresh,
                             route_valid, obstacles_clear))):
                raise RuntimeError('weather recovery safety conditions not met')
            return {'mission_id': self.mission_id, 'destination': self.destination,
                    'epoch': epoch, 'route_regeneration_required': True}

    def gui_recovery_route(self, send, epoch, *, weather_clear, simulation_advancing,
                           observations_fresh, route_valid, obstacles_clear, request=None):
        """Journal one original-destination route request under the STOP lock.

        This submits no DRIVE. The caller must have checked a current route and
        scene, and must separately validate the returned route before departure.
        """
        with self.co.locked() as s:
            self.check(s, epoch)
            source = s.get('last_stop_source', {})
            if (s['weather_mission'].get('phase') != 'WEATHER_HOLD' or
                not self._gui_stop_owned(s, epoch) or
                s['state'] != 'HOLD' or not s['confirmed'] or s['pending'] or
                s.get('weather_route_pending') or s.get('passenger_route_pending') or
                s.get('drive_inhibit') or s.get('passenger_mission', {}).get('holds') or
                not all((weather_clear, simulation_advancing, observations_fresh,
                         route_valid, obstacles_clear))):
                raise RuntimeError('weather recovery safety conditions not met')
            token = uuid.uuid4().hex
            s['weather_route_pending'] = {'id': token, 'epoch': epoch,
                'goal': self.destination, 'resume': True}
            self.co.write(s)
            from route_ownership import send_route
            return token, send_route(self.co,'weather',send,state=s,mission_id=self.mission_id,
                                     generation=epoch,goal=getattr(request,'goal_pose',self.destination),request=request,legacy_pending=('weather_route_pending',token))
    def route(self,send,epoch,goal,resume=False,*,request=None):
        with self.co.locked() as s:
            self.check(s,epoch)
            if s['pending'] or s.get('weather_route_pending'):raise RuntimeError('request already pending')
            if resume and (s['state']!='HOLD' or not s['confirmed'] or goal!=self.destination):raise RuntimeError('resume must restore exact original goal in HOLD')
            if not resume and not s['weather_mission']['normal_suspended']:raise RuntimeError('normal mission not suspended')
            token=uuid.uuid4().hex
            s['weather_route_pending']={'id':token,'epoch':epoch,'goal':goal,'resume':resume}
            self.co.write(s)
            from route_ownership import send_route
            return token,send_route(self.co,'weather',send,state=s,mission_id=self.mission_id,
                                    generation=epoch,goal=getattr(request,'goal_pose',goal),request=request,legacy_pending=('weather_route_pending',token)) # durable uncertainty
    def route_done(self,token,epoch,success):
        with self.co.locked() as s:
            pending=s.get('weather_route_pending')
            if not pending or pending['id']!=token:raise RuntimeError('unknown route response')
            del s['weather_route_pending'];self.co.write(s)
            self.check(s,epoch)
            return bool(success)
    def clear_arrived_route(self,send,epoch):
        """ARRIVED -> UNSET prerequisite, only for this physically held mission.

        Preserve the passenger goal. Journal even a timed-out clear; no new
        Route or Drive may pass an unresolved clear response.
        """
        with self.co.locked() as s:
            self.check(s,epoch)
            if (s['state']!='HOLD' or not s['confirmed'] or s['pending'] or
                    s.get('weather_route_pending') or
                    s['weather_mission'].get('phase')!='WEATHER_HOLD'):
                raise RuntimeError('route clear requires settled WEATHER_HOLD')
            token=uuid.uuid4().hex
            s['weather_route_pending']={'id':token,'epoch':epoch,
                'operation':'clear_arrived','goal':self.destination,'resume':True}
            self.co.write(s)
            from route_ownership import send_route
            return token,send_route(self.co,'weather',send,state=s,mission_id=self.mission_id,
                                    generation=epoch,action='clear',legacy_pending=('weather_route_pending',token))
    def clear_shoulder_attempt(self, send, epoch, source_uuid):
        """Fence a confirmed current shoulder Route clear while physically held."""
        with self.co.locked() as state:
            self.check(state,epoch)
            mission=state['weather_mission']
            fence=state.get('route_ownership') or {}
            lease=fence.get('lease') or {}
            if (state['state']!='HOLD' or not state['confirmed'] or state['pending']
                or state.get('weather_route_pending') or state.get('drive_inhibit')
                or mission['phase']!='WEATHER_PULL_OVER_PLANNING'
                or not self._gui_stop_owned(state,epoch)
                or fence.get('pending') or fence.get('awaiting_route')
                or (fence and (fence.get('route_uuid')!=source_uuid
                    or lease.get('family')!='weather' or lease.get('mission_id')!=self.mission_id
                    or lease.get('phase')!='ACTIVE'))):
                raise RuntimeError('shoulder attempt clear requires current settled weather HOLD and Route')
            token=uuid.uuid4().hex
            state['weather_route_pending']=dict(id=token,epoch=epoch,operation='clear_shoulder_attempt')
            self.co.write(state)
            from route_ownership import send_route
            return token,send_route(self.co,'weather',send,state=state,mission_id=self.mission_id,
                generation=epoch,action='clear',source_uuid=source_uuid,
                legacy_pending=('weather_route_pending',token))

    def settle_interrupted_route(self, token, request_epoch, stopped_epoch, success):
        """Consume a KNOWN old response only in our newly confirmed weather STOP.

        Never clear an unresolved send and never let its response authorize Drive.
        """
        with self.co.locked() as s:
            self.check(s, stopped_epoch)
            pending=s.get('weather_route_pending')
            if (s['state']!='HOLD' or not s['confirmed'] or s['pending'] or
                not self._gui_stop_owned(s,stopped_epoch) or not pending or
                pending.get('id')!=token or pending.get('epoch')!=request_epoch or
                request_epoch>=stopped_epoch):
                raise RuntimeError('interrupted route response/STOP ownership unconfirmed')
            del s['weather_route_pending']
            s['weather_mission'].update(auto_resume_eligible=False,phase='RERAIN_STOPPED',
                interrupted_route_success=bool(success))
            self.co.write(s)

    def rearm_after_weather_stop(self, previous_mission, epoch):
        """New cycle identity, same destination; never adopt user/passenger STOP."""
        if self.mission_id==previous_mission:
            raise RuntimeError('repeated weather cycle requires a new mission identity')
        with self.co.locked() as s:
            old=s.get('weather_mission',{})
            if (s['epoch']!=epoch or old.get('mission_id')!=previous_mission or
                old.get('destination')!=self.destination or
                s['state']!='HOLD' or not s['confirmed'] or s['pending'] or
                s.get('weather_route_pending') or s.get('passenger_route_pending') or
                s.get('drive_inhibit') or s.get('passenger_mission',{}).get('holds') or
                not self._gui_stop_owned(s,epoch)):
                raise RuntimeError('new weather cycle requires owned confirmed STOP')
            s['weather_mission']={'mission_id':self.mission_id,'previous_mission_id':previous_mission,
                'destination':self.destination,'epoch':epoch,'phase':'WEATHER_PULL_OVER_PLANNING',
                'normal_suspended':True,'auto_resume_eligible':False}
            self.co.write(s)

    def finish(self,completed=False):
        """Close only our mission's automatic-resume eligibility after teardown."""
        with self.co.locked() as s:
            m=s.get('weather_mission',{})
            if m.get('mission_id')!=self.mission_id:return
            settled=s['state']=='HOLD' and s['confirmed'] and not s['pending'] and not s.get('weather_route_pending')
            m.update(phase='COMPLETED' if completed and settled else 'CANCELLED',auto_resume_eligible=False)
            event = s.get('preset_passenger_weather') or {}
            if (m.get('preset_event') and m['preset_event'] == event.get('id')
                    and (not completed or not settled) and event.get('phase') in ('WEATHER', 'RECOVERED')):
                event['phase'] = 'CANCELLED'
            self.co.write(s)
            from route_ownership import RouteOwnership
            lease=s.get('route_ownership',{}).get('lease') or {}
            if settled and not s.get('route_ownership',{}).get('pending') and lease.get('family')=='weather' and lease.get('mission_id')==self.mission_id:
                RouteOwnership(self.co).release('weather',self.mission_id,state=s)
    def bind_confirmed_passenger_stop(self, epoch):
        from passenger.weather_handoff import scope, weather_bound
        with self.co.locked() as state:
            source = state.get('last_stop_source', {})
            if (state['epoch'] != epoch or state['state'] != 'HOLD' or not state['confirmed']
                    or state['pending'] or source != {'epoch': epoch, 'source': 'weather_workflow'}
                    or not weather_bound(state, self.mission_id)):
                raise RuntimeError('weather-owned passenger STOP is not confirmed')
            scope(state)['epoch'] = epoch
            state['weather_mission']['epoch'] = epoch
            self.co.write(state)

    def arrival_stop_epoch(self, expected_epoch, current_route_matches):
        """Only adopt a single identified arrival/supervisor STOP.

        Never swallow an intervening user STOP, unknown epoch, mode send,
        route replacement or failed stop. All old Drive requests stay revoked.
        """
        with self.co.locked() as s:
            record=s.get('last_stop_source',{})
            if (not current_route_matches or s['epoch']!=expected_epoch+1 or
                    record.get('epoch')!=s['epoch'] or
                    record.get('source') not in ('route_arrival','hold_supervisor') or
                    s['state'] not in ('STOPPING','HOLD') or
                    s.get('weather_mission',{}).get('mission_id')!=self.mission_id):
                raise RuntimeError('user/unknown STOP cancels automatic weather resume')
            s['weather_mission']['epoch']=s['epoch']
            s['weather_mission']['validated_arrival_stop_epoch']=s['epoch']
            from passenger.weather_handoff import scope, weather_bound
            if weather_bound(s, self.mission_id):
                scope(s)['epoch'] = s['epoch']
            self.co.write(s)
            return s['epoch']


def validate_path(path,current_pose,map_path,kind):
    """Native current path with swept +0.15m body in native bounds AND map.

    Forward projection excludes planner's behind-ego points, not the initial
    car body. No extra area is invented at either end.
    """
    import math
    from .live_validation import polygons,yaw
    from .geometry import footprint,contained,valid_polygon
    from .geometry import distance
    area,shoulder=polygons(map_path,1647,10204921)
    native=[(p.x,p.y)for p in path.left_bound]+[(p.x,p.y)for p in reversed(path.right_bound)]
    if path.header.frame_id!='map' or not valid_polygon(native):raise ValueError('native bounds missing')
    pp=[(p.point.pose.position.x,p.point.pose.position.y,yaw(p.point.pose))for p in path.points]
    cur=(current_pose.position.x,current_pose.position.y,yaw(current_pose))
    if len(pp)<3:raise ValueError('native path empty')
    projections=[]
    for i,(a,b)in enumerate(zip(pp,pp[1:])):
        dx,dy=b[0]-a[0],b[1]-a[1];d=dx*dx+dy*dy
        t=max(0.,min(1.,((cur[0]-a[0])*dx+(cur[1]-a[1])*dy)/d))if d else 0.
        projections.append((distance(cur[:2],a[:2],b[:2]),i,t))
    error,i,f=min(projections)
    if error>.3:raise ValueError('native path not at current pose')
    samples=[cur];forward=[cur]+pp[i+1:]
    for a,b in zip(forward,forward[1:]):
        dy=(b[2]-a[2]+math.pi)%(2*math.pi)-math.pi
        count=max(1,math.ceil(math.dist(a[:2],b[:2])/.1),math.ceil(abs(dy)/math.radians(.5)))
        samples.extend(tuple(a[k]+(b[k]-a[k])*j/count for k in (0,1))+(a[2]+dy*j/count,)for j in range(count+1))
    for pos in samples:
        if not contained(footprint(*pos),area,True):raise ValueError('body outside road+shoulder')
        if not contained(footprint(*pos),native,True):raise ValueError('body outside native area')
    if kind=='pull_over' and not contained(footprint(*pp[-1]),shoulder,True):raise ValueError('final body not in shoulder')
    if kind in ('normal','resume') and contained(footprint(*pp[-1]),shoulder,True):raise ValueError('original road destination still in shoulder')
    return {'samples':len(samples),'final_pose':pp[-1],'initial_path_error_m':error,'native_and_map_pass':True},samples

def scene_clear(objects, path_xy):
    """Conservative path-envelope check, in addition to native collision checks.

    Entire vehicle circumscribed at rear axle (4.0164/.948 + .15 margins),
    object circumscribed footprint and an additional 1m uncertainty margin.
    Checks every predicted segment; no class/confidence/height exclusion.
    Unknown shape/trajectory is a rejection, never an empty-scene assertion.
    """
    import math
    from .geometry import distance,intersects
    if objects.get('header',{}).get('frame_id')!='map' or len(path_xy)<2:
        raise ValueError('map objects and native path required')
    vehicle_radius=math.hypot(4.0164+.15,.948+.15)
    details=[]
    for obj in objects.get('objects',[]):
        shape=obj['shape'];dims=shape['dimensions']
        if shape['type']==2:
            points=shape['footprint']['points']
            # This check uses a circumscribed disk, not polygon area. A line
            # hull with two vertices is still fully enclosed by max(norm(p));
            # rejecting it solely for zero area is unnecessary. Empty/zero-
            # extent/nonfinite shapes remain unknown and fail closed.
            if not points:raise ValueError('unknown empty polygon shape')
            if not all(math.isfinite(p['x']) and math.isfinite(p['y']) for p in points):
                raise ValueError('nonfinite polygon shape')
            radius=max(math.hypot(p['x'],p['y'])for p in points)
        else:
            if dims['x']<=0 or dims['y']<=0:raise ValueError('unknown object dimensions')
            radius=math.hypot(dims['x'],dims['y'])/2
        if not math.isfinite(radius) or radius<=0:raise ValueError('invalid object radius')
        kin=obj['kinematics'];pos=kin['initial_pose_with_covariance']['pose']['position'];tracks=[[(pos['x'],pos['y'])]]
        predicted=kin['predicted_paths']
        if not predicted:raise ValueError('object prediction unavailable')
        for pred in predicted:
            if not pred['path']:raise ValueError('empty predicted path')
            tracks.append([(p['position']['x'],p['position']['y'])for p in pred['path']])
        separation=math.inf
        for track in tracks:
            if not all(math.isfinite(v)for p in track for v in p):raise ValueError('invalid object prediction')
            if len(track)==1:track=track*2
            for a,b in zip(track,track[1:]):
                for c,d in zip(path_xy,path_xy[1:]):
                    dist=0. if intersects(a,b,c,d) else min(distance(a,c,d),distance(b,c,d),distance(c,a,b),distance(d,a,b))
                    separation=min(separation,dist)
        required=vehicle_radius+radius+1.
        details.append({'center':pos,'minimum_path_separation_m':separation,'required_m':required,'clear':separation>required,
                        'footprint_points':len(shape['footprint']['points']) if shape['type']==2 else None,'object_radius_m':radius})
    return all(d['clear']for d in details),details
