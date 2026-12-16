"""Passenger events and independent HOLD gates in the existing Coordinator journal.

No ROS/vehicle control. The executor supplies native-route/scene/physical evidence;
only mode_command/Coordinator may send Drive. Unknown epochs cancel automatic work.
"""
import json, math, uuid

class PassengerWorkflow:
    def __init__(self, coordinator): self.co=coordinator;self.owner=None
    def snapshot(self): return self.co.snapshot().get('passenger_mission', {})
    def _check(self,s,epoch):
        m=s.get('passenger_mission',{})
        if s['epoch']!=epoch or m.get('epoch')!=epoch or self.owner!=(m.get('mission_id'),m.get('request_id')): raise RuntimeError('STOP/new command superseded passenger mission')
        return m
    def request(self,data,*,expected_epoch=None):
        required=('mission_id','request_id','request_type','target_pose')
        if any(not data.get(k) for k in required) or data['request_type'] not in ('PICKUP','DROPOFF'):raise ValueError('invalid passenger request')
        for key in ('target_pose','next_destination'):
            p=data.get(key)
            if p is not None and (len(p)!=3 or not all(math.isfinite(v) for v in p)):raise ValueError('finite map x,y,yaw required')
        with self.co.locked() as s:
            if expected_epoch is not None and s['epoch']!=expected_epoch:raise RuntimeError('user STOP/new command superseded Call HOLD')
            if s.get('route_ownership',{}).get('pending'):raise RuntimeError('unresolved common Route request')
            old=s.get('passenger_mission',{})
            if old.get('request_id')==data['request_id']:
                if old['request']!=data:raise ValueError('request_id payload conflict')
                self.owner=(old['mission_id'],old['request_id']);return dict(old)
            if data['request_id'] in s.get('passenger_seen_requests',{}):
                raise ValueError('historical request_id cannot restart an old mission')
            if s['state']!='HOLD' or not s['confirmed'] or s['pending'] or s.get('weather_route_pending') or s.get('passenger_route_pending'):raise RuntimeError('settled physical HOLD required')
            if old and old.get('phase') not in ('COMPLETED','CANCELLED'):raise RuntimeError('passenger mission already active')
            if s.get('drive_inhibit') and s['drive_inhibit'].get('owner')!='passenger':raise RuntimeError('another HOLD owner')
            if s.get('weather_mission',{}).get('phase') not in (None,'COMPLETED','CANCELLED'):raise RuntimeError('weather mission active')
            s['epoch']+=1
            m=dict(mission_id=data['mission_id'],request_id=data['request_id'],request=dict(data),epoch=s['epoch'],phase='PLANNING',request_generation=data.get('request_generation',0),holds=['PLANNING'],events={},weather_clear=False)
            history=s.setdefault('passenger_seen_requests',{})
            if old.get('request_id'):history[old['request_id']]={'mission_id':old['mission_id']}
            history[data['request_id']]={'mission_id':data['mission_id']}
            s['passenger_mission']=m;s['drive_inhibit']={'owner':'passenger','mission_id':m['mission_id'],'reason':'passenger planning/HOLD'}
            from route_ownership import claim_passenger_locked
            claim_passenger_locked(self.co,s,m['mission_id'],m.get('request_generation',0))
            self.co.write(s);self.owner=(m['mission_id'],m['request_id']);return dict(m)
    def weather(self, clear, *, fresh=True):
        with self.co.locked() as s:
            m=s.get('passenger_mission',{})
            if self.owner!=(m.get('mission_id'),m.get('request_id')) or not m or m['phase'] in ('COMPLETED','CANCELLED'):return
            m['weather_clear']=bool(clear and fresh)
            holds=set(m['holds'])
            if clear and fresh:holds.discard('WEATHER')
            else:
                holds.add('WEATHER');s['drive_inhibit']={'owner':'passenger','mission_id':m['mission_id'],'reason':'passenger WEATHER_HOLD'}
            m['holds']=sorted(holds);self.co.write(s)
    def route(self,send,epoch,*,request=None,action='set'):
        if action not in ('set','clear'):raise ValueError('INVALID_PASSENGER_ROUTE_ACTION')
        with self.co.locked() as s:
            m=self._check(s,epoch)
            if s['pending'] or s.get('passenger_route_pending') or s.get('weather_route_pending') or s['state']!='HOLD' or not s['confirmed']:raise RuntimeError('route requires settled HOLD')
            if m['phase'] not in ('PLANNING','DEPARTURE_PLANNING'):raise RuntimeError('route not requested')
            token=uuid.uuid4().hex;s['passenger_route_pending']={'id':token,'epoch':epoch};self.co.write(s)
            from route_ownership import send_route
            return token,send_route(self.co,'passenger',send,state=s,mission_id=m['mission_id'],
                                    generation=m.get('request_generation',0),action=action,goal=getattr(request,'goal_pose',m['request']['target_pose']),request=request,legacy_pending=('passenger_route_pending',token))
    def route_done(self,token,epoch,success):
        with self.co.locked() as s:
            if s.get('passenger_route_pending',{}).get('id')!=token:raise RuntimeError('unknown route reply')
            del s['passenger_route_pending'];self.co.write(s);self._check(s,epoch)
            return bool(success)
    def departure_ready(self,epoch):
        with self.co.locked() as s:
            m=self._check(s,epoch)
            if m['phase']!='WAITING_DEPARTURE' or m['holds'] or not m['weather_clear'] or not m['request'].get('next_destination'):return False
            if s['state']!='HOLD' or not s['confirmed'] or s['pending']:return False
            m['phase']='DEPARTURE_PLANNING';self.co.write(s);return True
    def release_admitted_drive(self,previous_epoch,receipt):
        """Only the formal verifier's exact STOP pair may advance this epoch."""
        if receipt.get('passenger_scenario',{}).get('kind')=='pickup-approach':
            from coordinator_deployment import verify_permit
            if not verify_permit(self.co.directory,previous_epoch):raise RuntimeError('current formal admission receipt required')
            stored=json.loads((self.co.directory/'mode-deployment-validation.json').read_text())
            if stored!=receipt:raise RuntimeError('formal pickup receipt changed')
            with self.co.locked()as s:
                m=self._check(s,previous_epoch);lease=s.get('route_ownership',{}).get('lease')or{}
                if (receipt.get('epoch')!=previous_epoch or receipt.get('hold_policy')!='CURRENT_OWNED_HOLD'or
                    receipt['passenger_scenario'].get('mission_id')!=m['mission_id']or receipt['passenger_scenario'].get('request_id')!=m['request_id']or
                    bytes(receipt.get('route_uuid',[])).hex()!=m.get('route_uuid')or
                    m.get('flow')!='PICKUP_APPROACH_ONLY'or m.get('phase')!='PLANNING'or m.get('holds')!=['PLANNING']or not m.get('weather_clear')or
                    s['state']!='HOLD'or not s['confirmed']or not s['last_stop_ok']or s['pending']or s.get('passenger_route_pending')or
                    lease.get('phase')!='ACTIVE'or lease.get('family')!='passenger'or lease.get('mission_id')!=m['mission_id']or s.get('route_ownership',{}).get('pending')):raise RuntimeError('pickup admission epoch/route/ownership superseded')
                inhibit=s.get('drive_inhibit',{})
                if inhibit.get('owner')!='passenger'or inhibit.get('mission_id')!=m['mission_id']:raise RuntimeError('pickup HOLD owner changed')
                del s['drive_inhibit'];m.update(phase='PICKUP_MOVING',holds=[]);self.co.write(s);return previous_epoch
        with self.co.locked() as s:
            m=s['passenger_mission'];scope=receipt.get('passenger_scenario',{})
            if s['epoch']!=previous_epoch+2 or m['epoch']!=previous_epoch or receipt['epoch']!=s['epoch']:raise RuntimeError('concurrent STOP during admission')
            if self.owner!=(m.get('mission_id'),m.get('request_id')) or scope.get('mission_id')!=m['mission_id'] or scope.get('request_id')!=m['request_id']:raise RuntimeError('wrong admitted passenger mission')
            kind='pickup' if m['phase']=='PLANNING' else 'departure'
            expected=['PLANNING'] if kind=='pickup' else []
            if m['phase'] not in ('PLANNING','DEPARTURE_PLANNING') or scope.get('kind')!=kind or m['holds']!=expected or not m['weather_clear']:raise RuntimeError('passenger/weather HOLD forbids Drive')
            if s['pending'] or s.get('passenger_route_pending') or s.get('weather_route_pending') or s['state']!='HOLD' or not s['confirmed']:raise RuntimeError('admission not settled')
            inhibit=s.get('drive_inhibit',{})
            if inhibit.get('owner')!='passenger' or inhibit.get('mission_id')!=m['mission_id']:raise RuntimeError('HOLD ownership changed')
            del s['drive_inhibit'];m.update(epoch=s['epoch'],phase='PICKUP_MOVING' if kind=='pickup' else 'DEPARTING',holds=[]);self.co.write(s);return s['epoch']
    def stop_sent(self,old_epoch,new_epoch):
        with self.co.locked() as s:
            m=s['passenger_mission']
            if m['epoch']!=old_epoch or s['epoch']!=new_epoch or new_epoch!=old_epoch+1:raise RuntimeError('concurrent STOP')
            m['epoch']=new_epoch;self.co.write(s)
    def adopt_arrival_stop(self,epoch,stationary_in_goal):
        with self.co.locked() as s:
            m=s['passenger_mission'];source=s.get('last_stop_source',{})
            if not stationary_in_goal or s['epoch']!=epoch+1 or m['epoch']!=epoch or source.get('epoch')!=s['epoch'] or source.get('source') not in ('route_arrival','hold_supervisor') or s['state'] not in ('HOLD','STOPPING'):raise RuntimeError('user/unknown STOP; automatic departure cancelled')
            m['epoch']=s['epoch'];self.co.write(s);return s['epoch']
    def arrived(self,epoch,*,physical_confirmed,inside_shoulder,inside_rightmost=False):
        with self.co.locked() as s:
            m=self._check(s,epoch)
            if not physical_confirmed or not (inside_shoulder or inside_rightmost) or s['state']!='HOLD' or not s['confirmed'] or s['pending'] or s.get('passenger_route_pending'):raise RuntimeError('physical passenger stop not proven')
            if m['phase']!='PICKUP_MOVING':raise RuntimeError('unexpected arrival')
            m['stop_strategy']='SHOULDER_STOP' if inside_shoulder else 'RIGHTMOST_LANE_STOP'
            h='BOARDING' if m['request']['request_type']=='PICKUP' else 'ALIGHTING'
            m.update(phase=h+'_HOLD',holds=sorted(set(m['holds'])|{h}))
            s['drive_inhibit']={'owner':'passenger','mission_id':m['mission_id'],'reason':h+'_HOLD'};self.co.write(s)
    def completion_event(self,event,epoch):
        with self.co.locked() as s:
            m=self._check(s,epoch)
            if event.get('mission_id')!=m['mission_id'] or event.get('request_id')!=m['request_id'] or not event.get('event_id'):raise ValueError('wrong event identity')
            key=event['event_id'];payload=json.dumps(event,sort_keys=True)
            if key in m['events']:
                if m['events'][key]!=payload:raise ValueError('event_id payload conflict')
                return 'DUPLICATE'
            h='BOARDING' if event.get('event')=='BOARDING_COMPLETE' else 'ALIGHTING' if event.get('event')=='ALIGHTING_COMPLETE' else None
            if h is None or m['phase']!=h+'_HOLD' or h not in m['holds']:raise RuntimeError('completion outside passenger HOLD')
            m['events'][key]=payload;m['holds'].remove(h)
            m['phase']='WAITING_DEPARTURE' if h=='BOARDING' else 'COMPLETED'
            self.co.write(s);return 'ACCEPTED'
    def close(self,completed=False,*,keep_hold=False):
        with self.co.locked() as s:
            m=s.get('passenger_mission',{})
            if not m or self.owner!=(m.get('mission_id'),m.get('request_id')):return
            settled=s['state']=='HOLD' and s['confirmed'] and not s['pending'] and not s.get('passenger_route_pending') and not s.get('weather_route_pending')
            m.update(phase='COMPLETED' if completed and settled else 'CANCELLED',holds=[] if completed and settled else ['USER_STOP'],automatic_departure_eligible=False)
            if completed and settled and keep_hold:
                m['holds']=['FINAL_HOLD'];s['drive_inhibit']={'owner':'passenger','mission_id':m['mission_id'],'reason':'PASSENGER_DROPOFF_COMPLETE_HOLD'}
                self.co.write(s);return
            if settled and s.get('drive_inhibit',{}).get('owner')=='passenger':del s['drive_inhibit']
            self.co.write(s)
            from route_ownership import RouteOwnership
            lease=s.get('route_ownership',{}).get('lease') or {}
            if settled and not s.get('route_ownership',{}).get('pending') and lease.get('family')=='passenger' and lease.get('mission_id')==m['mission_id']:
                RouteOwnership(self.co).release('passenger',m['mission_id'],state=s)
