"""Shared durable command boundary. All transports must send under this lock.

Unknown requests are never discarded on timeout or client death. Only a server
response resolves a request; STOP is confirmed after a subsequent stop response
and independent stable observations. Direct external ROS callers are not covered.
"""
import contextlib,fcntl,json,os,time,uuid
from pathlib import Path

class Coordinator:
    def __init__(self,directory):
        self.directory=Path(directory);self.directory.mkdir(parents=True,exist_ok=True)
        self.path=self.directory/'mode-coordinator.json'
    @contextlib.contextmanager
    def locked(self):
        with (self.directory/'mode-coordinator.lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX)
            if self.path.exists(): s=json.loads(self.path.read_text())
            else:s={'epoch':0,'state':'HOLD','confirmed':False,'pending':{},'final_stop':False,'last_stop_ok':False}
            yield s
    def write(self,s):
        tmp=self.path.with_suffix('.tmp')
        with tmp.open('w') as f:json.dump(s,f);f.flush();os.fsync(f.fileno())
        os.replace(tmp,self.path)
        fd=os.open(self.directory,os.O_DIRECTORY)
        try:os.fsync(fd)
        finally:os.close(fd)
    def snapshot(self):
        with self.locked() as s:return json.loads(json.dumps(s))
    def fail(self,reason):
        with self.locked() as s:
            s['epoch']+=1;s['state']='ERROR';s['confirmed']=False;s['error']=str(reason);self.write(s)
    def ticket(self):
        with self.locked() as s:return s['epoch']
    def inhibit_drive(self, reason, mission_id):
        """Revoke normal admission, preserving all unresolved server requests.

        This is NOT a physical stop or route cancellation. A weather executor
        must still replace the route safely or request STOP. No automatic
        release is implemented until weather execution deployment is validated.
        """
        if not reason or not mission_id:raise ValueError('reason and mission required')
        with self.locked() as s:
            s['epoch']+=1;s['confirmed']=False
            s['drive_inhibit']={'reason':reason,'mission_id':mission_id}
            self.write(s);return s['epoch']
    def invalidate(self):
        with self.locked() as s:
            if s['pending'] or s['state'] not in ('HOLD',):raise RuntimeError('mission change blocked by mode request/state')
            s['epoch']+=1;s['confirmed']=False;self.write(s)
    def submit(self,kind,send,ticket=None,explicit=False,source=None):
        """send must be a short nonblocking transport submission, never a wait."""
        with self.locked() as s:
            if kind=='drive':
                if source=='front_vehicle_response':
                    owner=s.get('last_stop_source') or {}
                    if owner.get('source')!=source or owner.get('epoch')!=s['epoch']:
                        raise RuntimeError('front-vehicle resume no longer owns STOP')
                if s.get('drive_inhibit') or ticket!=s['epoch'] or not explicit or s['state']!='HOLD' or not s['confirmed'] or s['pending'] or s.get('route_ownership',{}).get('pending'):
                    raise RuntimeError('Drive authorization stale, STOP pending, or HOLD unconfirmed')
                s['state']='DRIVE_PENDING';s['confirmed']=False;s['final_stop']=False;s['last_stop_ok']=False
            elif kind=='stop':
                # Automatic owners may fence their STOP against a concurrent
                # user/native STOP. Unfenced user STOP retains unconditional
                # priority and the existing submission behaviour.
                if ticket is not None and ticket!=s['epoch']:
                    raise RuntimeError('owned STOP epoch superseded before submission')
                s['epoch']+=1;s['state']='STOPPING';s['confirmed']=False;s['last_stop_ok']=False
                s['final_stop']=not s['pending']
                s['last_stop_source']={'epoch':s['epoch'],'source':source or 'user_or_unspecified'}
                if (self.directory/'route-ownership-config.json').exists() or (self.directory/'route-ownership.armed').exists():
                    import sys
                    source_root=str(Path(__file__).resolve().parents[2]/'src')
                    if source_root not in sys.path:sys.path.insert(0,source_root)
                    from route_ownership import invalidate_stop_locked
                    invalidate_stop_locked(self,s,source)
            else:raise ValueError(kind)
            ident=uuid.uuid4().hex;s['pending'][ident]={'kind':kind,'epoch':s['epoch']};self.write(s)
            # Atomic admission + submission wrt STOP and other processes.
            # If send throws, keep durable uncertainty; it may have sent already.
            future=send()
            return ident,future
    def complete(self,ident,success):
        with self.locked() as s:
            req=s['pending'].pop(ident,None)
            if req is None:raise RuntimeError('unknown completion')
            current=req['epoch']==s['epoch']
            if req['kind']=='drive':
                if current and s['state']=='DRIVE_PENDING':s['state']='DRIVING' if success else 'HOLD'
                else:s['final_stop']=False;s['last_stop_ok']=False
            elif current and success:s['last_stop_ok']=True
            self.write(s)
            return current and success
    def confirm_hold(self,stable,*,expected_epoch=None):
        with self.locked() as s:
            if expected_epoch is not None and s['epoch']!=expected_epoch:return False
            if not stable or s['pending']:return False
            if s['state']=='STOPPING' and not(s['final_stop'] and s['last_stop_ok']):return False
            if s['state'] not in ('HOLD','STOPPING'):return False
            s['state']='HOLD';s['confirmed']=True;self.write(s);return True
