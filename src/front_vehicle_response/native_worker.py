"""Persistent isolated Native worker; parent can terminate a stuck native call."""
import json
import os
from pathlib import Path
import re
import select
import subprocess
import sys
import time


class NativeWorker:
    def __init__(self, map_path, root, config, log_path=None):
        self.root=Path(root)
        env=dict(os.environ)
        env['PYTHONPATH']=os.pathsep.join([str(self.root/'src'),str(self.root/'scripts/run'),
            '/interactive_logs/gui-weather-deps',env.get('PYTHONPATH','')])
        self.log=Path(log_path).open('a') if log_path else None
        self.process=subprocess.Popen([sys.executable,'-m','front_vehicle_response.native_worker',
            str(map_path),str(root),json.dumps(config)],stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,stderr=self.log or subprocess.DEVNULL,env=env)
        os.set_blocking(self.process.stdout.fileno(),False)
        self.buffer=b'';self.reply=None;self.busy=False;self.started=None

    def submit(self, snapshot):
        if self.busy:raise RuntimeError('native worker already busy')
        data=(json.dumps(snapshot,allow_nan=False)+'\n').encode()
        # Object snapshots are bounded by the adapter. A nonblocking write
        # cannot stall ROS on a full pipe; partial submission fails closed.
        os.set_blocking(self.process.stdin.fileno(),False)
        if len(data)>262144:raise RuntimeError('native input work budget exceeded')
        self.pending_input=data
        self.busy=True;self.reply=None;self.started=time.monotonic()
        self.done()  # Start sending immediately, before the next polling tick.
        return self

    def done(self):
        if self.reply is not None:return True
        if self.process.poll() is not None:raise RuntimeError('native worker exited')
        if self.pending_input:
            try:
                written=os.write(self.process.stdin.fileno(),self.pending_input)
                self.pending_input=self.pending_input[written:]
            except BlockingIOError:pass
        while select.select([self.process.stdout],[],[],0)[0]:
            chunk=os.read(self.process.stdout.fileno(),65536)
            if not chunk:break
            self.buffer+=chunk
            if len(self.buffer)>262144:raise RuntimeError('native reply too large')
            if b'\n' in self.buffer:
                row,self.buffer=self.buffer.split(b'\n',1)
                self.reply=json.loads(row);return True
        return False

    def result(self):
        if not self.done():raise RuntimeError('native result not ready')
        self.busy=False
        if self.reply.get('error'):raise RuntimeError(self.reply['error'])
        return self.reply['result']

    def close(self):
        if self.process.poll() is None:self.process.terminate()
        for stream in (self.process.stdin,self.process.stdout):
            if stream:stream.close()
        if self.log:self.log.close()


def bpp_profile():
    node='/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner'
    names={'min_velocity_mps':'lane_change.trajectory.min_lane_changing_velocity',
        'max_lateral_accel_mps2':'lane_change.lateral_acceleration.max_values',
        'max_lateral_jerk_mps3':'lane_change.trajectory.lateral_jerk',
        'finish_buffer_m':'lane_change.lane_change_finish_judge_buffer',
        'min_prepare_duration_s':'lane_change.trajectory.min_prepare_duration'}
    result={}
    for key,name in names.items():
        reply=subprocess.run(['ros2','param','get',node,name],capture_output=True,text=True,timeout=2,check=True)
        if key=='max_lateral_accel_mps2':
            match=re.search(r'values are:\s*(\[[^\]]*\])',reply.stdout)
            result[key]=min(map(float,json.loads(match.group(1))))
        else:
            match=re.search(r'value is:\s*(-?[0-9]+(?:\.[0-9]+)?)',reply.stdout)
            result[key]=float(match.group(1))
    return result


def main():
    from .native_evidence import NativeEvidence
    import carla
    config=json.loads(sys.argv[3]);client=carla.Client(config.get('carla_host','127.0.0.1'),int(config.get('carla_port',2000)))
    client.set_timeout(2.)
    static_map=client.get_world().get_map()
    if not static_map.name.endswith('/Town03_Opt'):raise RuntimeError('Town03 static map required')
    native=NativeEvidence(sys.argv[1],sys.argv[2],carla_map=static_map);profile=None
    for row in sys.stdin:
        try:
            ego,objects,route_ids,goal,lead,lane_return=json.loads(row)
            try:
                lane,signals,same_lane=native.scope(ego,route_ids,objects)
            except ValueError as error:
                if str(error) != 'CURRENT_LANE_AMBIGUOUS':
                    raise
                print(json.dumps({'result': {'lane_id': None}}), flush=True)
                continue
            candidates=[]
            if (lead or lane_return) and config.get('adjacent_coverage_verified') is True and config.get('vehicle_geometry_verified') is True:
                if profile is None:profile=bpp_profile()
                candidates=native.candidates(ego=ego,objects=objects,lead=lead,
                    route_ids=route_ids,goal=goal,profile=profile,config=config,lane_return=lane_return)
            result=dict(lane_id=int(lane.id),
                        road_speed_limit_mps=native.road_speed_limit_mps(lane),
                        signals=sorted(signals),objects=same_lane,
                        candidates=candidates,ego_xy=(ego['x'],ego['y']),
                        footprint_inside_current_lane=native.footprint_inside(lane,ego))
            print(json.dumps({'result':result},allow_nan=False),flush=True)
        except Exception as error:
            print(json.dumps({'error':type(error).__name__+':'+str(error)}),flush=True)


if __name__=='__main__':main()
