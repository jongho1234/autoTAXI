#!/usr/bin/env python3
"""Opt-in stationary passenger NPC adapter. No vehicle/route/mode command clients."""
import argparse,json,sys,time,threading,hashlib,fcntl
from dataclasses import asdict
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
sys.path[:0]=[str(Path(__file__).resolve().parents[2]/'src'),str(Path(__file__).resolve().parent)]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--enable-passenger-npc',action='store_true')
    parser.add_argument('--log-dir',default='/interactive_logs')
    parser.add_argument('--run-for-s',type=float,default=600.)
    a=parser.parse_args()
    if not a.enable_passenger_npc:
        print(json.dumps({'state':'DISABLED','reason':'PASSENGER_NPC_DEFAULT_OFF'}));return
    import carla,rclpy
    from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from autoware_adapi_v1_msgs.msg import OperationModeState
    from autoware_operation_mode_transition_manager.msg import OperationModeTransitionManagerDebug
    from mode_observation import PhysicalStopWindow,mode_confirmed,carla_ego_snapshot
    from spawn_test_pedestrian import connect_carla,find_stopped_ego
    from drive_stop_coordinator import Coordinator
    from passenger.door_controller import DoorSafety
    from passenger.door_safety import CoordinatorDoorScope
    from passenger.carla_npc import CarlaNpcBackend
    from passenger.npc import PassengerNpc
    root=Path(a.log_dir);directory=root/'passenger-npc';directory.mkdir(exist_ok=True)
    lock=(directory/'adapter.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    co=Coordinator(root);state=co.snapshot()
    if state.get('state')!='HOLD'or state.get('confirmed')is not True or state.get('pending'):raise RuntimeError('NORMAL_HOLD_REQUIRED_BEFORE_NPC_ADAPTER')
    client,world=connect_carla();world,ego,_=find_stopped_ego(client,.1)
    session=hashlib.sha256((root/'mode-session.json').read_bytes()).hexdigest();epoch=state['epoch']
    rclpy.init();node=rclpy.create_node('passenger_stationary_npc_adapter');obs={};physical={};stop=threading.Event()
    output=(directory/'events.jsonl').open('a');publisher=node.create_publisher(String,'/interactive/passenger/npc/status',10)
    def status(data):
        row=dict(data,wall=time.time(),world_id=world.id,ego_id=ego.id,epoch=epoch)
        output.write(json.dumps(row)+'\n');output.flush();publisher.publish(String(data=json.dumps(row)))
    q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OperationModeState,'/api/operation_mode/state',lambda m:obs.update(mode=m),q)
    node.create_subscription(OperationModeTransitionManagerDebug,'/control/autoware_operation_mode_transition_manager/debug_info',lambda m:obs.update(debug=m,debug_at=time.monotonic()),10)
    node.create_subscription(Odometry,'/localization/kinematic_state',lambda m:obs.update(odom=m,odom_at=time.monotonic()),qos_profile_sensor_data)
    def sample():
        last=None;window=PhysicalStopWindow()
        while not stop.is_set():
            p=carla_ego_snapshot(world,last);now=time.monotonic();m=obs.get('mode');o=obs.get('odom')
            tele=bool(p and m and o and now-obs.get('odom_at',0)<1 and mode_confirmed(m.mode,m.is_in_transition,obs.get('debug'),obs.get('debug_at'),now)and 0<=p['sim_time']-(o.header.stamp.sec+o.header.stamp.nanosec*1e-9)<.3)
            stable=window.update(p,tele,now)
            if p:
                last=p['frame'];u=ego.get_control()
                physical['value']=DoorSafety(session,world.id,ego.id,epoch,p['frame'],now,stop_mode_confirmed=tele,
                    physical_stop_confirmed=stable,speed_mps=p['speed'],odom_speed_mps=o.twist.twist.linear.x if o else float('inf'),brake=u.brake,throttle=u.throttle)
            else:physical.clear()
    sampler=threading.Thread(target=sample,daemon=True);sampler.start()
    def observation():
        if 'value'not in physical:raise RuntimeError('NPC_STOP_OBSERVATION_UNAVAILABLE')
        return physical['value']
    scope=CoordinatorDoorScope(co,observation)
    backend=CarlaNpcBackend(world,ego,safety_scope=scope,session_id=session,epoch=epoch,directory=directory)
    manager=PassengerNpc(backend,status=status);executor=ThreadPoolExecutor(max_workers=1);cancelled=threading.Event();future=None
    def submit(function):
        nonlocal future
        if future and not future.done():raise RuntimeError('NPC_TASK_ALREADY_RUNNING')
        future=executor.submit(function)
    def request(message):
        try:
            data=json.loads(message.data)
            if future and not future.done():raise RuntimeError('NPC_TASK_ALREADY_RUNNING')
            if cancelled.is_set():cancelled.clear()
            submit(lambda:manager.spawn(data,cancelled))
        except Exception as e:status(dict(state='REQUEST_REJECTED',reason=str(e)))
    def cancel(message):
        try:
            data=json.loads(message.data);key=data.get('request_id')
            if manager.current and manager.current['request_id']==key:
                cancelled.set();executor.submit(lambda:manager.cleanup(key))
        except Exception as e:status(dict(state='CANCEL_REJECTED',reason=str(e)))
    def approach(message):
        try:
            data=json.loads(message.data);key=data['request_id']
            submit(lambda:manager.approach(key,cancelled))
        except Exception as e:status(dict(state='APPROACH_REJECTED',reason=str(e)))
    def boarding(message):
        # No fabricated DoorObservation and no automatic open/close. The module's
        # virtual_board(real_door_controller) interface is wired in a later stage.
        try:status(dict(state='BOARDING_REJECTED',reason='DOOR_STATE_UNCONFIRMED',request_id=json.loads(message.data).get('request_id')))
        except Exception as e:status(dict(state='BOARDING_REJECTED',reason=str(e)))
    node.create_subscription(String,'/interactive/passenger/request',request,10)
    node.create_subscription(String,'/interactive/passenger/cancel',cancel,10)
    node.create_subscription(String,'/interactive/passenger/npc/approach',approach,10)
    node.create_subscription(String,'/interactive/passenger/npc/virtual_board',boarding,10)
    status(dict(state='READY_WAITING_FRESH_STOP',enabled=True,vehicle_execution_authorized=False))
    deadline=time.monotonic()+a.run_for_s;reported=False
    try:
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            if not reported:
                try:
                    with scope()as evidence:backend.check(evidence)
                    status(dict(state='READY',enabled=True,vehicle_execution_authorized=False,physical=asdict(evidence)));reported=True
                except RuntimeError:pass
            if future and future.done():
                try:future.result()
                except Exception as e:status(dict(state='TASK_FAILED',reason=str(e)))
                future=None
    except KeyboardInterrupt:pass
    finally:
        cancelled.set();executor.shutdown(wait=True,cancel_futures=False)
        if manager.current and manager.current.get('actor_id')is not None:
            try:manager.cleanup(manager.current['request_id'])
            except Exception as e:status(dict(state='OWNED_NPC_CLEANUP_FAILED',reason=str(e)))
        stop.set();sampler.join(timeout=3);node.destroy_node();rclpy.shutdown();output.close();lock.close()

if __name__=='__main__':main()
