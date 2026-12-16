#!/usr/bin/env python3
"""Opt-in, non-actuating passenger ROS interface audit. Default OFF.

Shares the legacy handler lock. No CARLA connection or ROS service client.
"""
import argparse
import fcntl
import json
import sys
import time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src'))
from passenger.virtual_ros_adapter import VirtualRosPreparation


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--observe-only', action='store_true')
    p.add_argument('--pickup-approach',action='store_true',help='Explicit limited user-Call pickup approach, no NPC/dropoff')
    p.add_argument('--register-pickup-session',action='store_true')
    p.add_argument('--serve-requests',action='store_true',help='Non-actuating request receipt and explicit blocked status')
    p.add_argument('--execute',action='store_true',help='Explicit gated execution; config remains OFF by default')
    p.add_argument('--log-dir', default='/interactive_logs')
    p.add_argument('--output', required=True)
    p.add_argument('--seconds', type=float, default=None)
    p.add_argument('--topic-prefix', default='/interactive/passenger')
    p.add_argument('--live-data', action='store_true')
    p.add_argument('--map-path')
    p.add_argument('--carla-host', default='127.0.0.1')
    p.add_argument('--carla-port', type=int, default=2000)
    a = p.parse_args()
    if a.register_pickup_session:
        from passenger.pickup_approach import register_new_session
        return register_new_session(a.log_dir,a.map_path)
    if a.pickup_approach and not a.execute:raise ValueError('Pickup approach requires --execute')
    if a.serve_requests:
        if a.execute or a.observe_only:raise ValueError('Request receiver is non-actuating and exclusive')
        from passenger.request_receiver import run
        return run(a)
    if a.execute:
        # Same session-local dependency directory used by the existing weather path.
        sys.path.insert(0,str(Path(a.log_dir)/'gui-weather-deps'))
        if a.seconds is None:a.seconds=float('inf')
        if a.observe_only:raise ValueError('Choose execution or read-only observation')
        from passenger.virtual_service import VirtualSettings
        settings=VirtualSettings.load(Path(__file__).resolve().parents[2]/'config/passenger_virtual_service.yaml')
        if not settings.enabled:
            print(json.dumps(dict(state='DISABLED',reason='PASSENGER_DEFAULT_OFF')));return
        from passenger.live_ros import run_live_observer
        from passenger.live_execution import create_live_execution
        return run_live_observer(a,execution_factory=create_live_execution)
    if a.seconds is None:a.seconds=10.
    if not a.observe_only:
        print(json.dumps(VirtualRosPreparation().status())); return
    if a.live_data:
        from passenger.live_ros import run_live_observer
        return run_live_observer(a)
    import rclpy
    from std_msgs.msg import String
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from nav_msgs.msg import Odometry
    from autoware_adapi_v1_msgs.msg import OperationModeState
    from autoware_planning_msgs.msg import LaneletRoute
    root = Path(a.log_dir)
    directory = root / 'passenger-npc'
    directory.mkdir(exist_ok=True)
    with (directory / 'adapter.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        rclpy.init(); node = rclpy.create_node('passenger_virtual_preparation_audit')
        port = VirtualRosPreparation(enabled=True)
        context = {}; counts = {}; last = {}; endpoints = {}
        from drive_stop_coordinator import Coordinator
        coordinator = Coordinator(root)
        output = Path(a.output).open('a')
        publisher = node.create_publisher(String, a.topic_prefix + '/virtual/status', 10)
        def emit(row):
            row = dict(row, wall=time.time())
            output.write(json.dumps(row)+'\n'); output.flush()
            publisher.publish(String(data=json.dumps(row)))
        def telemetry(key, msg):
            counts[key] = counts.get(key, 0)+1; last[key] = time.monotonic()
            if key == 'route':
                context[key] = list(msg.uuid.uuid)
            elif key == 'mode':
                context[key] = [msg.mode, msg.is_in_transition]
            emit(port.invalidate(context)) if port.request and context != port.context else None
        def request(msg):
            try:
                refresh_context()
                if not all(counts.get(k) for k in ('mode', 'route', 'odom')):
                    raise RuntimeError('INITIAL_TELEMETRY_NOT_READY')
                if context.get('other_request_consumers'): raise RuntimeError('DUPLICATE_REQUEST_CONSUMER')
                emit(port.receive(json.loads(msg.data), context))
            except Exception as e: emit(dict(state='REJECTED', reason=str(e), execution_authorized=False))
        def cancel(msg):
            try:
                data=json.loads(msg.data); key=data.get('request_id') if isinstance(data,dict) else data
            except ValueError: key=msg.data
            emit(port.cancel(key))
        q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        topics=[('mode','/api/operation_mode/state',OperationModeState,q),
                ('route','/planning/mission_planning/route',LaneletRoute,q),
                ('odom','/localization/kinematic_state',Odometry,qos_profile_sensor_data)]
        def refresh_context():
            try:
                state = coordinator.snapshot()
                context['epoch'] = state.get('epoch')
                context['coordinator_state'] = state.get('state')
                context['weather'] = state.get('weather_mission')
                context['inhibit'] = state.get('drive_inhibit')
                goal = root / 'selected-goal-pose.json'
                context['goal_record'] = goal.read_text() if goal.exists() else None
                peers = node.get_subscriptions_info_by_topic(a.topic_prefix+'/request')
                others = [e.node_name for e in peers if e.node_name != node.get_name()]
                context['other_request_consumers'] = sorted(others)
                if others and port.request:
                    emit(port.cancel(port.request['request_id'], 'DUPLICATE_REQUEST_CONSUMER'))
                elif port.request and context != port.context:
                    emit(port.invalidate(context))
            except Exception as error:
                if port.request: port.cancel(port.request['request_id'], 'CONTEXT_UNAVAILABLE')
                emit(dict(state='CONTEXT_UNCONFIRMED', reason=str(error), execution_authorized=False))
        node.create_timer(.2, refresh_context)
        node.create_subscription(String,a.topic_prefix+'/request',request,10)
        node.create_subscription(String,a.topic_prefix+'/cancel',cancel,10)
        for key,topic,typ,qos in topics:
            node.create_subscription(typ,topic,lambda m,k=key:telemetry(k,m),qos)
        try:
            emit(port.status()); deadline=time.monotonic()+a.seconds
            while time.monotonic()<deadline: rclpy.spin_once(node,timeout_sec=.1)
            for topic in [a.topic_prefix+'/request']+[t[1] for t in topics]:
                endpoints[topic]=[dict(node=e.node_name,type=e.topic_type,qos=str(e.qos_profile)) for e in node.get_publishers_info_by_topic(topic)]
            emit(dict(state='AUDIT_FINISHED', counts=counts,
                      receive_age_s={k:time.monotonic()-v for k,v in last.items()},
                      publishers=endpoints, execution_authorized=False,
                      limitations=['NO_CARLA_STOP_PROOF','NO_ROUTE_OWNERSHIP','NO_SELECTION_PROVIDERS']))
        finally:
            output.close(); node.destroy_node(); rclpy.shutdown()

if __name__ == '__main__': main()
