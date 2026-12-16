"""Non-actuating request receipt/error endpoint while execution is blocked.

Never queues an old call for later execution. Same exclusive adapter lock as
production. No CARLA import, Route/mode clients or NPC operations.
"""
import json,time,fcntl,copy
from pathlib import Path
from .virtual_ros_adapter import VirtualRosPreparation
from .virtual_service import VirtualSettings


def blockers(log_dir,project_root):
    result=[];root=Path(log_dir)
    if not VirtualSettings.load(Path(project_root)/'config/passenger_virtual_service.yaml').enabled:
        result.append('PASSENGER_DISABLED')
    try:
        from drive_stop_coordinator import Coordinator
        from route_ownership import RouteOwnership
        if RouteOwnership(Coordinator(root)).settings() is None:result.append('SESSION_ROUTE_OWNERSHIP_NOT_ENABLED')
    except (ValueError,RuntimeError,OSError) as e:result.append('ROUTE_OWNERSHIP_INVALID: '+str(e))
    try:
        from coordinator_deployment import session_verified
        session_verified(root)
    except (ValueError,RuntimeError,OSError,KeyError) as e:result.append('SESSION_ATTESTATION_NOT_CURRENT: '+str(e))
    # The shipped live factory has no permission provider. Never turn this into
    # PASS from an enable flag. Existing admission also has bounded test scope.
    result.extend(['BOARDING_STOP_PERMISSION_PROVIDER_REQUIRED','NEW_CANDIDATE_ADMISSION_NOT_VALIDATED','PASSENGER_EXECUTOR_NOT_RUNNING'])
    return result


class RequestReceiver:
    def __init__(self,check):
        self.check=check;self.port=VirtualRosPreparation(enabled=True);self.last_id=None
    def receive(self,data):
        errors=self.check()
        if isinstance(data,dict)and data.get('event')=='PASSENGER_CALL_CANCELLED':
            key=data.get('request_id')
            if not key:raise ValueError('CANCEL_REQUEST_ID_REQUIRED')
            self.port.cancel(key);self.last_id=None
            return dict(state='CANCELLED',request_id=key,execution_authorized=False,reason='NO_EXECUTION_WAS_STARTED')
        self.port.receive(data,{}) # existing schema, duplicate and active-call checks
        self.last_id=data['request_id']
        return dict(state='BLOCKED_EXECUTION_NOT_READY',request_id=self.last_id,reason='; '.join(errors),blockers=errors,
                    request=copy.deepcopy(data),request_received=True,execution_authorized=False,drive_sent=False,npc_mutation=False,route_sent=False)


def run(args):
    import rclpy
    from std_msgs.msg import String
    root=Path(args.log_dir);directory=root/'passenger-npc';directory.mkdir(exist_ok=True)
    with (directory/'adapter.lock').open('a')as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        rclpy.init();node=rclpy.create_node('passenger_request_receiver')
        receiver=RequestReceiver(lambda:blockers(root,Path(__file__).resolve().parents[2]))
        output=Path(args.output);output.parent.mkdir(parents=True,exist_ok=True)
        pub=node.create_publisher(String,args.topic_prefix+'/status',10)
        def emit(row):
            row=dict(row,wall=time.time(),receiver='NON_ACTUATING_REQUEST_RECEIVER')
            with output.open('a')as f:f.write(json.dumps(row,ensure_ascii=False)+'\n')
            pub.publish(String(data=json.dumps(row,ensure_ascii=False)))
            print(json.dumps(row,ensure_ascii=False),flush=True)
        def received(m):
            try:emit(receiver.receive(json.loads(m.data)))
            except (ValueError,RuntimeError,TypeError,KeyError)as e:
                emit(dict(state='BLOCKED_INVALID_REQUEST',request_id=receiver.last_id,reason=str(e),execution_authorized=False))
        request=node.create_subscription(String,args.topic_prefix+'/request',received,10)
        cancel=node.create_subscription(String,args.topic_prefix+'/cancel',received,10)
        def heartbeat():
            errors=receiver.check()
            pub.publish(String(data=json.dumps(dict(state='BLOCKED_EXECUTION_NOT_READY',request_id=receiver.last_id,reason='; '.join(errors),blockers=errors,execution_authorized=False))))
        timer=node.create_timer(1.,heartbeat)
        emit(dict(event='passenger_request_receiver_ready',state='BLOCKED_EXECUTION_NOT_READY',reason='; '.join(receiver.check()),execution_authorized=False))
        deadline=time.monotonic()+(args.seconds if args.seconds is not None else float('inf'))
        try:
            while rclpy.ok()and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.2)
        except KeyboardInterrupt:pass
        finally:node.destroy_node();rclpy.shutdown()
