#!/usr/bin/env python3
"""ROS adapter for the shared mode coordinator. No CARLA control or ticking."""
import argparse,time
from pathlib import Path
from drive_stop_coordinator import Coordinator
from mode_observation import mode_confirmed,carla_ego_snapshot,PhysicalStopWindow
from simulation_progress import SimulationProgressWatchdog
from coordinator_deployment import verify_permit,session_verified,shutdown_session_verified
import rclpy
from rclpy.task import Future
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from autoware_adapi_v1_msgs.srv import ChangeOperationMode
from autoware_adapi_v1_msgs.msg import OperationModeState
from autoware_operation_mode_transition_manager.msg import OperationModeTransitionManagerDebug
from nav_msgs.msg import Odometry

class GuardedClient:
    def __init__(self,client,coordinator,kind,explicit=False,ticket=None,source=None):
        self.client=client;self.coordinator=coordinator;self.kind=kind;self.explicit=explicit;self.ticket=ticket;self.source=source
    def service_is_ready(self):return self.client.service_is_ready()
    def wait_for_service(self,**kw):return self.client.wait_for_service(**kw)
    def call_async(self,request):
        result=Future()
        try:
            # A request sent before DDS discovery can be lost without a response.
            # Do not journal a submission that has not reached a ready transport.
            if not self.client.service_is_ready():
                if self.kind=='stop':self.coordinator.fail('STOP service unavailable; Drive inhibited')
                raise RuntimeError('operation-mode service not discovered; no request sent')
            kwargs={'source':self.source} if self.source else {}
            ident,future=self.coordinator.submit(self.kind,lambda:self.client.call_async(request),self.ticket,self.explicit,**kwargs)
        except Exception as error:
            response=ChangeOperationMode.Response();response.status.success=False;response.status.message=str(error);result.set_result(response);return result
        def done(f):
            try:
                response=f.result();accepted=self.coordinator.complete(ident,response.status.success)
                if self.kind=='drive' and response.status.success and not accepted:
                    response.status.success=False;response.status.message='stale Drive response; STOP barrier retained'
                result.set_result(response)
            except Exception as error:result.set_exception(error) # durable pending remains if transport failed
        future.add_done_callback(done);return result

def main():
    p=argparse.ArgumentParser();p.add_argument('action',choices=['drive','stop','ticket']);p.add_argument('--log-dir',default='/interactive_logs');p.add_argument('--ticket',type=int);p.add_argument('--interactive',action='store_true');p.add_argument('--source',choices=['front_vehicle_response','passenger_call']);a=p.parse_args()
    if a.source=='passenger_call'and a.action!='stop':raise RuntimeError('passenger Call source is STOP-only')
    started=time.monotonic()
    c=Coordinator(a.log_dir);ticket=c.ticket() if a.ticket is None else a.ticket
    if a.action=='ticket':print(ticket);return
    # Deploy only after all session callers have been reloaded onto this boundary.
    enabled=verify_permit(a.log_dir,ticket)
    if a.action=='drive' and not enabled and not a.interactive:raise RuntimeError('coordinator deployment not verified; Drive disabled')
    if a.interactive:session_verified(a.log_dir)
    feature_receipt=None;front_planner_admission=None
    if a.source and a.action=='drive':
        if not a.interactive:raise RuntimeError('front-vehicle resume requires normal interactive admission')
        from front_vehicle_admission import check_front_vehicle_receipt
        feature_receipt=check_front_vehicle_receipt(a.log_dir,ticket,c)
    rclpy.init();n=rclpy.create_node('coordinated_'+a.action)
    if feature_receipt is not None:
        from front_vehicle_admission import FrontVehiclePlannerAdmission
        n.set_parameters([rclpy.parameter.Parameter('use_sim_time',value=True)])
        front_planner_admission=FrontVehiclePlannerAdmission(n,feature_receipt)
    admission=None
    if a.action=='drive' and a.interactive:
        from interactive_drive_admission import InteractiveAdmission
        admission=InteractiveAdmission(n,a.log_dir,c,ticket)
    raw_stop=n.create_client(ChangeOperationMode,'/api/operation_mode/change_to_stop');raw_drive=n.create_client(ChangeOperationMode,'/api/operation_mode/change_to_autonomous')
    stop=GuardedClient(raw_stop,c,'stop',ticket=ticket if a.source else None,source=a.source);drive=GuardedClient(raw_drive,c,'drive',True,ticket,source=a.source)
    raw=raw_stop if a.action=='stop' else raw_drive
    if not raw.wait_for_service(timeout_sec=3.):
        c.fail('operation-mode service discovery timed out; no request sent')
        n.destroy_node();rclpy.shutdown();raise RuntimeError('mode service not ready')
    stop_future=stop.call_async(ChangeOperationMode.Request()) if a.action=='stop' else None
    observation={}
    q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    n.create_subscription(OperationModeState,'/api/operation_mode/state',lambda m:observation.update(mode=m,mode_at=time.monotonic()),q)
    n.create_subscription(OperationModeTransitionManagerDebug,'/control/autoware_operation_mode_transition_manager/debug_info',lambda m:observation.update(debug=m,debug_at=time.monotonic()),10)
    n.create_subscription(Odometry,'/localization/kinematic_state',lambda m:observation.update(odom=m,odom_at=time.monotonic()),qos_profile_sensor_data)
    import carla
    client=carla.Client('127.0.0.1',2000);client.set_timeout(2)
    # Keep spinning ROS even when CARLA is paused/unavailable: a submitted
    # service response must still resolve its durable pending record. Physical
    # HOLD can never pass without fresh bridge-owned snapshots.
    try:world=client.get_world()
    except RuntimeError:world=None
    last_frame=None;progress=SimulationProgressWatchdog(time.monotonic());pause_reported=False
    window=PhysicalStopWindow();deadline=time.monotonic()+30;future=None;success=False
    try:
        while time.monotonic()<deadline:
            # Three periodic streams can outpace one callback per CARLA frame.
            # Drain a bounded batch so fresh receipt time cannot hide an old
            # Odometry header, while still servicing STOP futures promptly.
            until=time.monotonic()+.008
            for _ in range(64):
                rclpy.spin_once(n,timeout_sec=0.)
                if time.monotonic()>=until:break
            now=time.monotonic()
            state=c.snapshot()
            if a.action=='drive' and c.ticket()!=ticket:
                # Resolve an already submitted reply before closing its client;
                # the Coordinator rejects stale success and retains STOP priority.
                if future is not None and not future.done():
                    time.sleep(.01)
                    continue
                raise RuntimeError("Drive ticket invalidated by STOP or new mission")
            if feature_receipt is not None and future is None:
                check_front_vehicle_receipt(a.log_dir,ticket,c)
                observed_route=admission.latest.get('route')
                if observed_route and bytes(observed_route[0].uuid.uuid).hex()!=feature_receipt['route_uuid']:
                    raise RuntimeError('front-vehicle native Route replaced during admission')
            if a.action=='stop' and stop_future.done() and not state['pending'] and not state['final_stop']:
                stop_future=stop.call_async(ChangeOperationMode.Request());window.reset();continue
            if world is None:
                try:world=client.get_world()
                except RuntimeError:pass
            physical=carla_ego_snapshot(world,last_frame) if world is not None else None;now=time.monotonic()
            if physical is not None:last_frame=physical['frame']
            advancing=progress.observe(physical['frame'] if physical else None,physical['sim_time'] if physical else None,now)
            if not advancing and not pause_reported:
                from simulation_pause_barrier import record_unconfirmed_pause
                record_unconfirmed_pause(a.log_dir,'simulation progress lost during '+a.action)
                pause_reported=True
                print('STOP_UNCONFIRMED: simulation time did not advance; new observed STOP required',flush=True)
            mode=observation.get('mode');odom=observation.get('odom')
            stopped=bool(mode and mode_confirmed(mode.mode,mode.is_in_transition,observation.get('debug'),observation.get('debug_at'),now) and odom and now-observation.get('odom_at',0)<1 and abs(odom.twist.twist.linear.x)<.1 and physical is not None and physical['speed']<.1 and 0<=physical['sim_time']-(odom.header.stamp.sec+odom.header.stamp.nanosec*1e-9)<.3)
            stable=window.update(physical,stopped,now)
            if a.action=='stop':
                # Bootstrap STOP can be verified before a Drive permit exists,
                # but only in a newly identified server/manager session.
                try:shutdown_session_verified(a.log_dir);known_session=True
                except (OSError,ValueError,KeyError,RuntimeError) as error:
                    known_session=False
                    print('STOP_UNCONFIRMED: session identity check failed: '+str(error),flush=True)
                if stable and known_session and c.confirm_hold(True):success=True;break
            elif future is None and stable and (admission is None or admission.ready(physical,observation,world)) and (front_planner_admission is None or front_planner_admission.ready(odom)) and c.confirm_hold(True):
                if admission is not None:admission.issue()
                if not verify_permit(a.log_dir,ticket):raise RuntimeError('deployment permit expired or invalidated')
                print('physical HOLD and current planning confirmed after %.3fs' % (time.monotonic()-started),flush=True)
                future=drive.call_async(ChangeOperationMode.Request())
            elif future is not None and future.done():
                response=future.result()
                if not response.status.success:raise RuntimeError(response.status.message)
                if mode and mode_confirmed(mode.mode,mode.is_in_transition,observation.get('debug'),observation.get('debug_at'),now,2) and c.snapshot()['state']=='DRIVING':success=True;break
        if not success:
            c.fail('mode completion or physical HOLD unconfirmed')
            detail=('; '+admission.reason) if admission else ''
            raise RuntimeError('mode completion or physical HOLD unconfirmed; durable barrier retained'+detail)
        print('success=True; '+('HOLD physically confirmed' if a.action=='stop' else 'coordinated Drive accepted'))
        if a.interactive:print('GUI admission elapsed_seconds=%.3f' % (time.monotonic()-started),flush=True)
    finally:n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
