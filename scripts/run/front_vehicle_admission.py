"""Feature-owned resume receipt, rechecked by mode_command before admission.

This only narrows existing GUI admission. It never creates a permit or marks a
HOLD confirmed. Coordinator.submit checks ownership atomically once more.
"""
import hashlib
import json
import time
from pathlib import Path


def check_front_vehicle_receipt(directory, ticket, coordinator, *, now=None):
    from interactive_drive_admission import mission_context
    directory=Path(directory)
    receipt=json.loads((directory/'front-vehicle-drive-receipt.json').read_text())
    state=coordinator.snapshot()
    now=time.monotonic() if now is None else now
    owner=state.get('last_stop_source') or {}
    if (receipt.get('epoch')!=ticket or state['epoch']!=ticket or
            owner.get('epoch')!=ticket or owner.get('source')!='front_vehicle_response' or
            state['state'] not in ('HOLD','DRIVE_PENDING','DRIVING') or
            receipt.get('planner_checks_passed') is not True or
            not 0 <= now-receipt['created_monotonic'] <= 30 or
            not receipt.get('route_uuid') or not receipt.get('attempt') or
            mission_context(directory)!=receipt.get('goal_context') or
            (directory/'drive-stop-latch').exists()):
        raise RuntimeError('front-vehicle resume cancelled or receipt stale')
    # The adapter hashes the exact map file supplied to the map loader/manager.
    map_path=Path(receipt['map_path'])
    if hashlib.sha256(map_path.read_bytes()).hexdigest()!=receipt['map_sha256']:
        raise RuntimeError('front-vehicle active map changed')
    return receipt


class FrontVehiclePlannerAdmission:
    """Observe Planner safety again in the process that will submit DRIVE."""
    def __init__(self, node, receipt):
        import sys
        sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
        from front_vehicle_response.live_inputs import LiveInputs
        from autoware_planning_msgs.msg import Trajectory, Path as AutowarePath
        from autoware_internal_planning_msgs.msg import PathWithLaneId
        from autoware_planning_validator.msg import PlanningValidatorStatus
        from tier4_rtc_msgs.msg import CooperateStatusArray
        from rclpy.qos import qos_profile_sensor_data
        self.node=node;self.receipt=receipt;self.cache=LiveInputs();self.started=time.monotonic()
        side=receipt['side']
        if side not in ('left','right'):raise RuntimeError('invalid feature lane-change side')
        specs=[('behavior','/planning/scenario_planning/lane_driving/behavior_planning/path_with_lane_id',PathWithLaneId),
               ('trajectory','/planning/trajectory',Trajectory),
               ('validator','/planning/planning_validator/validation_status',PlanningValidatorStatus),
               ('candidate_'+side,'/planning/path_candidate/lane_change_'+side,AutowarePath),
               ('rtc_'+side,'/planning/cooperate_status/lane_change_'+side,CooperateStatusArray)]
        self.subscriptions=[node.create_subscription(cls,topic,
            lambda message,key=key:self.cache.receive(key,message,time.monotonic()),qos_profile_sensor_data)
            for key,topic,cls in specs]

    def ready(self, odom):
        from front_vehicle_response.live_inputs import planner_evidence
        if odom is None:return False
        position=odom.pose.pose.position
        result,_=planner_evidence(self.cache,now=time.monotonic(),
            ros_now=self.node.get_clock().now().nanoseconds*1e-9,
            after=self.started,side=self.receipt['side'],target_lane=self.receipt['target_lane'],
            ego_xy=(position.x,position.y))
        return result
