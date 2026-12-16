"""Explicit GUI Drive admission, separate from short experimental test permits.

The caller must first establish a fresh physical HOLD with mode_command. This
module never changes a route, a controller setting, or a safety HOLD owner.
"""
import json
import math
import time
import sys
from pathlib import Path

# Standalone mode_command.py starts with scripts/run, not the project src.
_project_src = str(Path(__file__).resolve().parents[2] / "src")
if _project_src not in sys.path:
    sys.path.append(_project_src)


def mission_context(directory, state=None):
    directory = Path(directory)
    from passenger_door_sequence import DRIVE_INTERLOCK
    if (directory / DRIVE_INTERLOCK).exists():
        raise RuntimeError('Passenger RR door sequence has not released Drive')
    guard_path = directory / 'weather-forward-drive.json'
    guard = json.loads(guard_path.read_text()) if guard_path.exists() else None
    if guard and guard.get('active') and guard.get('status') != 'READY':
        raise RuntimeError('weather recovery is waiting for current Route and confirmed HOLD')
    from passenger.pickup_approach import current_context
    passenger=current_context(directory, state)
    if passenger is not None:return passenger
    goal = json.loads((directory / 'selected-goal-pose.json').read_text())
    reply = json.loads((directory / 'route-response.json').read_text())
    if not goal.get('valid') or not reply.get('success'):
        raise RuntimeError('select a valid Goal and wait for Route acceptance')
    if reply.get('initial_dijkstra') and (not reply.get('route_applied') or not reply.get('route_uuid')):
        raise RuntimeError('wait for this Dijkstra Goal to be applied and observed')
    for key in ('iteration', 'goal_generation'):
        if goal[key] != reply[key]:
            raise RuntimeError('Goal and accepted Route generations differ')
    if guard and guard.get('generation') == goal['goal_generation']:
        if guard.get('status') != 'READY':
            raise RuntimeError('weather recovery Drive has not been released')
        goal = dict(goal, weather_forward_route_uuid=guard['route_uuid'])
    # This receipt proves the first application. Subsequent approved dynamic
    # reroutes retain the same Goal but have a new UUID; normal admission keeps
    # its existing live-Route/Goal checks rather than pinning the first UUID.
    return dict(goal,initial_route_uuid=reply['route_uuid']) if reply.get('initial_dijkstra') else goal


def check_admission_state(state, ticket):
    if state['epoch'] != ticket or state['state'] != 'HOLD' or state['pending']:
        raise RuntimeError('Drive cancelled by STOP, another request, or a new mission')
    if (state.get('drive_inhibit') or state.get('weather_route_pending') or
            state.get('passenger_route_pending') or
            state.get('passenger_mission', {}).get('holds')):
        raise RuntimeError('weather/passenger/safety HOLD blocks GUI Drive')
    weather = state.get('weather_mission', {})
    if weather and weather.get('phase') not in ('COMPLETED', 'CANCELLED'):
        raise RuntimeError('active weather mission owns Drive admission')


class InteractiveAdmission:
    def __init__(self, node, directory, coordinator, ticket):
        from autoware_planning_msgs.msg import LaneletRoute, Trajectory
        from autoware_adapi_v1_msgs.msg import RouteState, LocalizationInitializationState
        from tier4_system_msgs.msg import OperationModeAvailability
        from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
        self.directory = Path(directory)
        self.coordinator, self.ticket = coordinator, ticket
        self.context = mission_context(directory)
        check_admission_state(coordinator.snapshot(), ticket)
        self.latest = {}
        self.route_uuid = None
        self.reason = 'waiting for current native Route and planning telemetry'
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscriptions = []
        topics = (
            ('route', '/planning/mission_planning/route', LaneletRoute, latched),
            ('route_state', '/api/routing/state', RouteState, latched),
            ('localization', '/api/localization/initialization_state', LocalizationInitializationState, latched),
            ('trajectory', '/planning/trajectory', Trajectory, qos_profile_sensor_data),
            ('availability', '/system/operation_mode/availability', OperationModeAvailability, qos_profile_sensor_data),
        )
        for key, topic, cls, qos in topics:
            self.subscriptions.append(node.create_subscription(
                cls, topic, lambda msg, key=key: self.latest.update({key: (msg, time.monotonic())}), qos))

    def _passenger_route(self, route_uuid):
        try:
            status = json.loads((self.directory / 'passenger-simple-status.json').read_text())
        except (OSError, ValueError):
            return False
        return (status.get('state') in ('GUI_DRIVE_QUEUED', 'HOLD', 'WAITING_ROUTE_PHYSICAL_HOLD')
                and status.get('route_uuid') == route_uuid)

    def ready(self, physical, observation, world):
        from town03_route_guard import has_unverified_fork
        check_admission_state(self.coordinator.snapshot(), self.ticket)
        policy = json.loads((self.directory / 'gui-weather-policy.json').read_text())
        if world.get_weather().precipitation >= float(policy['rain_threshold']):
            raise RuntimeError('Rain safety stop active; GUI Drive cannot continue the original route in rain')
        if mission_context(self.directory) != self.context:
            raise RuntimeError('selected Goal changed during GUI Drive admission')
        if len(self.latest) != 5 or physical is None:
            return False
        route = self.latest['route'][0]
        uuid = [int(value) for value in route.uuid.uuid]
        if self.route_uuid is not None and uuid != self.route_uuid:
            raise RuntimeError('native Route changed during GUI Drive admission; retry Auto')
        if self.context.get('route_uuid') and bytes(uuid).hex()!=self.context['route_uuid']:
            raise RuntimeError('current Passenger Route UUID differs from accepted pickup context')
        if (self.context.get('weather_forward_route_uuid') and
                bytes(uuid).hex() != self.context['weather_forward_route_uuid']):
            raise RuntimeError('weather recovery Route changed before Drive')
        self.route_uuid = uuid
        ids = [segment.preferred_primitive.id for segment in route.segments]
        if not ids or has_unverified_fork(ids):
            raise RuntimeError('empty Route or known unsafe Town03 fork; select another Route')
        goal = self.context['selected_goal']
        # On a tight bend the Goal Planner moves a Passenger stop along the shoulder before
        # Drive. Allow that (10 m, as route_ownership does) only for the taxi's own Route UUID.
        limit = 10.0 if self._passenger_route(bytes(uuid).hex()) else 1.0
        if math.hypot(route.goal_pose.position.x-goal['x'], route.goal_pose.position.y-goal['y']) > limit:
            raise RuntimeError('native Route does not lead to the currently selected Goal')
        now = time.monotonic()
        trajectory, received = self.latest['trajectory']
        stamp = trajectory.header.stamp.sec + trajectory.header.stamp.nanosec*1e-9
        mode = observation.get('mode')
        availability, availability_at = self.latest['availability']
        ready = (self.latest['route_state'][0].state == 2 and
                 self.latest['localization'][0].state == 3 and
                 mode and mode.is_autonomous_mode_available and
                 availability.autonomous and now-availability_at < 1.0 and
                 now-received < 1.0 and 0 <= physical['sim_time']-stamp < 0.5 and
                 len(trajectory.points) > 1)
        if not ready:
            self.reason = 'fresh trajectory, initialized Localization and diagnostic autonomous availability required'
            return False
        odom = observation['odom'].pose.pose.position
        if min(math.hypot(p.pose.position.x-odom.x, p.pose.position.y-odom.y)
               for p in trajectory.points) > 2.0:
            raise RuntimeError('current trajectory is not at the current Ego Pose')
        for point in trajectory.points:
            if not all(math.isfinite(v) for v in (point.pose.position.x, point.pose.position.y,
                                                  point.longitudinal_velocity_mps)):
                raise RuntimeError('non-finite native trajectory')
        egos = [e for e in world.get_actors().filter('vehicle.*')
                if e.attributes.get('role_name') == 'ego_vehicle']
        if len(egos) != 1:
            raise RuntimeError('exactly one current Ego is required')
        self.ego_id = egos[0].id
        return True

    def issue(self):
        from coordinator_deployment import atomic, hashes, session_verified
        session, manager = session_verified(self.directory)
        # Atomic with STOP admission. A later STOP still revokes this epoch.
        with self.coordinator.locked() as state:
            check_admission_state(state, self.ticket)
            if not state['confirmed'] or mission_context(self.directory, state) != self.context:
                raise RuntimeError('physical HOLD or Goal changed before Drive admission')
            atomic(self.directory / 'mode-coordinator.enabled', {
                'init': session['init'], 'manager': manager['process'], 'hashes': hashes(),
                'created': time.monotonic(), 'epoch': self.ticket, 'checks_passed': True,
                'scope': 'interactive_gui', 'route_uuid': self.route_uuid,
                'goal': self.context['selected_goal'], 'ego_id': self.ego_id,
                'mission_context': self.context,
            })
