"""Verify a prepared baseline mission using Autoware, never CARLA control."""
import argparse
import json
import math
import time
import sys
from pathlib import Path
import carla
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from autoware_adapi_v1_msgs.msg import OperationModeState, RouteState
from autoware_adapi_v1_msgs.srv import ChangeOperationMode
from autoware_internal_planning_msgs.msg import VelocityLimit
from autoware_planning_msgs.msg import Trajectory
from nav_msgs.msg import Odometry
from std_msgs.msg import String

parser = argparse.ArgumentParser()
parser.add_argument('--profile', choices=('straight', 'corner'), default='straight')
parser.add_argument('--timeout', type=float, default=90.0)
parser.add_argument('--min-displacement', type=float, default=20.0)
parser.add_argument('--require-odd', action='store_true',
                    help='Require a live matching ODD monitor for admission and continued driving')
args = parser.parse_args()

rclpy.init()
node = rclpy.create_node('town01_normal_mission_verifier')
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
latest = {}
subscriptions = []
odd_status, odd_received, odd_progress = None, None, None
odd_session, odd_sequence, odd_hash, odd_fault = None, None, None, None
odd_policy_hash = None
odd_timeout = 1.0
target_speed_mps = 5.0
maximum_speed_mps = 8.3334
maximum_lateral_m = 1.0
if args.require_odd:
    import yaml
    root = Path(__file__).resolve().parents[2]
    sys.path.insert(0, str(root / 'src'))
    from odd_monitor.policy import ODDPolicy
    from odd_monitor.status_gate import require_status
    odd_policy = ODDPolicy(
        yaml.safe_load((root / 'config/odd.yaml').read_text()),
        'short' if args.profile == 'straight' else 'corner', time.monotonic())
    odd_policy_hash = odd_policy.config_hash
    odd_timeout = odd_policy.config['health']['status_timeout_wall_s']
    target_speed_mps = odd_policy.config['motion']['target_speed_mps']
    maximum_speed_mps = odd_policy.config['motion']['maximum_speed_mps']
    maximum_lateral_m = odd_policy.config['motion']['maximum_lateral_error_m']

def receive_odd(msg):
    global odd_status, odd_received, odd_progress, odd_session, odd_sequence, odd_hash, odd_fault
    try:
        status = json.loads(msg.data)
        if not isinstance(status, dict) or not isinstance(status.get('session_id'), str) or not status['session_id'] or type(status.get('sequence')) is not int:
            raise ValueError('Malformed ODD heartbeat')
        if odd_session is not None and status['session_id'] != odd_session:
            raise ValueError('ODD monitor restarted during mission')
        if odd_hash is not None and status.get('config_sha256') != odd_hash:
            raise ValueError('ODD policy changed during mission')
        now = time.monotonic()
        odd_received = now
        if odd_sequence is None or status['sequence'] > odd_sequence:
            odd_progress = now
        elif status['sequence'] < odd_sequence:
            raise ValueError('ODD heartbeat sequence moved backwards')
        odd_status, odd_session, odd_sequence = status, status['session_id'], status['sequence']
        odd_hash = status.get('config_sha256')
    except (ValueError, TypeError, KeyError) as exc:
        odd_fault = str(exc)

if args.require_odd:
    subscriptions.append(node.create_subscription(String, '/project/odd/status', receive_odd, 10))

def check_odd(admission=False):
    if not args.require_odd:
        return
    if odd_fault:
        raise RuntimeError(odd_fault)
    if node.count_publishers('/project/odd/status') != 1:
        raise RuntimeError('Expected exactly one ODD status publisher')
    now = time.monotonic()
    if odd_progress is None or now - odd_progress >= odd_timeout:
        raise RuntimeError('ODD heartbeat stopped advancing')
    require_status(odd_status, odd_received, now,
                   'short' if args.profile == 'straight' else 'corner',
                   odd_timeout, admission=admission)
    if odd_hash != odd_policy_hash:
        raise RuntimeError('ODD config differs from local verifier policy')

mission_active = False
for key, topic, msgtype, qos in [
    ('mode', '/api/operation_mode/state', OperationModeState, latched),
    ('route', '/api/routing/state', RouteState, latched),
    ('odom', '/localization/kinematic_state', Odometry, qos_profile_sensor_data),
    ('trajectory', '/planning/trajectory', Trajectory, qos_profile_sensor_data),
    ('limit', '/planning/scenario_planning/max_velocity', VelocityLimit, qos_profile_sensor_data),
]:
    subscriptions.append(node.create_subscription(msgtype, topic, lambda msg, k=key: latest.update({k: (msg, time.monotonic())}), qos))
pub = node.create_publisher(VelocityLimit, '/planning/scenario_planning/max_velocity_default', latched)
def publish_limit():
    msg = VelocityLimit(max_velocity=target_speed_mps, sender='town01_odd')
    pub.publish(msg)
timer = node.create_timer(1.0, publish_limit)
def spin_for(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if mission_active:
            check_odd()
def call_mode(name):
    client = node.create_client(ChangeOperationMode, '/api/operation_mode/' + name)
    if not client.wait_for_service(timeout_sec=5):
        raise RuntimeError('Service unavailable: ' + name)
    future = client.call_async(ChangeOperationMode.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=10)
    if not future.done():
        raise RuntimeError('Service timeout: ' + name)
    response = future.result()
    print(json.dumps(dict(event='service', name=name, response=str(response), time=time.time())), flush=True)
    if not response.status.success:
        raise RuntimeError(str(response.status))

client = carla.Client('127.0.0.1', 2000)
client.set_timeout(5)
world = client.get_world()
world.wait_for_tick(5)  # passive: bridge owns ticks
actors = [a for a in world.get_actors().filter('vehicle.*') if a.attributes.get('role_name') == 'ego_vehicle']
assert len(actors) == 1, 'Need exactly one ego'
ego = actors[0]
weather = world.get_weather()
assert world.get_map().name.endswith('/Town01')
assert weather.precipitation == 0 and weather.sun_altitude_angle > 0
start_location = ego.get_location()
waypoint = world.get_map().get_waypoint(start_location)
lane = (waypoint.road_id, waypoint.lane_id)
allowed_corner_lanes = [(0, 1), (11, -1), (8, 1)]
visited_lanes = []
start_yaw = ego.get_transform().rotation.yaw
max_heading_change = 0.0
spin_for(4)
assert set(latest) >= {'mode','route','odom','trajectory','limit'}, 'Missing required messages: ' + str(latest.keys())
assert latest['mode'][0].is_autonomous_mode_available
assert latest['route'][0].state == RouteState.SET
assert latest['limit'][0].max_velocity <= target_speed_mps + 0.01
assert latest['trajectory'][0].points
assert max(abs(p.longitudinal_velocity_mps) for p in latest['trajectory'][0].points) <= target_speed_mps + 0.01
attempted = False
passed = False
max_speed = 0
max_lateral = 0
try:
    check_odd(admission=True)
    attempted = True
    call_mode('change_to_autonomous')
    mission_active = True
    deadline = time.monotonic() + args.timeout
    while time.monotonic() < deadline:
        spin_for(1)
        loc = ego.get_location()
        velocity = ego.get_velocity()
        speed = math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2)
        wp = world.get_map().get_waypoint(loc)
        segment = (wp.road_id, wp.lane_id)
        if not visited_lanes or visited_lanes[-1] != segment:
            visited_lanes.append(segment)
        yaw = ego.get_transform().rotation.yaw
        heading_change = abs((yaw - start_yaw + 180.0) % 360.0 - 180.0)
        max_heading_change = max(max_heading_change, heading_change)
        lateral = math.hypot(loc.x-wp.transform.location.x,loc.y-wp.transform.location.y)
        max_speed = max(max_speed, speed)
        max_lateral = max(max_lateral, lateral)
        record = dict(event='mission_sample', time=time.time(), frame=world.get_snapshot().frame,
                      ego_id=ego.id, x=loc.x, y=loc.y, speed=speed, road=wp.road_id,
                      lane=wp.lane_id, lateral=lateral, route_state=latest['route'][0].state,
                      mode=latest['mode'][0].mode, yaw=yaw,
                      heading_change=heading_change)
        print(json.dumps(record), flush=True)
        assert speed <= maximum_speed_mps + 1e-6, 'ODD speed exceeded'
        if args.profile == 'straight':
            assert segment == lane and not wp.is_junction, 'Left selected straight lane'
        else:
            assert segment in allowed_corner_lanes, 'Left selected corner route: ' + str(segment)
        assert lateral < maximum_lateral_m, 'Lane centering exceeded ODD limit'
        assert time.monotonic()-latest['odom'][1] < 2, 'Odometry stale'
        if latest['route'][0].state == RouteState.ARRIVED and speed < 0.1:
            displacement = start_location.distance(ego.get_location())
            assert displacement >= args.min_displacement, 'Mission displacement below minimum'
            if args.profile == 'corner':
                assert max_heading_change >= 70.0, 'The expected corner was not observed'
            passed = True
            break
finally:
    mission_active = False
    if attempted:
        call_mode('change_to_stop')
    print(json.dumps(dict(event='mission_result', result='PASS' if passed else 'FAIL',
                          max_speed=max_speed, max_lateral=max_lateral,
                          displacement=start_location.distance(ego.get_location()),
                          profile=args.profile, max_heading_change=max_heading_change,
                          visited_lanes=visited_lanes)), flush=True)
    node.destroy_node()
    rclpy.shutdown()
raise SystemExit(0 if passed else 1)
