"""Drive a running interactive session the way the RViz panel does, and record it.

Every command uses an existing interface: the RViz topics, the panel's request
files and the scenario service. Autoware alone controls Ego.
"""
import json
import math
from pathlib import Path
import time
import uuid

import carla
import rclpy
from autoware_perception_msgs.msg import DetectedObjects, ObjectClassification
from autoware_planning_msgs.msg import LaneletRoute
from autoware_simulation_msgs.msg import SimulatedObject
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

LOG = Path('/interactive_logs')
CONFIG = Path('/project/config/demos/town03_scenarios.json')


class SetupError(RuntimeError):
    """The situation could not be created, so nothing was tested."""


def read(name):
    try:
        return json.loads((LOG / name).read_text())
    except (FileNotFoundError, ValueError):
        return {}


def box_gap(a, b):
    """Shortest horizontal distance between the outlines of two actors."""
    def corners(actor):
        e, box = actor.bounding_box.extent, actor.bounding_box.location
        points = [actor.get_transform().transform(carla.Location(box.x + i * e.x, box.y + j * e.y, 0))
                  for i, j in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
        return [(p.x, p.y) for p in points]

    def to_segment(p, q, r):
        dx, dy = r[0] - q[0], r[1] - q[1]
        f = max(0, min(1, ((p[0] - q[0]) * dx + (p[1] - q[1]) * dy) / (dx * dx + dy * dy or 1)))
        return math.hypot(q[0] + f * dx - p[0], q[1] + f * dy - p[1])
    first, second = corners(a), corners(b)
    return min(to_segment(p, q[i], q[(i + 1) % 4])
               for s, q in ((first, second), (second, first)) for p in s for i in range(4))


class Session:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node('integration_test')
        self.client = carla.Client('127.0.0.1', 2000)
        self.client.set_timeout(20)
        self.world = self.client.get_world()
        self.map = self.world.get_map()
        self.route = None
        self.centerpoint = []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(LaneletRoute, '/planning/mission_planning/route',
                                      lambda m: setattr(self, 'route', m), latched)
        self.node.create_subscription(
            DetectedObjects, '/perception/object_recognition/detection/centerpoint/objects',
            lambda m: setattr(self, 'centerpoint', (m.header.frame_id, m.objects)),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.05)

    def wait(self, test, seconds, what):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.spin(.5)
            if test():
                return
        raise SetupError(f'{what}: no result within {seconds} s')

    def publish(self, kind, topic, message):
        publisher = self.node.create_publisher(kind, topic, 1)
        self.wait(lambda: publisher.get_subscription_count() > 0, 10, f'subscriber of {topic}')
        publisher.publish(message)
        self.spin(1)
        self.node.destroy_publisher(publisher)

    def ego(self):
        for actor in self.world.get_actors().filter('vehicle.*'):
            if actor.attributes.get('role_name') == 'ego_vehicle':
                return actor
        raise SetupError('Ego vehicle not found in CARLA')

    def exists(self, actor):
        """CARLA keeps returning a destroyed actor by ID, so look at the live list."""
        return any(a.id == actor.id for a in self.world.get_actors())

    def command(self, text):
        (LOG / 'ui-command.request').write_text(text)

    # ---- what the operator does in RViz ----

    def pose(self, target, x, y, degrees):
        target.position.x, target.position.y = float(x), float(y)
        target.orientation.z = math.sin(math.radians(degrees) / 2)
        target.orientation.w = math.cos(math.radians(degrees) / 2)

    def start(self, x, y, degrees):
        """2D Pose Estimate."""
        before = read('iteration-state.json').get('iteration', 0)
        for attempt in range(3):
            message = PoseWithCovarianceStamped()
            message.header.frame_id = 'map'
            self.pose(message.pose.pose, x, y, degrees)
            self.publish(PoseWithCovarianceStamped, '/interactive/start_pose', message)
            try:
                self.wait(lambda: read('iteration-state.json').get('iteration', 0) > before and
                          read('iteration-state.json').get('phase') == 'READY_FOR_GOAL',
                          60, 'Start placement')
                self.spin(8)
                return
            except SetupError:
                if attempt == 2:
                    raise

    def goal(self, x, y, degrees):
        """2D Goal Pose, then wait for an accepted Route."""
        old = bytes(self.route.uuid.uuid) if self.route else None
        message = PoseStamped()
        message.header.frame_id = 'map'
        self.pose(message.pose, x, y, degrees)
        self.publish(PoseStamped, '/interactive/goal_pose', message)
        self.wait(lambda: self.route and bytes(self.route.uuid.uuid) != old, 30, 'Route for the Goal')
        self.spin(4)

    def drive(self):
        self.command('drive')
        self.wait(lambda: read('mode-coordinator.json').get('state') == 'DRIVING', 60, 'Drive')

    def hold(self):
        self.command('hold')
        self.wait(lambda: read('mode-coordinator.json').get('state') == 'HOLD' and
                  self.ego().get_velocity().length() < .1, 60, 'Hold')

    def presets(self, numbers):
        """Scenario buttons and the apply button."""
        old = read('scenario-status.json').get('run_id')
        request = dict(action='apply', scenarios=numbers, variant='open')
        (LOG / 'scenario.request.json').write_text(json.dumps(request))

        def applied():
            status = read('scenario-status.json')
            if status.get('phase') == 'FAILED':
                raise SetupError('Scenario service: ' + status.get('reason', ''))
            return status.get('run_id') not in (None, old) and status.get('applied')
        self.wait(applied, 60, 'Scenario presets')
        self.spin(3)

    def reset_presets(self):
        (LOG / 'scenario.request.json').write_text(json.dumps(dict(action='reset')))
        self.wait(lambda: read('scenario-status.json').get('phase') == 'IDLE', 30, 'Scenario reset')

    def place(self, kind, x, y, degrees, speed):
        """2D Dummy Car / Pedestrian tool. Returns the new CARLA actor."""
        pattern = 'vehicle.*' if kind == 'car' else 'walker.*'
        before = {a.id for a in self.world.get_actors().filter(pattern)}
        message = SimulatedObject()
        message.header.frame_id = 'map'
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.id.uuid = list(uuid.uuid4().bytes)
        message.action = SimulatedObject.ADD
        message.classification.label = (
            ObjectClassification.CAR if kind == 'car' else ObjectClassification.PEDESTRIAN)
        self.pose(message.initial_state.pose_covariance.pose, x, y, degrees)
        message.initial_state.twist_covariance.twist.linear.x = float(speed)
        topic = '/interactive/vehicle/placement' if kind == 'car' else '/interactive/pedestrian/placement'
        publisher = getattr(self, '_' + kind, None) or self.node.create_publisher(SimulatedObject, topic, 10)
        setattr(self, '_' + kind, publisher)
        self.wait(lambda: publisher.get_subscription_count() > 0, 10, f'subscriber of {topic}')
        publisher.publish(message)
        end = time.monotonic() + 8
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.05)
            for actor in self.world.get_actors().filter(pattern):
                if actor.id not in before and math.dist(
                        (actor.get_location().x, -actor.get_location().y), (x, y)) < 5:
                    return actor
        return None

    def call(self, points):
        """Passenger panel: pickup followed by one or more destinations."""
        def pose(p):
            return dict(frame_id='map', x=float(p[0]), y=float(p[1]), z=0., qx=0., qy=0., qz=0., qw=1.)
        data = dict(schema_version=2 if len(points) > 2 else 1, event='PASSENGER_CALL_REQUESTED', pickup=pose(points[0]), dropoff=pose(points[-1]),
                    execution_authorized=False, source='integration_test')
        if len(points) > 2:
            data['waypoints'] = [pose(p) for p in points[1:-1]]
        for attempt in range(1, 5):
            # Right after a Start the car may not be settled; the operator presses Call again.
            data['request_id'] = call_id = str(uuid.uuid4())
            self.publish(String, '/interactive/passenger/request', String(data=json.dumps(data)))
            self.wait(lambda: read('passenger-simple-status.json').get('request_id') == call_id,
                      30, 'Passenger call')
            self.spin(6)
            status = read('passenger-simple-status.json')
            if status.get('state') != 'BLOCKED':
                return attempt
            self.spin(6)
        raise SetupError('Passenger call refused: ' + str(status.get('reason')))

    # ---- observation ----

    def spawn_count(self):
        status, resources = read('scenario-status.json'), read('scenario-resources.json')
        config = json.loads(CONFIG.read_text())['scenarios']
        expected = present = 0
        for number, row in resources.get('scenarios', {}).items():
            items = [a for a in config[number]['actors'] if a.get('variant', 'open') in ('open', row['variant'])]
            expected += len(items)
            present += sum(self.world.get_actor(i) is not None for i in row['actors'].values())
        return dict(expected=expected - status.get('displaced', 0), present=present,
                    displaced=status.get('displaced', 0))

    def blocking_cars(self, numbers, start_lane_only):
        """Stationary preset cars on the side of the road that Ego uses."""
        config, cars = json.loads(CONFIG.read_text())['scenarios'], {}
        for number in numbers:
            if number in (1, 2):
                continue
            for item in config[str(number)]['actors']:
                if item.get('variant', 'open') == 'open':
                    x, y, _, heading = item['pose']
                    if start_lane_only is None or start_lane_only(x, y, heading):
                        cars[item['name']] = (x, y, heading)
        return cars

    def sees_with_centerpoint(self, actor):
        """CenterPoint (LiDAR) reports an object at the actor's place."""
        if not self.centerpoint:
            return False
        frame, objects = self.centerpoint
        if frame != 'base_link':
            return False
        ego, rear = self.ego(), 1.4
        inverse = ego.get_transform().get_inverse_matrix()
        p = actor.get_location()
        x = sum(inverse[0][i] * v for i, v in enumerate((p.x, p.y, p.z, 1))) + rear
        y = -sum(inverse[1][i] * v for i, v in enumerate((p.x, p.y, p.z, 1)))
        return any(math.hypot(o.kinematics.pose_with_covariance.pose.position.x - x,
                              o.kinematics.pose_with_covariance.pose.position.y - y) < 2.5
                   for o in objects)

    def ownership_problem(self):
        """The lease must describe the Route that Autoware is driving."""
        state = read('mode-coordinator.json')
        owner, route = state.get('route_ownership') or {}, self.route
        lease = owner.get('lease') or {}
        if state.get('state') != 'DRIVING' or state.get('pending') or owner.get('pending') or not route:
            return None
        if lease.get('phase') != 'ACTIVE':
            return f"lease {lease.get('phase')}"
        if owner.get('route_uuid') != list(route.uuid.uuid):
            return 'owner and Autoware have different Routes'
        if lease.get('epoch') != state.get('epoch'):
            return 'lease belongs to an old epoch'
        return ''
