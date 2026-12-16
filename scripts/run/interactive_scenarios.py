"""Town03 fixture and evidence runner. Autoware retains all authority over Ego."""
import fcntl
import json
import math
import os
import sys
from pathlib import Path
import time
import uuid

from autoware_adapi_v1_msgs.msg import OperationModeState, RouteState
from autoware_planning_msgs.msg import LaneletRoute
import carla
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from tier4_control_msgs.msg import IsPaused

from drive_stop_coordinator import Coordinator
from mode_observation import PhysicalStopWindow, carla_ego_snapshot

LOG = Path('/interactive_logs')
PROJECT = Path('/project')
sys.path.insert(0, str(PROJECT / 'src'))
CONFIG = PROJECT / 'config/demos/town03_scenarios.json'
REQUEST = LOG / 'scenario.request.json'
STATUS = LOG / 'scenario-status.json'
RESOURCES = LOG / 'scenario-resources.json'
DRIVE_REQUEST = LOG / 'ui-command.request'
WEATHER = ('cloudiness', 'precipitation', 'precipitation_deposits', 'wetness')


def read(path):
    try:
        return json.loads(path.read_text())
    except FileNotFoundError:
        return {}


def atomic(path, data):
    temp = path.with_name(f'.{path.name}.{os.getpid()}.tmp')
    temp.write_text(json.dumps(data, ensure_ascii=False) + '\n')
    temp.replace(path)


def append(path, data):
    with path.open('a') as stream:
        stream.write(json.dumps(data, ensure_ascii=False) + '\n')


def xy(location):
    return location.x, -location.y


class ScenarioRunner(Node):
    def __init__(self):
        super().__init__('town03_scenario_runner')
        self.config = read(CONFIG)
        self.coordinator = Coordinator(LOG)
        self.client = carla.Client('127.0.0.1', 2000)
        self.client.set_timeout(2.0)
        self.world = self.client.get_world()
        if not self.world.get_map().name.endswith('/' + self.config['map']):
            raise RuntimeError('Scenario fixtures require the configured Town03 world')
        self.map = self.world.get_map()
        self.resources = read(RESOURCES)
        self.run = None
        self.active = {}     # applied scenario -> variant
        self.waiting = []    # (scenario, vehicle) whose place is not free yet
        self.displaced = 0   # moving cars left out in favour of stationary ones
        self.next_retry = 0.0
        self.ring_traffic = None
        self.ring_error = None
        self.phase = 'RECOVERY_REQUIRED' if self.resources else 'IDLE'
        self.reason = 'Reset previous scenario resources under HOLD' if self.resources else ''
        self.mode = self.paused = self.route = self.route_state = None
        self.sample = None
        self.last_frame = None
        self.last_frame_at = 0.0
        self.stop_window = PhysicalStopWindow(speed_limit=self.config['physical_stop_mps'])
        self.stopped = False
        self.last_status = 0.0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic, msg, name, qos in (
            ('/api/operation_mode/state', OperationModeState, 'mode', latched),
            ('/control/vehicle_cmd_gate/is_paused', IsPaused, 'paused', latched),
            ('/planning/mission_planning/route', LaneletRoute, 'route', latched),
            ('/api/routing/state', RouteState, 'route_state', latched),
        ):
            self.create_subscription(msg, topic, lambda m, n=name: setattr(self, n, m), qos)
        self.create_timer(.15, self.tick)
        self.status()

    def log(self, event, **data):
        entry = dict(event=event, phase=self.phase, wall=time.time(), **data)
        if self.sample:
            entry.update(sim_s=self.sample['sim_time'], position=list(xy(self.sample['position'])),
                         speed_mps=self.sample['speed'])
        if self.run:
            entry.update(scenario=self.run['id'], run_id=self.run['key'], variant=self.run['variant'])
            append(LOG / f"scenario-{self.run['key']}.jsonl", entry)
        append(LOG / 'scenario-events.jsonl', entry)

    def status(self):
        run = self.run or {}
        physical_hold = self.hold()
        atomic(STATUS, dict(phase=self.phase, reason=self.reason, scenario=run.get('id'),
                            variant=run.get('variant'), run_id=run.get('key'),
                            peak_speed_mps=run.get('peak'), evidence=run.get('stages', []),
                            current_step=(run.get('stages') or [''])[-1],
                            applied=self.phase in ('READY', 'WEATHER_ARMED', 'WEATHER_ACTIVE'),
                            can_apply=True, can_reset=self.replaceable(),
                            scenarios=sorted(self.active), waiting=len(self.waiting),
                            displaced=self.displaced,
                            physical_hold=physical_hold, updated_at=time.time()))

    def transition(self, phase, reason=''):
        self.phase, self.reason = phase, reason
        self.log('phase', reason=reason)
        self.status()

    def fact(self, fact, **details):
        if fact not in self.run['facts']:
            self.run['facts'].add(fact)
            self.run['stages'].append(fact)
            self.log('evidence', name=fact, **details)

    def save_resources(self):
        atomic(RESOURCES, self.resources)

    def cleanup_hold(self, state=None):
        if state is None:
            state = read(LOG / 'mode-coordinator.json')
        return (self.stopped and bool(self.mode) and bool(self.paused) and
                time.monotonic() - self.last_frame_at < .6 and
                self.mode.mode == OperationModeState.STOP and
                not self.mode.is_in_transition and self.paused.data and
                state.get('state') == 'HOLD' and not state.get('pending'))

    def replaceable(self):
        """Vehicles may change at any time, except during the preset's own rain response."""
        return self.phase != 'WEATHER_ACTIVE' or self.cleanup_hold()

    def hold(self):
        state = read(LOG / 'mode-coordinator.json')
        return bool(state.get('confirmed') and self.cleanup_hold(state))

    def weather(self, values):
        weather = self.world.get_weather()
        for name, value in values.items():
            setattr(weather, name, value)
        self.world.set_weather(weather)

    def restore(self, scenarios=None):
        """Remove the vehicles of these scenarios, or of all of them."""
        if not self.resources:
            return
        owned = self.resources['scenarios']
        scenarios = set(owned if scenarios is None else scenarios)
        if '2' in scenarios and not self.replaceable():
            raise RuntimeError('2번 시나리오의 비 대응이 끝난 뒤 다시 누르세요')
        if self.resources['world_id'] != str(self.world.id):
            raise RuntimeError('Cannot restore resources in a different CARLA world')
        self.waiting = [row for row in self.waiting if row[0] not in scenarios]
        if '1' in scenarios and self.ring_traffic:
            self.ring_traffic.stop()
            self.ring_traffic = None
        if '2' in scenarios:
            from passenger.weather_handoff import cancel_preset
            cancel_preset(self.coordinator, self.resources.get('event_id'))
        for scenario in scenarios & set(owned):
            for name in tuple(owned[scenario]['actors']):
                self.remove(scenario, name)
            del owned[scenario]
            self.active.pop(scenario, None)
            self.save_resources()
        if '2' in scenarios:
            if self.resources.get('weather_applied') and not self.resources.get('weather_restored'):
                self.weather(self.resources['weather'])
            for key in ('event_id', 'weather_applied', 'weather_restored', 'weather'):
                self.resources.pop(key, None)
        if not owned:
            RESOURCES.unlink(missing_ok=True)
            self.resources = {}

    def remove(self, scenario, name):
        row = self.resources['scenarios'][scenario]
        actor = self.world.get_actor(row['actors'][name])
        if actor and actor.attributes.get('role_name') != row['role']:
            raise RuntimeError(f'Preset does not own actor {actor.id}')
        if actor and not actor.destroy():
            raise RuntimeError(f'Could not remove preset vehicle {actor.id}')
        del row['actors'][name]
        self.save_resources()

    def begin_apply(self, request):
        """Show exactly the selected scenarios. Ego, its Route and its mode are never touched."""
        wanted = {str(i): request['variant'] if str(i) == '3' else 'open'
                  for i in request['scenarios']}
        kept = {i for i, variant in wanted.items() if self.active.get(i) == variant
                and not (i == '1' and self.ring_traffic is None)}
        if kept == set(wanted) == set(self.active):
            kept = set()   # the same selection again places everything anew
        self.restore(set(self.resources.get('scenarios', {})) - kept)
        iteration = read(LOG / 'iteration-state.json').get('iteration', 0)
        if '2' not in kept:
            self.run = dict(key=uuid.uuid4().hex[:12], facts=set(), stages=[], peak=0.0,
                            fixture=self.config['scenarios'].get('2'), pose_iteration=iteration,
                            # A trip that is already under way does not get the rain event.
                            previous_passenger_id=read(
                                LOG / 'passenger-simple-status.json').get('request_id'))
        self.run.update(id='+'.join(sorted(wanted)), variant=request['variant'])
        self.resources.setdefault('world_id', str(self.world.id))
        owned = self.resources.setdefault('scenarios', {})
        self.displaced = 0
        # Stationary cars first: they take precedence over the moving cars of scenario 2.
        for scenario in sorted(set(wanted) - kept, key=lambda i: (i == '2', i)):
            variant = wanted[scenario]
            owned[scenario] = dict(role=f"town03_scenario_{scenario}_{uuid.uuid4().hex[:8]}",
                                   variant=variant, actors={})
            self.active[scenario] = variant
            self.save_resources()
            fixture = self.config['scenarios'][scenario]
            if 'ring_traffic' in fixture:
                from roundabout_traffic import RoundaboutTraffic
                self.ring_error = None
                self.ring_traffic = RoundaboutTraffic(
                    fixture['ring_traffic'], lambda reason: setattr(self, 'ring_error', reason))
            for item in fixture['actors']:
                if item.get('variant', 'open') in ('open', variant):
                    self.place(scenario, item)
        self.log('fixture_verified', scenarios=owned, waiting=len(self.waiting), iteration=iteration)
        guide = '\n'.join(filter(None, (self.config['scenarios'][i].get('guide') for i in sorted(wanted))))
        if '2' in kept and self.phase in ('WEATHER_ARMED', 'WEATHER_ACTIVE', 'PASS', 'INCOMPLETE'):
            self.status()
        else:
            self.transition('WEATHER_ARMED' if '2' in wanted else 'READY', guide)

    def place(self, scenario, item):
        """Spawn one vehicle, or keep it waiting until its place is free."""
        if scenario == '2':
            if any(math.dist(item['pose'][:2], other['pose'][:2]) < 7.0
                   for i, variant in self.active.items() if i not in ('1', '2')
                   for other in self.config['scenarios'][i]['actors']
                   if other.get('variant', 'open') in ('open', variant)):
                self.displaced += 1
                return
        actor = self.spawn(scenario, item)
        if actor is None:
            self.waiting.append((scenario, item))
        elif scenario == '1':
            self.ring_traffic.add(actor.id)
        elif scenario == '2':
            self.start_traffic(actor.id, self.config['scenarios']['2']['traffic_speed_mps'])

    def make_room(self, pose):
        cars = self.resources['scenarios'].get('2', {}).get('actors', {})
        for name, actor_id in tuple(cars.items()):
            actor = self.world.get_actor(actor_id)
            if actor and math.dist(pose[:2], xy(actor.get_location())) < 7.0:
                self.remove('2', name)
                self.displaced += 1

    def too_close(self, pose):
        """A car must not appear where Ego cannot stop comfortably in front of it."""
        ego = next((a for a in self.world.get_actors().filter('vehicle.*')
                    if a.attributes.get('role_name') == 'ego_vehicle'), None)
        if ego is None:
            return False
        transform, speed = ego.get_transform(), ego.get_velocity().length()
        x, y = xy(transform.location)
        dx, dy, yaw = pose[0] - x, pose[1] - y, -math.radians(transform.rotation.yaw)
        ahead = dx * math.cos(yaw) + dy * math.sin(yaw)
        side = abs(dy * math.cos(yaw) - dx * math.sin(yaw))
        distance = math.hypot(dx, dy)
        return distance < 8.0 or (ahead > 0 and side < 2.5 + .15 * ahead and
                                  distance < 10.0 + 1.5 * speed + speed ** 2 / 3.0)

    def spawn(self, scenario, item):
        px, py, pz, yaw = item['pose']
        bp = self.world.get_blueprint_library().find(item['type'])
        if not item['type'].startswith('vehicle.') or not bp.has_attribute('role_name'):
            raise RuntimeError('Only identifiable preset vehicles can be spawned')
        row = self.resources['scenarios'][scenario]
        bp.set_attribute('role_name', row['role'])
        wp = self.map.get_waypoint(carla.Location(px, -py, pz))
        if wp is None or math.dist((px, py), xy(wp.transform.location)) > .6:
            raise RuntimeError(f"{item['name']} is outside the selected CARLA driving lane")
        tf = carla.Transform(carla.Location(px, -py, pz + .30), carla.Rotation(yaw=-yaw))
        if self.too_close(item['pose']):
            return None
        if scenario not in ('1', '2'):
            self.make_room(item['pose'])
        actor = self.world.try_spawn_actor(bp, tf)
        if actor is None:
            return None
        row['actors'][item['name']] = actor.id
        self.save_resources()
        actor.apply_control(carla.VehicleControl(brake=1.0, hand_brake=True))
        self.log('actor_spawn', name=item['name'], actor_id=actor.id, pose=item['pose'])
        return actor

    def start_traffic(self, actor_id, speed_mps):
        if not math.isfinite(speed_mps) or speed_mps <= 0:
            raise ValueError('Preset Traffic Manager speed must be positive and finite')
        commands = LOG / 'traffic-manager-commands.jsonl'
        if not commands.is_file():
            raise RuntimeError('Traffic Manager command file is unavailable')
        append(commands, dict(actor_id=actor_id, speed_kmh=speed_mps * 3.6,
                              leading_distance_m=7.0, activate_autopilot=True))

    def route_uuid(self):
        return bytes(self.route.uuid.uuid).hex() if self.route else None

    def route_goal(self):
        p = self.route.goal_pose.position
        return p.x, p.y

    def gui_status(self):
        path = LOG / 'ui-command.status'
        return path.read_text() if path.exists() else ''

    def gui_idle(self):
        return not DRIVE_REQUEST.exists() and not self.gui_status().startswith(('RUNNING ', 'QUEUED '))

    def arm_passenger_weather(self):
        if self.resources.get('weather_applied'):
            return
        passenger = read(LOG / 'passenger-simple-status.json')
        request_id = passenger.get('request_id')
        if not request_id or request_id == self.run['previous_passenger_id']:
            return
        if passenger.get('state') in ('BLOCKED', 'BLOCKED_WEATHER', 'CANCELLED', 'COMPLETED'):
            self.run['previous_passenger_id'] = request_id
            self.run.pop('departure', None)
            self.reason = 'Waiting for a new manual passenger call'
            return
        if passenger.get('passenger_onboard') is not True:
            return
        self.reason = 'Passenger boarded. Waiting for departure on the destination Route'
        route_uuid = self.route_uuid()
        coordinator = read(LOG / 'mode-coordinator.json')
        ownership = coordinator.get('route_ownership') or {}
        lease = ownership.get('lease') or {}
        if not (passenger.get('passenger_leg') == 'dropoff' and passenger.get('target') == 'dropoff'
                and passenger.get('weather_departure_ready') is True
                and route_uuid and passenger.get('route_uuid') == route_uuid
                and self.route_state and self.route_state.state == RouteState.SET
                and coordinator.get('state') == 'DRIVING' and not coordinator.get('pending')
                and lease.get('family') == 'normal' and lease.get('phase') == 'ACTIVE'
                and ownership.get('route_uuid') == list(self.route.uuid.uuid)
                and lease.get('epoch') == coordinator.get('epoch')
                and self.mode and self.mode.mode == OperationModeState.AUTONOMOUS
                and self.mode.is_autoware_control_enabled and not self.mode.is_in_transition
                and self.paused and not self.paused.data):
            self.run.pop('departure', None)
            return
        position = xy(self.sample['position'])
        departure = self.run.get('departure')
        if not departure or departure[:2] != (request_id, route_uuid):
            self.run['departure'] = (request_id, route_uuid, position)
            return
        if (self.sample['speed'] <= .3 or
                math.dist(position, departure[2]) < self.run['fixture']['rain_after_pickup_m']):
            return
        destination = self.route_goal()
        self.fact('passenger_boarded', request_id=request_id)
        self.fact('passenger_destination_departure', route_uuid=route_uuid, destination=destination)
        from coordinator_deployment import verify_permit
        from passenger.weather_handoff import register
        from route_ownership import _plain
        permit = read(LOG / 'mode-coordinator.enabled')
        if permit.get('scope') != 'interactive_gui' or not verify_permit(LOG, coordinator['epoch']):
            self.reason = 'Waiting for an active GUI Drive and weather handoff permit'
            return
        if request_id in coordinator.get('preset_rain_passengers', []):
            self.transition('INCOMPLETE', 'This passenger trip already used its rain event')
            return
        baseline = self.world.get_weather()
        if baseline.precipitation >= 10.0:
            self.transition('INCOMPLETE', 'Weather is already rainy; preset did not modify it')
            return
        event_id = self.run['key']
        register(self.coordinator, event_id=event_id, request_id=request_id,
                 route_uuid=list(self.route.uuid.uuid), generation=lease['generation'],
                 goal=_plain(self.route.goal_pose), epoch=coordinator['epoch'],
                 iteration=self.run['pose_iteration'])
        self.run.update(passenger_request_id=request_id, destination=destination,
                        rain_wall=time.time(), deadline=time.monotonic() + self.run['fixture']['timeout_s'])
        self.resources.update(event_id=event_id, weather_applied=True,
                              weather={key: getattr(baseline,key) for key in WEATHER})
        self.save_resources()
        self.transition('WEATHER_ACTIVE', 'Waiting for the existing weather workflow to stop')
        self.weather(self.run['fixture']['rain'])
        self.fact('rain_started')

    def observe_passenger_weather(self):
        if time.monotonic() > self.run['deadline']:
            self.transition('INCOMPLETE', 'Weather stop, recovery or arrival timed out')
            return
        self.run['peak'] = max(self.run['peak'], self.sample['speed'])
        coordinator = read(LOG / 'mode-coordinator.json')
        weather = read(LOG / 'gui-weather-status.json')
        mission = coordinator.get('weather_mission') or {}
        event = coordinator.get('preset_passenger_weather') or {}
        if event.get('id') != self.run['key'] or event.get('phase') == 'CANCELLED':
            self.transition('INCOMPLETE', 'Weather recovery was cancelled; a new Drive is required')
            return
        same_mission = (weather.get('wall', 0) >= self.run['rain_wall'] and
                        weather.get('mission_id') and weather['mission_id'] == mission.get('mission_id'))
        if not same_mission:
            return
        if weather.get('event') == 'BLOCKED':
            self.transition('INCOMPLETE', weather.get('reason') or 'Native weather workflow blocked')
            return
        if ('weather_cleared' not in self.run['facts'] and mission.get('phase') == 'WEATHER_HOLD'
                and coordinator.get('confirmed') and self.hold()):
            if mission.get('stop_strategy') == 'SHOULDER_STOP':
                self.fact('weather_shoulder_stop')
            else:
                self.fact('weather_fallback_stop', strategy=mission.get('stop_strategy'))
            stopped = self.run.setdefault('wet_stop_since', self.sample['sim_time'])
            if self.sample['sim_time'] - stopped >= self.run['fixture']['wet_hold_s']:
                self.weather(self.resources['weather'])
                self.resources['weather_restored'] = True
                self.save_resources()
                self.fact('weather_cleared')
                self.reason = 'Waiting for native weather recovery on the passenger destination Route'
        elif 'weather_cleared' not in self.run['facts']:
            self.run.pop('wet_stop_since', None)
        if 'weather_cleared' not in self.run['facts']:
            return
        same_destination = self.route and math.dist(self.route_goal(), self.run['destination']) < .25
        if same_destination and coordinator.get('state') == 'DRIVING' and self.sample['speed'] > .3:
            self.fact('weather_resumed', route_uuid=self.route_uuid())
        passenger = read(LOG / 'passenger-simple-status.json')
        if (passenger.get('request_id') == self.run['passenger_request_id'] and
                passenger.get('state') == 'COMPLETED' and passenger.get('target') == 'dropoff'
                and passenger.get('hold_confirmed')):
            self.fact('passenger_dropoff')
        if (same_destination and self.route_state and self.route_state.state == RouteState.ARRIVED
                and self.hold() and 'weather_resumed' in self.run['facts']):
            self.fact('goal_arrived_and_hold')
        if {'goal_arrived_and_hold', 'passenger_dropoff'} <= self.run['facts']:
            missing = {'weather_shoulder_stop', 'weather_resumed'} - self.run['facts']
            self.transition('INCOMPLETE' if missing else 'PASS',
                            'Missing physical evidence: ' + ', '.join(sorted(missing)) if missing else '')

    def dispatch(self, request):
        action = request['action']
        if action == 'apply':
            selected = request.get('scenarios')
            if (not selected or not {str(i) for i in selected} <= set(self.config['scenarios'])
                    or request.get('variant') not in ('open', 'blocked')):
                raise ValueError('Invalid preset selection')
            self.begin_apply(request)
        elif action == 'reset':
            self.restore()
            self.run = None
            self.transition('IDLE')
        else:
            raise ValueError('Unknown preset command')

    def advance(self):
        state = read(LOG / 'iteration-state.json')
        iteration = state.get('iteration', 0)
        if self.ring_error:
            error, self.ring_error, self.ring_traffic = self.ring_error, None, None
            self.reason = '1번의 도는 차가 멈췄습니다. 다시 적용하세요: ' + error
            self.log('ring_traffic_stopped', reason=error)
        if self.waiting and time.monotonic() >= self.next_retry:
            self.next_retry = time.monotonic() + 1.0
            rows, self.waiting = self.waiting, []
            for scenario, item in rows:
                self.place(scenario, item)
        if self.phase in ('READY', 'WEATHER_ARMED'):
            # The native 2D Pose tool owns all later Start changes. Observe a
            # completed move without republishing a Pose or touching actors.
            if iteration != self.run['pose_iteration']:
                self.run.pop('departure', None)
                if state.get('phase') == 'READY_FOR_GOAL' and self.hold() and self.gui_idle():
                    self.run['pose_iteration'] = iteration
                    self.log('manual_pose_applied', iteration=iteration)
            elif self.phase == 'WEATHER_ARMED' and self.sample:
                self.arm_passenger_weather()
        elif self.phase == 'WEATHER_ACTIVE' and self.sample:
            self.observe_passenger_weather()

    def tick(self):
        try:
            self.sample = carla_ego_snapshot(self.world, self.last_frame, wait=False)
            if self.sample:
                self.last_frame = self.sample['frame']
                self.last_frame_at = time.monotonic()
                ok = (self.mode and self.mode.mode == OperationModeState.STOP and
                      not self.mode.is_in_transition and self.paused and self.paused.data)
                self.stopped = self.stop_window.update(self.sample, ok, time.monotonic())
            # While a 2D Pose is being applied the bridge restarts; place cars right after it.
            if REQUEST.exists() and not self.gui_status().startswith(('RUNNING apply', 'QUEUED apply')):
                try:
                    request = read(REQUEST)
                    REQUEST.unlink(missing_ok=True)
                    self.dispatch(request)
                except (ValueError, RuntimeError, KeyError, OSError) as error:
                    REQUEST.unlink(missing_ok=True)
                    self.reason = str(error)
                    self.log('command_rejected', reason=self.reason)
                    self.status()
            self.advance()
        except (RuntimeError, OSError, KeyError, ValueError) as error:
            self.log('error', reason=str(error))
            self.transition('FAILED', str(error))
        if time.monotonic() - self.last_status >= 1:
            self.status()
            self.last_status = time.monotonic()


def main():
    with (LOG / 'scenario-runtime.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return
        rclpy.init()
        node = ScenarioRunner()
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
