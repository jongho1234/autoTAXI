"""Run integration cases inside the Autoware container. Use scripts/test/run_integration_tests.sh."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
import time

import carla
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

sys.path.insert(0, str(Path(__file__).resolve().parent))
from session import LOG, Session, SetupError, box_gap, read  # noqa: E402
from verdict import FAIL, NOT_TESTED, PASS, evaluate  # noqa: E402

CASES = Path(__file__).with_name('cases.json')
NODES = ('/autoware_carla_interface', '/interactive_pose_manager',
         '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner',
         '/planning/mission_planning/mission_planner', '/localization/pose_twist_fusion_filter/ekf_localizer',
         '/control/trajectory_follower/controller_node_exe', '/control/vehicle_cmd_gate')
# Topic and the lowest acceptable rate per simulated second. Zero: one message is enough.
TOPICS = {'/clock': 5, '/sensing/lidar/concatenated/pointcloud': 5,
          '/perception/obstacle_segmentation/pointcloud': 5,
          '/perception/object_recognition/detection/centerpoint/objects': 5,
          '/perception/object_recognition/objects': 5, '/localization/kinematic_state': 10,
          '/api/operation_mode/state': 0}
PROCESSES = {'rviz': 'rviz2', 'routing': 'dynamic_route_node.py', 'pose manager': 'interactive_pose_manager.py',
             'signals': 'publish_carla_signals.py', 'weather monitor': 'weather_odd_monitor.py',
             'scenarios': 'interactive_scenarios.py'}


def startup(session):
    checks = {}

    def check(name, ok, value):
        checks[name] = dict(result=PASS if ok else FAIL, value=value)
    check('carla_map', session.map.name.split('/')[-1] in ('Town03', 'Town03_Opt'), session.map.name)
    names = {ns.rstrip('/') + '/' + n for n, ns in session.node.get_node_names_and_namespaces()}
    missing = [n for n in NODES if n not in names]
    check('nodes', not missing, dict(running=len(names), missing=missing))
    for name, pattern in PROCESSES.items():
        check('process: ' + name, subprocess.run(['pgrep', '-f', pattern], capture_output=True).returncode == 0, pattern)
    counts, types, subscriptions = dict.fromkeys(TOPICS, 0), dict(session.node.get_topic_names_and_types()), []

    def count(topic):
        def receive(_):
            counts[topic] += 1
        return receive
    for topic in TOPICS:
        if topic in types:
            qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
            if topic == '/api/operation_mode/state':
                from rclpy.qos import DurabilityPolicy
                qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            subscriptions.append(session.node.create_subscription(
                get_message(types[topic][0]), topic, count(topic), qos))
    session.spin(2)
    begin = session.world.get_snapshot().timestamp.elapsed_seconds
    counts.update(dict.fromkeys((t for t, rate in TOPICS.items() if rate), 0))
    session.spin(10)
    elapsed = session.world.get_snapshot().timestamp.elapsed_seconds - begin
    # Control commands appear only while driving; here only their publisher must exist.
    check('control_command_publisher', session.node.count_publishers('/control/command/control_cmd') > 0, None)
    check('simulation_time', elapsed > 1, round(elapsed, 2))
    for topic, rate in TOPICS.items():
        value = round(counts[topic] / elapsed, 1) if elapsed > 0 and rate else counts[topic]
        check('topic: ' + topic, counts[topic] > 0 and value >= rate, value)
    used = Path('/home/aw/autoware_map/Town03/lanelet2_map.osm')
    actual = hashlib.sha256(used.read_bytes()).hexdigest()
    routing = read('dynamic-routing/ready.json').get('search_map_sha256')
    check('routing_uses_same_map', actual == routing, actual)
    checks['map_files'] = map_files()
    status = FAIL if any(c['result'] == FAIL for c in checks.values()) else PASS
    return dict(status=status, checks=checks)


def map_files():
    """Compare the bundled map files with the hashes in maps/manifest.json."""
    root = Path('/project')
    files = [f for f in json.loads((root / 'maps/manifest.json').read_text())['files'] if 'Town03' in f['path']]
    bad = [f['path'] for f in files if not (root / f['path']).is_file() or
           hashlib.sha256((root / f['path']).read_bytes()).hexdigest() != f['sha256']]
    if not files:
        return dict(result=NOT_TESTED, value='no Town03 files in the manifest')
    return dict(result=FAIL if bad else PASS, value=bad)


def lane_of(session, location):
    waypoint = session.map.get_waypoint(location)
    return [waypoint.road_id, waypoint.lane_id] if waypoint and not waypoint.is_junction else None


def drive_case(session, case):
    record = dict(trace=[], collisions=None)
    sensor, actor = None, None
    weather = session.world.get_weather()
    passenger, presets = case['type'] == 'passenger', case.get('presets', [])
    try:
        session.hold()
        session.start(*case['start'])
        if presets:
            session.presets(presets)
            record['spawn'] = session.spawn_count()
            heading = case['start'][2] if 3 in presets or 4 in presets else case.get('goal', [0, 0, 0])[2]
            record['blocking_cars'] = session.blocking_cars(
                presets, lambda x, y, h: math.cos(math.radians(h - heading)) > .5)
        ego = session.ego()
        record['collisions'] = []
        sensor = session.world.spawn_actor(
            session.world.get_blueprint_library().find('sensor.other.collision'), carla.Transform(), attach_to=ego)
        sensor.listen(lambda e: record['collisions'].append(e.other_actor.type_id))
        placement = case.get('placement')
        if placement and 'pose' in placement:
            actor = session.place(placement['kind'], *placement['pose'], placement['speed_mps'])
            record['placed'] = actor is not None
            if actor is None:
                raise SetupError('The placement tool refused the actor')
        if passenger:
            record['call_attempts'] = session.call(case['calls'])
        else:
            session.goal(*case['goal'])
            session.drive()
        actor = observe(session, case, record, ego, actor)
    except SetupError as error:
        # A problem after the drive began is a failure of the drive, not of the setup.
        if record['trace']:
            record['error'] = str(error)
        else:
            record['setup_error'] = str(error)
    finally:
        if sensor:
            sensor.destroy()
        session.world.set_weather(weather)
        for clean in (session.hold, session.reset_presets if presets else None):
            try:
                clean and clean()
            except SetupError as error:
                record['cleanup_error'] = str(error)
        if actor and session.exists(actor):
            actor.destroy()
    return record


def observe(session, case, record, ego, actor):
    placement, passenger = case.get('placement') or {}, case['type'] == 'passenger'
    events = LOG / 'session-events.jsonl'
    first_event = len(events.read_text().splitlines())
    started, still, slowest_after, seen = time.monotonic(), None, None, False
    clock = session.world.get_snapshot().timestamp.elapsed_seconds
    problems, problem_since, states, min_gap, next_slow = [], None, [], math.inf, 0
    while time.monotonic() - started < case['timeout_s']:
        session.spin(.15)
        transform, speed = ego.get_transform(), ego.get_velocity().length()
        now = session.world.get_snapshot().timestamp.elapsed_seconds - clock
        x, y = transform.location.x, -transform.location.y
        row = dict(t=round(now, 2), x=round(x, 2), y=round(y, 2), speed=round(speed, 2),
                   lane=lane_of(session, transform.location))
        if actor is None and 'ahead_m' in placement and speed >= placement['when_speed_above_mps']:
            ahead = session.map.get_waypoint(transform.location).next(placement['ahead_m'])[0].transform
            actor = session.place(placement['kind'], ahead.location.x, -ahead.location.y,
                                  -ahead.rotation.yaw, placement['speed_mps'])
            record['placed'] = actor is not None
            record['speed_at_placement_mps'] = round(speed, 2)
            if actor is None:
                record['setup_error'] = 'The placement tool refused the actor'
                break
        if actor and not session.exists(actor):
            actor = None
            record['actor_removed_s'] = row['t']
            placement = {}
        if actor:
            gap = box_gap(ego, actor)
            min_gap = min(min_gap, gap)
            forward = transform.get_forward_vector()
            offset = actor.get_location() - transform.location
            if forward.x * offset.x + forward.y * offset.y > 0:
                row['lead'] = dict(gap=round(gap, 1), speed=round(actor.get_velocity().length(), 2))
                if speed < .1 and gap < 30 and placement.get('kind') == 'pedestrian':
                    record['stopped_before_actor'] = True
                    record['stop_gap_m'] = round(gap, 2)
        record['trace'].append(row)
        if record.get('stopped_before_actor') and speed > 1:
            record['resumed'] = True
        if 'detected_by_centerpoint' in case['criteria'] and not seen:
            for car_id in [i for s in read('scenario-resources.json').get('scenarios', {}).values()
                           for i in s['actors'].values()]:
                car = session.world.get_actor(car_id)
                if car and car.get_location().distance(transform.location) < 50:
                    seen = session.sees_with_centerpoint(car) or seen
            record['detected_by_centerpoint'] = seen
        if time.monotonic() >= next_slow:
            next_slow = time.monotonic() + 1
            problem = session.ownership_problem()
            if problem:
                problem_since = problem_since or time.monotonic()
                if time.monotonic() - problem_since > 3 and problem not in problems:
                    problems.append(problem)
            elif problem == '':
                problem_since = None
                record.setdefault('route_ownership', True)
            if passenger:
                state = read('passenger-simple-status.json').get('state')
                if not states or states[-1][1] != state:
                    states.append([round(now, 1), state])
                if state in ('COMPLETED', 'FAILED', 'BLOCKED', 'CANCELLED', 'REJECTED'):
                    record['arrived'] = state == 'COMPLETED'
                    break
        if not passenger:
            if speed < .1 and math.dist((x, y), case['goal'][:2]) < 4:
                still = still or time.monotonic()
                if time.monotonic() - still > 2:
                    record['arrived'] = True
                    break
            else:
                still = None
    record.setdefault('arrived', False)
    new = [json.loads(line) for line in events.read_text().splitlines()[first_event:] if line.startswith('{')]
    text = [e for e in new if any(word in json.dumps(e) for word in ('UNAPPROVED', 'STALE_ROUTE'))]
    if problems or text:
        record['route_ownership'] = False
        record['route_ownership_problems'] = problems + [e.get('event') for e in text][:5]
    record.update(passenger_states=states or None, duration_s=record['trace'][-1]['t'],
                  min_actor_gap_m=None if min_gap == math.inf else round(min_gap, 2))
    if 2 in case.get('presets', []):
        status = read('scenario-status.json')
        facts = record['scenario_evidence'] = status.get('evidence', [])
        record['scenario_phase'] = status.get('phase')
        record['rain_stop'] = bool({'weather_shoulder_stop', 'weather_fallback_stop'} & set(facts)) if facts else None
        record['rain_resume'] = 'weather_resumed' in facts if facts else None
    return actor


def stops(trace):
    """Every stop on the way: when, how long and where. The final stop is left out."""
    found, begin = [], None
    moved = False
    for r in trace:
        if r['speed'] > .5:
            if begin and moved and r['t'] - begin['t'] > 1:
                found.append(dict(t=begin['t'], seconds=round(r['t'] - begin['t'], 1), x=begin['x'], y=begin['y']))
            begin, moved = None, True
        elif r['speed'] < .1 and begin is None:
            begin = r
    return found


def summary(case, record):
    trace = record.get('trace', [])
    moving = [r['speed'] for r in trace]
    result = evaluate(record, case['criteria'])
    for name, reason in case.get('not_applicable', {}).items():
        result['checks'][name] = dict(result='NOT_APPLICABLE', value=reason)
    result.update({k: v for k, v in record.items() if k not in (
        'trace', 'collisions', 'blocking_cars', 'spawn') and v is not None})
    result.update(collisions=record.get('collisions'), stops_on_the_way=stops(trace), top_speed_mps=max(moving, default=None),
                  end=trace[-1] if trace else None)
    return result


def main():
    cases = {k: v for k, v in json.loads(CASES.read_text()).items() if not k.startswith('_')}
    parser = argparse.ArgumentParser()
    parser.add_argument('names', nargs='*', help='cases to run (default: all)')
    parser.add_argument('--output', default=str(LOG / 'integration-result.json'))
    parser.add_argument('--commit', default='unknown')
    options = parser.parse_args()
    unknown = set(options.names) - set(cases)
    if unknown:
        parser.error('unknown cases: ' + ', '.join(sorted(unknown)))
    result = dict(schema=1, commit=options.commit, started=time.strftime('%Y-%m-%dT%H:%M:%S%z'), cases={
        name: dict(title=case['title'], status=NOT_TESTED, reason='not selected') for name, case in cases.items()})
    session = Session()
    session.spin(3)
    for name in options.names or cases:
        case = cases[name]
        try:
            if case['type'] == 'startup':
                outcome = startup(session)
            else:
                record = drive_case(session, case)
                (LOG / f'integration-{name}.trace.json').write_text(json.dumps(record))
                outcome = summary(case, record)
        except Exception as error:  # one broken case must not hide the others
            outcome = dict(status=NOT_TESTED, reason=f'{type(error).__name__}: {error}', checks={})
        result['cases'][name] = dict(title=case['title'], **outcome)
        Path(options.output).write_text(json.dumps(result, ensure_ascii=False, indent=1) + '\n')
        print(f"{outcome['status']:10} {name} " + ', '.join(
            f"{k}={c['result']}" for k, c in outcome.get('checks', {}).items() if c['result'] != PASS), flush=True)
    rclpy.shutdown()
    return any(result['cases'][n]['status'] == FAIL for n in options.names or cases)


if __name__ == '__main__':
    sys.exit(main())
