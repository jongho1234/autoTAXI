#!/usr/bin/env python3
"""CARLA-only lead fixture: follows its Lanelet-like waypoint lane, never Ego control."""
import json
import math
import os
import time
import tempfile
from pathlib import Path

import carla

LOG = Path(os.environ.get('GUI_BRAKING_GUARD_LOG', '/interactive_logs/gui-braking-distance-guard.jsonl'))
STATE = Path(os.environ.get('GUI_BRAKING_GUARD_STATE', '/interactive_logs/iteration-state.json'))
COORD = Path(os.environ.get('GUI_BRAKING_GUARD_COORDINATOR', '/interactive_logs/mode-coordinator.json'))
REQUEST = Path(os.environ.get('GUI_BRAKING_GUARD_REQUEST', '/interactive_logs/ui-command.request'))
READY = Path(os.environ.get('GUI_BRAKING_GUARD_READY', '/interactive_logs/gui-braking-distance-guard.ready.json'))
CANDIDATE = Path(os.environ.get('GUI_BRAKING_GUARD_CANDIDATE', '/interactive_logs/front-vehicle-candidate-runtime.json'))
EGO_ID = int(os.environ.get('GUI_BRAKING_GUARD_EGO_ID', '0'))
LEAD_ID = int(os.environ.get('GUI_BRAKING_GUARD_LEAD_ID', '0'))
VEHICLE_REGISTRY = Path(os.environ.get(
    'GUI_BRAKING_GUARD_VEHICLE_REGISTRY',
    '/interactive_logs/experimental-perception/spawned-vehicles.json'))


def queue_gui_hold(reason, metrics=None, request_path=None):
    """Atomically queue the existing RViz dispatcher HOLD; never calls Drive or pauses CARLA."""
    request = Path(request_path) if request_path else REQUEST
    request.parent.mkdir(parents=True, exist_ok=True)
    try:
        existing = request.read_text().strip().lower()
    except FileNotFoundError:
        existing = ''
    if existing in ('stop', 'hold'):
        return {'queued': False, 'existing': existing, 'request_reason': reason}
    fd, temporary = tempfile.mkstemp(prefix=request.name + '.guard-', dir=request.parent)
    try:
        with os.fdopen(fd, 'w') as stream:
            # The guard runs inside Autoware as root while the GUI dispatcher
            # runs on the host user. mkstemp defaults to 0600, which leaves a
            # valid HOLD request unreadable to that dispatcher on the bind mount.
            os.fchmod(stream.fileno(), 0o644)
            stream.write('hold\n')
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, request)
    finally:
        try:
            os.unlink(temporary)
        except FileNotFoundError:
            pass
    return {'queued': True, 'request_reason': reason}


def braking_clearance_required(speed_mps):
    """Preserve the existing test guard equation (not an Autoware safety certificate)."""
    v = max(0.0, float(speed_mps))
    return v * 0.5 + v * v / (2.0 * 1.5) + 3.0


def stale_input_action(error, attempt_active, request_path=None):
    """Fail closed: abort an active GUI attempt through its HOLD request queue."""
    if not attempt_active:
        raise RuntimeError(f'guard input unavailable before Drive: {error}')
    return queue_gui_hold('guard_input_stale_or_invalid', request_path=request_path)


def fixture_terminal_after_gui_stop(iteration_phase, coordinator_state, drive_started):
    """Recognize GUI's terminal STOP transition after a started Drive attempt.

    The GUI marks the attempt STOPPED before the Coordinator finishes its
    normal STOPPING -> confirmed HOLD transition. This only ends the lead
    fixture; it does not assert that HOLD was confirmed or declare success.
    """
    return (drive_started and iteration_phase == 'STOPPED' and
            coordinator_state in ('STOPPING', 'HOLD'))


def route_arrival_stop_pending(iteration_phase, coordinator, drive_started):
    """Recognize only the GUI's route-arrival STOP transition.

    STOPPING is not a completed test stop. Keep consuming fresh CARLA
    snapshots and enforcing the existing gap guard until the Coordinator has
    confirmed HOLD and the Ego has independently remained physically stopped.
    """
    return (drive_started and iteration_phase in ('DRIVING', 'STOPPED') and
            coordinator.get('state') in ('STOPPING', 'HOLD') and
            (coordinator.get('last_stop_source') or {}).get('source') == 'route_arrival')


def route_arrival_stop_complete(coordinator, ego_speed_mps, stopped_duration_s):
    """Require confirmed Coordinator HOLD plus the guard's physical-stop dwell."""
    return (coordinator.get('state') == 'HOLD' and coordinator.get('confirmed') is True and
            abs(float(ego_speed_mps)) < 0.05 and float(stopped_duration_s) >= 1.5)


def coordinator_state_expected(iteration_phase, coordinator_state, drive_started,
                               fixture_phase, hold_confirmed):
    """Accept only the normal coordinator Drive-admission transition.

    The guard starts before the GUI calls mode_command.py. DRIVE_PENDING is
    therefore expected only while this fixture is waiting for that GUI Drive,
    and only while the GUI attempt itself is still STOPPED. The existing
    simulation-time watchdog remains responsible for a stalled admission.
    """
    if coordinator_state == 'DRIVING':
        return True
    if coordinator_state == 'HOLD':
        return hold_confirmed is True
    return (not drive_started and iteration_phase == 'STOPPED' and
            fixture_phase == 'WAIT_GUI_DRIVE' and coordinator_state == 'DRIVE_PENDING')


def startup_hold_ready(iteration_phase, coordinator_state, confirmed):
    """Allow the monitor to arm on any stopped GUI phase with confirmed HOLD.

    The normal GUI manager records a successful selected Goal as ROUTE_SET;
    this remains a stopped, pre-Drive phase and is protected by the same
    confirmed Coordinator HOLD requirement as READY_FOR_GOAL/STOPPED.
    """
    return (iteration_phase in ('READY_FOR_GOAL', 'ROUTE_SET', 'STOPPED') and
            coordinator_state == 'HOLD' and confirmed is True)


def gui_attempt_state_expected(iteration_phase, drive_started, fixture_phase):
    """Accept ROUTE_SET only while waiting for GUI Drive admission to finish."""
    if iteration_phase in ('DRIVING', 'STOPPED', 'READY_FOR_GOAL'):
        return True
    return (iteration_phase == 'ROUTE_SET' and not drive_started and
            fixture_phase == 'WAIT_GUI_DRIVE')


def norm_angle(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def speed(v):
    return math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)


def resolve_actor(world, actor_id, type_id, roles):
    actors = list(world.get_actors())
    if actor_id > 0:
        actor = world.get_actors().find(actor_id)
        if actor is None or actor.type_id != type_id:
            return None
        return actor
    if type_id == 'vehicle.tesla.model3' and VEHICLE_REGISTRY.is_file():
        try:
            registered = set(int(value) for value in
                             json.loads(VEHICLE_REGISTRY.read_text()).get('actor_ids', []))
            candidates = [a for a in actors if a.id in registered and a.type_id == type_id]
        except (ValueError, TypeError, OSError):
            candidates = []
    else:
        candidates = [a for a in actors if a.type_id == type_id and
                      a.attributes.get('role_name') in roles]
    return candidates[0] if len(candidates) == 1 else None


def xy_transform(loc, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return loc[0] * c - loc[1] * s, loc[0] * s + loc[1] * c


def box_polygon(actor_pose, box, yaw_override=None):
    yaw = math.radians(actor_pose.rotation.yaw if yaw_override is None else yaw_override)
    cx, cy = xy_transform((box.location.x, box.location.y), yaw)
    ox, oy = actor_pose.location.x + cx, actor_pose.location.y + cy
    box_yaw = yaw + math.radians(box.rotation.yaw)
    c, s = math.cos(box_yaw), math.sin(box_yaw)
    return [(ox + c * x - s * y, oy + s * x + c * y)
            for x, y in ((-box.extent.x, -box.extent.y),
                         (-box.extent.x, box.extent.y),
                         (box.extent.x, box.extent.y),
                         (box.extent.x, -box.extent.y))]


def point_segment_distance(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    denom = dx * dx + dy * dy
    t = 0.0 if denom == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / denom))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def cross(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def segments_intersect(a, b, c, d):
    eps = 1e-9
    o1, o2, o3, o4 = cross(a, b, c), cross(a, b, d), cross(c, d, a), cross(c, d, b)
    if o1 * o2 < -eps and o3 * o4 < -eps:
        return True
    def on_segment(p, q, r):
        return (min(p[0], r[0]) - eps <= q[0] <= max(p[0], r[0]) + eps and
                min(p[1], r[1]) - eps <= q[1] <= max(p[1], r[1]) + eps)
    return ((abs(o1) <= eps and on_segment(a, c, b)) or
            (abs(o2) <= eps and on_segment(a, d, b)) or
            (abs(o3) <= eps and on_segment(c, a, d)) or
            (abs(o4) <= eps and on_segment(c, b, d)))


def footprint_clearance(a, b):
    """Euclidean distance between synchronized oriented 2D CARLA body polygons."""
    best = math.inf
    for i, p in enumerate(a):
        q = a[(i + 1) % 4]
        for j, r in enumerate(b):
            s = b[(j + 1) % 4]
            if segments_intersect(p, q, r, s):
                return 0.0
            best = min(best, point_segment_distance(p, r, s),
                       point_segment_distance(q, r, s),
                       point_segment_distance(r, p, q),
                       point_segment_distance(s, p, q))
    return best


def sim_actor(snapshot, actor_id):
    item = snapshot.find(actor_id)
    if item is None:
        raise RuntimeError(f'actor {actor_id} missing from synchronized snapshot {snapshot.frame}')
    return item.get_transform(), item.get_velocity()


def snapshot_metrics(snapshot, ego, lead):
    et, ev = sim_actor(snapshot, ego.id)
    lt, lv = sim_actor(snapshot, lead.id)
    yaw = math.radians(et.rotation.yaw)
    dx, dy = lt.location.x - et.location.x, lt.location.y - et.location.y
    longitudinal = dx * math.cos(yaw) + dy * math.sin(yaw)
    lateral = -dx * math.sin(yaw) + dy * math.cos(yaw)
    clearance = footprint_clearance(box_polygon(et, ego.bounding_box),
                                    box_polygon(lt, lead.bounding_box))
    return {
        'frame': snapshot.frame, 'sim_time_s': snapshot.timestamp.elapsed_seconds,
        'ego_pose': [et.location.x, et.location.y, et.location.z, et.rotation.yaw],
        'lead_pose': [lt.location.x, lt.location.y, lt.location.z, lt.rotation.yaw],
        'ego_speed_mps': speed(ev), 'lead_speed_mps': speed(lv),
        'relative_longitudinal_m': longitudinal, 'relative_lateral_m': lateral,
        'footprint_clearance_m': clearance,
        'ego_box': {'center': [ego.bounding_box.location.x, ego.bounding_box.location.y,
                               ego.bounding_box.location.z],
                    'yaw_deg': ego.bounding_box.rotation.yaw,
                    'extent': [ego.bounding_box.extent.x, ego.bounding_box.extent.y,
                               ego.bounding_box.extent.z]},
        'lead_box': {'center': [lead.bounding_box.location.x, lead.bounding_box.location.y,
                                lead.bounding_box.location.z],
                     'yaw_deg': lead.bounding_box.rotation.yaw,
                     'extent': [lead.bounding_box.extent.x, lead.bounding_box.extent.y,
                                lead.bounding_box.extent.z]},
    }


def read_json(path):
    try:
        return json.loads(path.read_text())
    except Exception:
        return {}


def log(row):
    LOG.parent.mkdir(parents=True, exist_ok=True)
    with LOG.open('a') as f:
        f.write(json.dumps(row, sort_keys=True) + '\n')


def choose_next(current, options):
    if not options:
        return None
    same = [w for w in options if w.road_id == current.road_id and
            w.section_id == current.section_id and w.lane_id == current.lane_id]
    choices = same or [w for w in options if w.lane_id == current.lane_id] or options
    return min(choices, key=lambda w: abs(norm_angle(math.radians(
        w.transform.rotation.yaw - current.transform.rotation.yaw))))


def steering_for_lane(lead, world):
    transform = lead.get_transform()
    waypoint = world.get_map().get_waypoint(
        transform.location, project_to_road=True, lane_type=carla.LaneType.Driving)
    if waypoint is None:
        raise RuntimeError('lead vehicle is not on a CARLA driving lane')
    lookahead = 7.0
    options = waypoint.next(lookahead)
    target = choose_next(waypoint, options)
    if target is None:
        return 0.0, waypoint
    dx = target.transform.location.x - transform.location.x
    dy = target.transform.location.y - transform.location.y
    yaw = math.radians(transform.rotation.yaw)
    local_x = dx * math.cos(yaw) + dy * math.sin(yaw)
    local_y = -dx * math.sin(yaw) + dy * math.cos(yaw)
    alpha = math.atan2(local_y, local_x)
    wheelbase = 2.8
    steer_angle = math.atan2(2.0 * wheelbase * math.sin(alpha), lookahead)
    return max(-1.0, min(1.0, steer_angle / 0.6)), waypoint


def set_lead_speed(lead, world, target_mps, hand_brake=False):
    steer, waypoint = steering_for_lane(lead, world)
    current = speed(lead.get_velocity())
    error = target_mps - current
    control = carla.VehicleControl()
    control.steer = steer
    control.hand_brake = hand_brake
    control.manual_gear_shift = False
    if target_mps <= 0.02:
        control.throttle = 0.0
        control.brake = 1.0 if hand_brake else 0.65
    elif error > 0.08:
        control.throttle = max(0.05, min(0.25, 0.15 + 0.14 * error))
        control.brake = 0.0
    elif error < -0.10:
        control.throttle = 0.0
        control.brake = max(0.08, min(0.55, 0.35 * -error))
    else:
        control.throttle = 0.0
        control.brake = 0.0
    lead.apply_control(control)
    return waypoint, control


def place_lead(distance_m):
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(5)
    world = client.get_world()
    ego = lead = None
    for _ in range(40):
        snap = world.wait_for_tick(2)
        actors = world.get_actors()
        ego = resolve_actor(world, EGO_ID, 'vehicle.ford.crown', {'ego_vehicle'})
        lead = resolve_actor(world, LEAD_ID, 'vehicle.tesla.model3',
                             {'front_test_candidate', 'interactive_scenario_vehicle'})
        if (ego and ego.type_id == 'vehicle.ford.crown' and lead and
                lead.type_id == 'vehicle.tesla.model3'):
            break
    if not ego or not lead:
        raise RuntimeError('requires existing Ego 120 and test Tesla 125; does not spawn actors')
    state, coordinator = read_json(STATE), read_json(COORD)
    if state.get('phase') != 'STOPPED' or coordinator.get('state') != 'HOLD' or not coordinator.get('confirmed'):
        raise RuntimeError('placement requires current confirmed STOP/HOLD')
    initial = snapshot_metrics(snap, ego, lead)
    ego_wp = world.get_map().get_waypoint(ego.get_location(), project_to_road=True,
                                          lane_type=carla.LaneType.Driving)
    if ego_wp is None:
        raise RuntimeError('Ego has no driving waypoint')
    current, travelled = ego_wp, 0.0
    while travelled < distance_m:
        step = min(5.0, distance_m - travelled)
        nxt = choose_next(current, current.next(step))
        if nxt is None:
            raise RuntimeError(f'no forward lane waypoint at {travelled:.1f}m')
        current, travelled = nxt, travelled + step
    transform = current.transform
    transform.location.z += 0.15
    lead.set_autopilot(False)
    lead.set_transform(transform)
    lead.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0,
                                             hand_brake=True, steer=0.0))
    snap = world.wait_for_tick(2)
    placed = snapshot_metrics(snap, ego, lead)
    placed.update({'event': 'lead_placed', 'route_distance_from_ego_m': travelled,
                   'waypoint': {'road_id': current.road_id,
                                'section_id': current.section_id,
                                'lane_id': current.lane_id, 's': current.s},
                   'initial_before_placement': initial,
                   'target_speed_mps': 0.0})
    log(placed)
    print(json.dumps(placed, sort_keys=True))


def run(ready_path=None, attempt_id='unassigned'):
    ready = Path(ready_path) if ready_path else READY
    ready.unlink(missing_ok=True)
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(2)
    world = client.get_world()
    ego = lead = None
    for _ in range(5):
        try:
            snap = world.wait_for_tick(1)
            actors = world.get_actors()
            ego = resolve_actor(world, EGO_ID, 'vehicle.ford.crown', {'ego_vehicle'})
            lead = resolve_actor(world, LEAD_ID, 'vehicle.tesla.model3',
                                 {'front_test_candidate', 'interactive_scenario_vehicle'})
            if (ego and ego.type_id == 'vehicle.ford.crown' and lead and
                    lead.type_id == 'vehicle.tesla.model3'):
                break
        except Exception:
            continue
    if not ego or not lead:
        raise RuntimeError(f'Unique Ego/test Tesla not present (requested IDs {EGO_ID}/{LEAD_ID}); Drive must remain blocked')
    fixture = read_json(CANDIDATE)
    if fixture.get('behavior_enabled') is not False:
        raise RuntimeError('front_vehicle_response must remain OFF')
    if not STATE.is_file() or not COORD.is_file():
        raise RuntimeError('GUI iteration state or Coordinator state is unavailable')
    initial_state, initial_coord = read_json(STATE), read_json(COORD)
    initial_phase = initial_state.get('phase')
    if initial_phase not in ('READY_FOR_GOAL', 'ROUTE_SET', 'STOPPED'):
        raise RuntimeError(f'guard startup requires a stopped GUI attempt, got {initial_state.get("phase")}')
    if not startup_hold_ready(initial_phase, initial_coord.get('state'),
                              initial_coord.get('confirmed')):
        raise RuntimeError('guard startup requires the existing confirmed Coordinator HOLD')
    ready.parent.mkdir(parents=True, exist_ok=True)
    ready_tmp = ready.with_name(ready.name + f'.tmp.{os.getpid()}')
    ready_tmp.write_text(json.dumps({'ready': True, 'attempt_id': attempt_id,
                                     'ego_id': ego.id, 'lead_id': lead.id,
                                     'coordinator_epoch': initial_coord.get('epoch'),
                                     'front_vehicle_response': 'OFF'}, sort_keys=True))
    os.replace(ready_tmp, ready)
    lead.set_autopilot(False)
    phase = 'WAIT_GUI_DRIVE'
    drive_start = None
    stop_since = None
    stop_confirmed = False
    restart_since = None
    script_start = None
    phase_start = None
    last_write = 0.0
    rows = 0
    target_speed = 0.0
    abort_sent = False
    route_stop_since = None
    max_ticks = 10000
    log({'event': 'fixture_started', 'attempt_id': attempt_id, 'world': world.get_map().name,
         'ego_id': ego.id, 'lead_id': lead.id, 'front_vehicle_response': 'OFF',
         'sim_time_s': snap.timestamp.elapsed_seconds})
    last_frame = snap.frame
    last_sim_time = snap.timestamp.elapsed_seconds
    startup_sim_time = snap.timestamp.elapsed_seconds
    active_epoch = None
    try:
        for _ in range(max_ticks):
            try:
                snap = world.wait_for_tick(1)
                if snap.frame <= last_frame or snap.timestamp.elapsed_seconds <= last_sim_time:
                    raise RuntimeError('CARLA snapshot frame/time did not advance')
                last_frame, last_sim_time = snap.frame, snap.timestamp.elapsed_seconds
                metrics = snapshot_metrics(snap, ego, lead)
            except Exception as exc:
                try:
                    # The guard is launched only inside a GUI Drive attempt, before admission.
                    queued = stale_input_action(exc, True)
                except RuntimeError:
                    log({'event': 'guard_startup_input_unavailable', 'attempt_id': attempt_id,
                         'detail': str(exc)})
                    raise
                log({'event': 'guard_fail_safe_hold_requested', 'attempt_id': attempt_id,
                     'reason': 'carla_snapshot_or_actor_input_stale', 'detail': str(exc), **queued})
                abort_sent = True
                phase = 'ABORT_HOLD_SENT'
                break
            iteration = read_json(STATE)
            coordinator = read_json(COORD)
            state = iteration.get('phase')
            if not iteration or not coordinator:
                queued = queue_gui_hold('gui_or_coordinator_state_missing')
                log({'event': 'guard_fail_safe_hold_requested', 'attempt_id': attempt_id,
                     'reason': 'gui_or_coordinator_state_missing', **queued})
                abort_sent = True
                phase = 'ABORT_HOLD_SENT'
                break
            route_arrival_terminal = route_arrival_stop_pending(
                state, coordinator, drive_start is not None)
            if route_arrival_terminal:
                phase = 'WAIT_ROUTE_ARRIVAL_STOP'
                route_stop_since = (route_stop_since if metrics['ego_speed_mps'] < 0.05
                                    and route_stop_since is not None else
                                    snap.timestamp.elapsed_seconds
                                    if metrics['ego_speed_mps'] < 0.05 else None)
                stopped_duration = (snap.timestamp.elapsed_seconds - route_stop_since
                                    if route_stop_since is not None else 0.0)
                _, ctl = set_lead_speed(lead, world, 0.0, hand_brake=True)
                if route_arrival_stop_complete(coordinator, metrics['ego_speed_mps'],
                                               stopped_duration):
                    metrics.update({'event': 'fixture_stopped_after_route_arrival',
                                    'phase': phase, 'iteration_phase': state,
                                    'lead_steer': ctl.steer,
                                    'coordinator_state': coordinator.get('state'),
                                    'coordinator_confirmed': coordinator.get('confirmed'),
                                    'physical_stop_duration_s': stopped_duration,
                                    'stop_source': (coordinator.get('last_stop_source') or {}).get('source')})
                    log(metrics)
                    return
            else:
                if not coordinator_state_expected(
                        state, coordinator.get('state'), drive_start is not None, phase,
                        coordinator.get('confirmed')):
                    queued = queue_gui_hold('coordinator_state_not_safe_for_test')
                    log({'event': 'guard_fail_safe_hold_requested', 'attempt_id': attempt_id,
                         'reason': 'coordinator_state_not_safe_for_test',
                         'coordinator_state': coordinator.get('state'),
                         'confirmed': coordinator.get('confirmed'), **queued})
                    abort_sent = True
                    phase = 'ABORT_HOLD_SENT'
                    break
                if not gui_attempt_state_expected(state, drive_start is not None, phase):
                    queued = queue_gui_hold('gui_attempt_state_unexpected')
                    log({'event': 'guard_fail_safe_hold_requested', 'attempt_id': attempt_id,
                         'reason': 'gui_attempt_state_unexpected', 'phase': state, **queued})
                    abort_sent = True
                    phase = 'ABORT_HOLD_SENT'
                    break
            if (drive_start is None and phase == 'WAIT_GUI_DRIVE' and
                    snap.timestamp.elapsed_seconds - startup_sim_time > 20.0):
                queued = queue_gui_hold('gui_drive_transition_not_observed')
                log({'event': 'guard_fail_safe_hold_requested', 'attempt_id': attempt_id,
                     'reason': 'gui_drive_transition_not_observed', 'sim_wait_s':
                     snap.timestamp.elapsed_seconds - startup_sim_time, **queued})
                abort_sent = True
                phase = 'ABORT_HOLD_SENT'
                break
            if (not route_arrival_terminal and state == 'DRIVING' and
                    coordinator.get('state') != 'DRIVING'):
                queued = queue_gui_hold('coordinator_not_driving_during_attempt')
                log({'event': 'guard_fail_safe_hold_requested', 'attempt_id': attempt_id,
                     'reason': 'coordinator_not_driving_during_attempt',
                     'coordinator_state': coordinator.get('state'), **queued})
                abort_sent = True
                phase = 'ABORT_HOLD_SENT'
                break
            if drive_start is not None and coordinator.get('state') == 'DRIVING':
                epoch = coordinator.get('epoch')
                if not isinstance(epoch, int):
                    queued = queue_gui_hold('coordinator_epoch_invalid')
                    log({'event': 'guard_fail_safe_hold_requested', 'attempt_id': attempt_id,
                         'reason': 'coordinator_epoch_invalid', **queued})
                    abort_sent = True
                    phase = 'ABORT_HOLD_SENT'
                    break
                if active_epoch is None:
                    active_epoch = epoch
                elif epoch != active_epoch:
                    queued = queue_gui_hold('coordinator_epoch_changed_during_attempt')
                    log({'event': 'guard_fail_safe_hold_requested', 'attempt_id': attempt_id,
                         'reason': 'coordinator_epoch_changed_during_attempt',
                         'old_epoch': active_epoch, 'new_epoch': epoch, **queued})
                    abort_sent = True
                    phase = 'ABORT_HOLD_SENT'
                    break
            if route_arrival_terminal:
                # Keep the data freshness and oriented-footprint braking checks
                # below active while the normal route-arrival STOP completes.
                pass
            elif phase == 'WAIT_GUI_DRIVE':
                _, ctl = set_lead_speed(lead, world, 0.0, hand_brake=True)
                if state == 'DRIVING':
                    drive_start = snap.timestamp.elapsed_seconds
                    phase, phase_start = 'WAIT_EGO_STOP', snap.timestamp.elapsed_seconds
                    log({'event': 'gui_drive_seen', 'frame': snap.frame,
                         'sim_time_s': drive_start, 'ego_pose': metrics['ego_pose'],
                         'lead_pose': metrics['lead_pose']})
            else:
                _, ctl = set_lead_speed(lead, world, 0.0 if phase in
                                        ('WAIT_EGO_STOP', 'LEAD_STOPPED') else target_speed,
                                        hand_brake=phase in ('WAIT_EGO_STOP', 'LEAD_STOPPED'))
                if phase == 'WAIT_EGO_STOP':
                    stopped = (metrics['ego_speed_mps'] < 0.05 and
                               metrics['lead_speed_mps'] < 0.05 and
                               metrics['relative_longitudinal_m'] > 0 and
                               abs(metrics['relative_lateral_m']) < 2.0)
                    stop_since = stop_since if stopped and stop_since is not None else (
                        snap.timestamp.elapsed_seconds if stopped else None)
                    elapsed = snap.timestamp.elapsed_seconds - (drive_start or snap.timestamp.elapsed_seconds)
                    # Fail-safe uses real oriented-box distance plus current speed braking distance.
                    conservative_stop_need = braking_clearance_required(metrics['ego_speed_mps'])
                    if (metrics['relative_longitudinal_m'] > 0 and
                            metrics['footprint_clearance_m'] < conservative_stop_need and
                            metrics['ego_speed_mps'] > 0.15):
                        queued = queue_gui_hold('braking_clearance_guard')
                        abort_sent = True
                        phase = 'ABORT_HOLD_SENT'
                        log({'event': 'safety_abort_hold_requested', **metrics,
                             'required_braking_clearance_m': conservative_stop_need,
                             'reason': 'oriented_body_clearance_below_conservative_braking_distance',
                             **queued})
                    elif stop_since is not None and snap.timestamp.elapsed_seconds - stop_since >= 1.5:
                        stop_confirmed = True
                        phase, phase_start = 'LEAD_ACCELERATE', snap.timestamp.elapsed_seconds
                        script_start = phase_start
                        log({'event': 'ego_stable_stop_behind_stationary_lead', **metrics,
                             'duration_s': snap.timestamp.elapsed_seconds - stop_since})
                    elif elapsed > 150.0:
                        queued = queue_gui_hold('ego_stop_timeout')
                        log({'event': 'ego_stop_timeout', **metrics, 'timeout_s': elapsed, **queued})
                        abort_sent = True
                        phase = 'ABORT_HOLD_SENT'
                elif phase == 'LEAD_ACCELERATE':
                    dt = snap.timestamp.elapsed_seconds - phase_start
                    target_speed = min(1.2, 0.3 * dt)
                    if dt >= 4.0:
                        phase, phase_start = 'LEAD_CRUISE', snap.timestamp.elapsed_seconds
                elif phase == 'LEAD_CRUISE':
                    target_speed = 1.2
                    if snap.timestamp.elapsed_seconds - phase_start >= 6.0:
                        phase, phase_start = 'LEAD_DECELERATE', snap.timestamp.elapsed_seconds
                elif phase == 'LEAD_DECELERATE':
                    dt = snap.timestamp.elapsed_seconds - phase_start
                    target_speed = max(0.0, 1.2 * (1.0 - dt / 4.0))
                    if dt >= 4.0:
                        phase, phase_start = 'LEAD_STOPPED', snap.timestamp.elapsed_seconds
                elif phase == 'LEAD_STOPPED':
                    target_speed = 0.0
                    stopped = metrics['ego_speed_mps'] < 0.05 and metrics['lead_speed_mps'] < 0.05
                    restart_since = restart_since if stopped and restart_since is not None else (
                        snap.timestamp.elapsed_seconds if stopped else None)
                    if restart_since is not None and snap.timestamp.elapsed_seconds - restart_since >= 1.5:
                        log({'event': 'ego_stable_stop_while_lead_stopped', **metrics,
                             'duration_s': snap.timestamp.elapsed_seconds - restart_since})
                        phase, phase_start = 'LEAD_RESTART', snap.timestamp.elapsed_seconds
                    elif snap.timestamp.elapsed_seconds - phase_start > 12.0:
                        queued = queue_gui_hold('ego_stop_not_confirmed_during_lead_stop')
                        log({'event': 'ego_stop_not_confirmed_during_lead_stop', **metrics,
                             'stop_wait_s': snap.timestamp.elapsed_seconds - phase_start, **queued})
                        abort_sent = True
                        phase = 'ABORT_HOLD_SENT'
                elif phase == 'LEAD_RESTART':
                    dt = snap.timestamp.elapsed_seconds - phase_start
                    target_speed = min(1.2, 0.3 * dt)
                    if dt >= 4.0:
                        phase, phase_start = 'LEAD_CONTINUE', snap.timestamp.elapsed_seconds
                elif phase == 'LEAD_CONTINUE':
                    target_speed = 1.2
                elif phase == 'ABORT_HOLD_SENT':
                    target_speed = 0.0
                else:
                    target_speed = 0.0
            if ((state == 'DRIVING' or route_arrival_terminal) and not abort_sent and
                    phase not in ('WAIT_GUI_DRIVE', 'WAIT_EGO_STOP') and
                    metrics['relative_longitudinal_m'] > 0 and
                    abs(metrics['relative_lateral_m']) < 2.0 and
                    metrics['ego_speed_mps'] > 0.15):
                conservative_stop_need = braking_clearance_required(metrics['ego_speed_mps'])
                if metrics['footprint_clearance_m'] < conservative_stop_need:
                    queued = queue_gui_hold('braking_clearance_guard')
                    abort_sent = True
                    phase = 'ABORT_HOLD_SENT'
                    log({'event': 'safety_abort_hold_requested', **metrics,
                         'required_braking_clearance_m': conservative_stop_need,
                         'reason': 'oriented_body_clearance_below_conservative_braking_distance',
                         **queued})
            metrics.update({'event': 'sample', 'phase': phase,
                            'iteration_phase': state,
                            'lead_steer': ctl.steer if 'ctl' in locals() else None,
                            'lead_throttle': ctl.throttle if 'ctl' in locals() else None,
                            'lead_brake': ctl.brake if 'ctl' in locals() else None,
                            'stop_confirmed_before_profile': stop_confirmed})
            if snap.timestamp.elapsed_seconds - last_write >= 0.2:
                log(metrics); rows += 1; last_write = snap.timestamp.elapsed_seconds
        else:
            if drive_start is not None and not abort_sent:
                queued = queue_gui_hold('guard_attempt_tick_limit')
                log({'event': 'guard_fail_safe_hold_requested', 'attempt_id': attempt_id,
                     'reason': 'guard_attempt_tick_limit', **queued})
                abort_sent = True
                phase = 'ABORT_HOLD_SENT'
    except Exception as exc:
        if drive_start is not None and not abort_sent:
            queued = queue_gui_hold('guard_runtime_exception')
            log({'event': 'guard_fail_safe_hold_requested', 'attempt_id': attempt_id,
                 'reason': 'guard_runtime_exception', 'detail': str(exc), **queued})
        raise
    finally:
        try:
            lead.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0,
                                                     hand_brake=True, steer=0.0))
        except Exception:
            pass
        try:
            final = snapshot_metrics(world.get_snapshot(), ego, lead)
        except Exception as exc:
            final = {'detail': str(exc), 'last_frame': last_frame, 'last_sim_time_s': last_sim_time}
        final.update({'event': 'fixture_finished', 'attempt_id': attempt_id, 'phase': phase,
                      'iteration_phase': read_json(STATE).get('phase'),
                      'samples_written': rows, 'stable_initial_stop': stop_confirmed,
                      'active_epoch': active_epoch})
        log(final)


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--place-distance', type=float)
    parser.add_argument('--run', action='store_true')
    parser.add_argument('--ready-file')
    parser.add_argument('--attempt-id', default='unassigned')
    parser.add_argument('--ego-id', type=int)
    parser.add_argument('--lead-id', type=int)
    parser.add_argument('--log-file')
    args = parser.parse_args()
    if args.ego_id is not None:
        EGO_ID = args.ego_id
    if args.lead_id is not None:
        LEAD_ID = args.lead_id
    if args.log_file:
        LOG = Path(args.log_file)
    if args.place_distance is not None:
        place_lead(args.place_distance)
    elif args.run:
        run(ready_path=args.ready_file, attempt_id=args.attempt_id)
    else:
        parser.error('choose --place-distance or --run')
