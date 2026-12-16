"""Bind one Town03 preset rain event to the native onboard passenger Route."""
import copy
import math


def scope(state):
    return state.get('preset_passenger_weather') or {}


def settled(state):
    ownership = state.get('route_ownership') or {}
    return not (state.get('pending') or state.get('drive_inhibit') or
                state.get('mrm_route_recheck') or state.get('weather_route_pending') or
                state.get('passenger_route_pending') or state.get('passenger_mission', {}).get('holds') or
                ownership.get('pending') or
                ownership.get('awaiting_route'))


def source_matches(state, route_uuid, generation):
    ownership = state.get('route_ownership') or {}
    lease = ownership.get('lease') or {}
    # The native GUI drop-off leg uses the normal Route lease. The pickup leg
    # has its own passenger lease and must never be borrowed by weather.
    return bool(route_uuid and ownership.get('route_uuid') == route_uuid and
                lease.get('family') == 'normal' and lease.get('phase') == 'ACTIVE' and
                lease.get('epoch') == state['epoch'] and lease.get('generation') == generation)


def register(coordinator, *, event_id, request_id, route_uuid, generation, goal, epoch,
             iteration, leg='dropoff', once=True):
    route_uuid = [int(value) for value in route_uuid]
    if leg not in ('waypoint', 'dropoff'):
        raise ValueError('Weather handoff requires an onboard passenger leg')
    with coordinator.locked() as state:
        used = state.setdefault('preset_rain_passengers', [])
        if ((once and request_id in used) or state['epoch'] != epoch or state['state'] != 'DRIVING' or
                not settled(state) or not source_matches(state, route_uuid, generation) or
                scope(state).get('phase') in ('ARMED', 'WEATHER', 'RECOVERED') or
                state.get('weather_mission', {}).get('phase') not in (None, 'COMPLETED', 'CANCELLED')):
            raise RuntimeError('Preset rain requires a new, settled onboard destination drive')
        if once:
            used.append(request_id)
        state['preset_passenger_weather'] = dict(
            phase='ARMED', id=event_id, request_id=request_id, epoch=epoch, leg=leg,
            route_uuid=route_uuid, generation=generation, iteration=iteration, goal=goal,
            original_lease=copy.deepcopy(state['route_ownership']['lease']))
        coordinator.write(state)


def cancel_preset(coordinator, event_id):
    if not event_id:
        return
    with coordinator.locked() as state:
        event = scope(state)
        if event.get('id') == event_id and event.get('phase') in ('ARMED', 'WEATHER', 'RECOVERED'):
            event['phase'] = 'CANCELLED'
            coordinator.write(state)


def may_suspend(state, request_id, generation, route_uuid):
    event = scope(state)
    if (event.get('request_id') != request_id or event.get('generation') != generation or
            event.get('route_uuid') != route_uuid or
            event.get('phase') not in ('ARMED', 'WEATHER', 'RECOVERED') or state.get('drive_inhibit') or
            state.get('mrm_route_recheck') or state.get('state') == 'ERROR'):
        return False
    if event.get('epoch') == state['epoch']:
        return True
    source = state.get('last_stop_source', {})
    mission = state.get('weather_mission') or {}
    return (event.get('phase') == 'WEATHER'
            and event.get('weather_mission') == mission.get('mission_id')
            and mission.get('preset_event') == event.get('id')
            and state['epoch'] == event['epoch'] + 1
            and source.get('epoch') == state['epoch']
            and source.get('source') in ('weather_workflow', 'route_arrival', 'hold_supervisor')
            and state['state'] in ('STOPPING', 'HOLD'))


def weather_bound(state, mission_id):
    event = scope(state)
    mission = state.get('weather_mission') or {}
    return (event.get('phase') == 'WEATHER' and event.get('id') == mission.get('preset_event')
            and event.get('weather_mission') == mission_id and mission.get('mission_id') == mission_id)


def same_goal(a, b):
    qa = [a['orientation'][k] for k in 'xyzw']
    qb = [b['orientation'][k] for k in 'xyzw']
    delta = [a['position'][k] - b['position'][k] for k in 'xyz']
    return (math.hypot(*delta) <= .001 and
            min(math.dist(qa, qb), math.hypot(*(x+y for x,y in zip(qa,qb)))) <= .001)


def return_route_locked(state, *, event_id, mission_id, route_uuid, goal):
    """Return only the verified weather recovery Route in physical HOLD."""
    route_uuid = [int(value) for value in route_uuid]
    event = scope(state)
    mission = state.get('weather_mission') or {}
    ownership = state.get('route_ownership') or {}
    lease = ownership.get('lease') or {}
    source = state.get('last_stop_source') or {}
    if not (weather_bound(state, mission_id) and event.get('id') == event_id
            and state['epoch'] == event['epoch'] and state['state'] == 'HOLD'
            and state['confirmed'] and settled(state) and source.get('epoch') == state['epoch']
            and (source.get('source') == 'weather_workflow' or
                 (source.get('source') in ('route_arrival', 'hold_supervisor') and
                  mission.get('validated_arrival_stop_epoch') == state['epoch']))
            and mission.get('phase') == 'WEATHER_HOLD'
            and route_uuid and route_uuid == ownership.get('route_uuid')
            and same_goal(event['goal'], goal)):
        raise RuntimeError('Current weather-owned HOLD and original destination could not be verified')
    if route_uuid != event['route_uuid'] and not (
            lease.get('family') == 'weather' and lease.get('mission_id') == mission_id
            and lease.get('epoch') == state['epoch'] and lease.get('phase') == 'ACTIVE'
            and any(row.get('observed_uuid') == route_uuid and row.get('outcome') == 'ACCEPTED'
                    and row.get('current') is True and row.get('revision') == lease['revision']
                    for row in ownership.get('history', []))):
        raise RuntimeError('Restored destination lacks an accepted weather Route receipt')
    if route_uuid == event['route_uuid'] and (
            lease.get('mission_id') != event['original_lease']['mission_id'] or
            lease.get('family') != 'normal'):
        raise RuntimeError('The original retained Route no longer has the original owner')
    ownership['revision'] += 1
    ownership['lease'] = dict(event['original_lease'], phase='ACTIVE',
                              revision=ownership['revision'], epoch=state['epoch'])
    event.update(phase='RECOVERED', recovered_uuid=route_uuid)
