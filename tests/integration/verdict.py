"""Turn the record of one drive into PASS, FAIL or NOT_TESTED. No ROS, no CARLA."""
import math

PASS, FAIL, NOT_TESTED = 'PASS', 'FAIL', 'NOT_TESTED'


def passed_actors(trace, actors, reach_m=8.0):
    """Names of stationary cars that Ego passed, with the side distance at that moment."""
    passed = {}
    for name, (ax, ay, heading) in actors.items():
        c, s = math.cos(math.radians(heading)), math.sin(math.radians(heading))
        previous = None
        for row in trace:
            dx, dy = row['x'] - ax, row['y'] - ay
            ahead, side = dx * c + dy * s, abs(dy * c - dx * s)
            if previous is not None and previous < 0 <= ahead and side < reach_m:
                passed[name] = round(side, 2)
                break
            previous = ahead
    return passed


def returned_to_first_lane(trace):
    """Ego left its first lane and later drove in it again on the same road."""
    lanes = [tuple(row['lane']) for row in trace if row.get('lane')]
    if not lanes:
        return None
    changes = [lanes[0]] + [b for a, b in zip(lanes, lanes[1:]) if a != b]
    for i, (road, lane) in enumerate(changes):
        for j in range(i + 1, len(changes)):
            if changes[j][0] != road:
                break
            if changes[j][1] != lane and (road, lane) in [
                    c for c in changes[j + 1:j + 1 + _same_road(changes, j + 1, road)]]:
                return True
    return False


def _same_road(changes, start, road):
    count = 0
    while start + count < len(changes) and changes[start + count][0] == road:
        count += 1
    return count


def follow_seconds(trace, limits):
    """Seconds spent behind the moving car at a similar speed."""
    total = 0.0
    for a, b in zip(trace, trace[1:]):
        lead = a.get('lead')
        if (lead and lead['speed'] > 1.0 and a['speed'] > 1.0 and lead['gap'] <= limits['max_gap_m']
                and abs(lead['speed'] - a['speed']) <= limits['max_speed_difference_mps']):
            total += b['t'] - a['t']
    return round(total, 1)


def evaluate(record, criteria):
    """Compare a drive record with its criteria.

    A drive that could not be set up is NOT_TESTED. A value that was not
    observed is NOT_TESTED for that check and keeps the case from passing.
    """
    if record.get('setup_error'):
        return dict(status=NOT_TESTED, reason=record['setup_error'], checks={})
    trace, checks = record.get('trace', []), {}

    def check(name, value, ok):
        checks[name] = dict(result=NOT_TESTED if value is None else PASS if ok else FAIL, value=value)

    for name, wanted in criteria.items():
        if name == 'spawned':
            spawn = record.get('spawn')
            check(name, spawn, spawn and spawn['present'] == spawn['expected'] > 0)
        elif name == 'max_collisions':
            hits = record.get('collisions')
            check(name, None if hits is None else len(hits), hits is not None and len(hits) <= wanted)
        elif name == 'avoided':
            cars = record.get('blocking_cars')
            value = None if not cars else passed_actors(trace, cars)
            check(name, value, value is not None and len(value) >= wanted and not record.get('collisions'))
        elif name == 'lane_return':
            value = returned_to_first_lane(trace)
            check(name, value, value is True)
        elif name == 'follow':
            value = follow_seconds(trace, wanted) if any(r.get('lead') for r in trace) else None
            check(name, value, value is not None and value >= wanted['min_seconds'])
        else:
            value = record.get(name)
            check(name, value, value is True)
    results = {c['result'] for c in checks.values()}
    status = FAIL if FAIL in results else NOT_TESTED if NOT_TESTED in results or not checks else PASS
    return dict(status=status, checks=checks)
