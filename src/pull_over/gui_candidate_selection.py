"""Bounded GUI shoulder proposal ordering; no control commands or permissions.

Euclidean distance is a lower bound used only to filter impossible distances.
All retained goals still require an accepted native Route, full-body scene
validation and Coordinator admission. Give distinct lanelets a first chance
before testing second longitudinal anchors for the same lanelet.
"""
import math

_DEFINITIVE_NATIVE_REJECTIONS = (
    'obstacle corridor blocked',
    'padded body outside native/map area',
    'padded body outside shoulder',
    'padded body outside map area',
    'native map-frame path required',
    'native bounds missing/invalid',
    'native bounds missing',
    'current rear axle does not match native path',
    'path discontinuity',
    'body outside road+shoulder',
    'body outside native area',
    'main output is not fully inside target shoulder',
    'PADDED_BODY_OUTSIDE_SHOULDER',
    'final padded body outside selected shoulder',
    'invalid native bounds',
    'MAX_SHOULDER_ROUTE_DISTANCE_NATIVE_PATH',
    'requested shoulder goal',
    'outside selected shoulder',
    'MODIFIED_GOAL_BODY_OR_PROXIMITY_FAILED',
    'NATIVE_GOAL_DIRECTION_CHANGED',
)


def candidate_probe_disposition(reason):
    """Classify a candidate-specific result without turning uncertainty into fallback.

    Only explicit current-route geometry/scene rejection permits trying the
    next candidate. Missing, stale, pending, cancelled, and timed-out evidence
    remains UNKNOWN and must retain HOLD.
    """
    text = str(reason)
    # This is a measured mismatch on the current Route UUID. Unlike a
    # missing path, it can rule out this requested parking target.
    if text == 'planner/scene validation: native Route goal diverges from requested shoulder target':
        return 'REJECTED'
    if any(token in text for token in _DEFINITIVE_NATIVE_REJECTIONS):
        return 'REJECTED'
    if text.startswith('native Route rejected:'):
        return 'REJECTED'
    return 'UNCONFIRMED'

from .automatic_selection import pose_tuple
from .directional_shoulder_geometry import assess_shoulder_goal, direction_policy


def order_gui_shoulder_candidates(fixtures, current_pose, max_goal_distance_m,
                                  max_attempts, *, direction_constraints=None):
    if not math.isfinite(max_goal_distance_m) or max_goal_distance_m <= 0:
        raise ValueError('INVALID_GUI_GOAL_DISTANCE')
    if type(max_attempts) is not int or max_attempts < 1 or max_attempts > 100:
        raise ValueError('INVALID_GUI_ATTEMPT_LIMIT')
    current = pose_tuple(current_pose)
    direction = direction_policy(direction_constraints) if direction_constraints is not None else None
    excluded = {}
    eligible = []
    within_distance = 0
    for key, fixture in fixtures.items():
        goal = pose_tuple(fixture['goal_pose'])
        distance = math.dist(goal[:2], current[:2])
        if math.isfinite(distance) and distance <= max_goal_distance_m:
            within_distance += 1
            if direction is not None:
                evidence = assess_shoulder_goal(current, goal, direction)
                if not evidence['eligible']:
                    reason = evidence['reason']
                    excluded[reason] = excluded.get(reason, 0) + 1
                    continue
            eligible.append((distance, key, fixture))
    eligible.sort(key=lambda item: (item[0], item[1]))
    seen = set()
    unique_first, second_anchors = [], []
    for distance, key, fixture in eligible:
        cid = fixture['candidate_id']
        item = (key, fixture, distance)
        if cid not in seen:
            seen.add(cid)
            unique_first.append(item)
        else:
            second_anchors.append(item)
    ordered = (unique_first + second_anchors)[:max_attempts]
    summary = dict(total_proposals=len(fixtures),within_euclidean_prefilter=within_distance,
                   directionally_eligible_within_prefilter=len(eligible),
                   directional_exclusions=excluded,
                   directional_policy=direction,
                   unique_lanelets_within_prefilter=len(seen),
                   planned_attempts=len(ordered),attempt_limit=max_attempts,
                   euclidean_prefilter_m=max_goal_distance_m,
                   unchecked_within_prefilter=max(0,len(eligible)-len(ordered)),
                   route_and_scene_validation_required=True)
    return ordered, summary
