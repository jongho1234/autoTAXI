"""Pure, fail-closed goal evidence for Autoware shoulder-path admission.

PathWithLaneId has no Route UUID. A fresh Path timestamp alone does not
prove that the path belongs to a newly accepted Route. Check that its terminal
pose is the Route goal or an explicitly UUID-matched native modified goal.

This check is additional evidence only: it does NOT replace polygon, native
bounds, collision, speed, or physical stop checks.
"""
import math


def recovery_path_matches_route_start(path, route):
    """Require a fresh recovery Path to reach the active Route's first lane.

    PathWithLaneId has no Route UUID. During pull-out, a valid path may start
    on the shoulder, but it must merge into a primitive in the accepted
    Route's first segment before it can serve as that Route's native corridor.
    Timestamp freshness alone is not sufficient evidence.
    """
    if not getattr(path, 'points', None) or not getattr(route, 'segments', None):
        return False
    first_segment = route.segments[0]
    route_start_ids = {
        int(primitive.id)
        for primitive in (*first_segment.primitives, first_segment.preferred_primitive)
        if int(primitive.id) > 0
    }
    path_ids = {
        int(lane_id)
        for point in path.points
        for lane_id in point.lane_ids
    }
    return bool(route_start_ids & path_ids)


def recovery_forward_candidate_evidence(path, candidate, route, current_pose,
                                        route_goal, *, tolerance_m=0.5, allow_path_prefix=False,
                                        candidate_is_pullout_only=False):
    """Bind a forward-only Start Planner candidate to the current recovery.

    The candidate has no Route UUID and is not a Native-boundary safety
    certificate. It is only association/direction evidence. The caller must
    separately require fresh messages, the current Route UUID, and run the
    unchanged full-body check against the active PathWithLaneId bounds.
    """
    if not math.isfinite(tolerance_m) or not 0 < tolerance_m <= 0.5:
        raise ValueError('invalid recovery candidate tolerance')
    path_points = getattr(path, 'points', ()) or ()
    candidate_points = getattr(candidate, 'points', ()) or ()
    segments = getattr(route, 'segments', ()) or ()
    if not path_points or not candidate_points or not segments:
        raise ValueError('recovery forward candidate or active path is empty')

    def xy(pose):
        position = getattr(pose, 'position', None)
        if position is None:
            raise ValueError('recovery forward candidate has no pose')
        result = (float(position.x), float(position.y))
        if not all(math.isfinite(v) for v in result):
            raise ValueError('recovery forward candidate has non-finite pose')
        return result

    def speed(point, *, nested=False):
        value = point.point.longitudinal_velocity_mps if nested else point.longitudinal_velocity_mps
        value = float(value)
        if not math.isfinite(value):
            raise ValueError('recovery path has non-finite velocity')
        return value

    def path_pose(point):
        return point.point.pose

    first_segment = segments[0]
    route_start_ids = {
        int(primitive.id)
        for primitive in (*first_segment.primitives, first_segment.preferred_primitive)
        if int(primitive.id) > 0
    }
    path_ids = {
        int(lane_id)
        for point in path_points
        for lane_id in point.lane_ids
    }
    if not recovery_path_matches_route_start(path, route):
        raise ValueError('recovery PathWithLaneId does not reach current Route start lane')

    path_speeds = [speed(point, nested=True) for point in path_points]
    candidate_speeds = [speed(point) for point in candidate_points]
    if any(value < -0.01 for value in (*path_speeds, *candidate_speeds)):
        raise ValueError('recovery path contains reverse motion')

    current_xy = (float(current_pose[0]), float(current_pose[1]))
    goal_xy = (float(route_goal[0]), float(route_goal[1]))
    if not all(math.isfinite(v) for v in (*current_xy, *goal_xy)):
        raise ValueError('recovery current pose or Route goal is non-finite')
    candidate_xy = [xy(point.pose) for point in candidate_points]
    path_xy = [xy(path_pose(point)) for point in path_points]
    candidate_start_error = math.dist(current_xy, candidate_xy[0])
    candidate_goal_error = math.dist(goal_xy, candidate_xy[-1])
    path_start_error = min(math.dist(current_xy, point) for point in path_xy)
    goal_source = 'candidate'

    def projection(point, line, heading):
        # Accept a segment through the point in its forward travel direction.
        # A nearby endpoint with no segment spanning Ego is insufficient.
        matches = []
        for i, (a, b) in enumerate(zip(line, line[1:])):
            dx, dy = b[0] - a[0], b[1] - a[1]
            length = math.hypot(dx, dy)
            if length <= 1e-6 or (dx * heading[0] + dy * heading[1]) / length < math.cos(math.pi / 4):
                continue
            fraction = ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / length**2
            if 0. <= fraction <= 1.:
                distance = math.dist(point, (a[0] + fraction * dx, a[1] + fraction * dy))
                matches.append((distance, i + fraction))
        return min(matches, default=(math.inf, -1.))

    if allow_path_prefix and len(current_pose) >= 3 and math.isfinite(current_pose[2]):
        heading = (math.cos(current_pose[2]), math.sin(current_pose[2]))
        forward_start = (candidate_xy[0][0] - current_xy[0]) * heading[0] + (
            candidate_xy[0][1] - current_xy[1]) * heading[1]
        native_error, native_progress = projection(current_xy, path_xy, heading)
        path_start_error = min(path_start_error, native_error)
        if forward_start <= 0.:
            candidate_start_error = min(candidate_start_error, projection(current_xy, candidate_xy, heading)[0])
    if candidate_start_error > tolerance_m or path_start_error > tolerance_m:
        raise ValueError('recovery Native path does not start at current stopped pose')
    if candidate_is_pullout_only:
        goal_source = 'accepted_route'
    elif candidate_goal_error > tolerance_m:
        raise ValueError('recovery Start Planner candidate does not reach current Route goal')
    return {
        'candidate_points': len(candidate_points),
        'candidate_negative_velocity_points': 0,
        'path_points': len(path_points),
        'path_negative_velocity_points': 0,
        'candidate_start_error_m': round(candidate_start_error, 4),
        'path_start_error_m': round(path_start_error, 4),
        'candidate_goal_error_m': round(candidate_goal_error, 4),
        'goal_evidence_source': goal_source,
        'route_start_lane_ids': sorted(route_start_ids),
        'path_lane_ids': sorted(path_ids),
        'tolerance_m': tolerance_m,
    }


def shoulder_path_goal_evidence(route_goal, path_endpoint, *, modified_goal=None,
                                tolerance_m=1.5):
    """Return the goal-endpoint evidence, or raise ValueError on mismatch.

    Inputs are (x, y) or (x, y, yaw). ``modified_goal`` must already have been
    checked against the current Route UUID by the caller. Never pass an
    unverified or prior-mission goal here.
    """
    if not 0 < tolerance_m <= 2.0 or not math.isfinite(tolerance_m):
        raise ValueError('invalid shoulder goal endpoint tolerance')
    goals = [('native_route_goal', route_goal)]
    if modified_goal is not None:
        goals.insert(0, ('uuid_matched_modified_goal', modified_goal))
    if any(len(point) < 2 or not all(math.isfinite(float(v)) for v in point[:2])
           for _, point in goals + [('path_endpoint', path_endpoint)]):
        raise ValueError('non-finite shoulder goal/path coordinates')
    matches = [(math.hypot(float(path_endpoint[0])-float(goal[0]),
                           float(path_endpoint[1])-float(goal[1])), kind, goal)
               for kind, goal in goals]
    distance, kind, goal = min(matches, key=lambda item: item[0])
    if distance > tolerance_m:
        raise ValueError('native Path endpoint not associated with requested shoulder Route')
    return {'matched_goal_source': kind,
            'endpoint_to_goal_m': round(distance, 4),
            'matching_goal_xy': [float(goal[0]), float(goal[1])]}


def shoulder_route_goal_evidence(requested_goal, accepted_route_goal, *, tolerance_m=1.5,
                                 modified_goal=None, modification_fresh=False,
                                 selected_shoulder=None):
    """Ensure a UUID-matching Route still targets the requested shoulder goal.

    A matching Route UUID alone does not prove the selected shoulder was kept.
    Native GoalSearcher may legitimately move a goal longitudinally to fit a
    SHIFT. A larger relocation additionally requires a fresh, UUID-checked
    modified_goal matching the accepted goal, and both complete padded bodies
    inside the SAME selected shoulder polygon. The caller must still check the
    adopted Path, native bounds, scene, direction and route distance.
    """
    if not math.isfinite(tolerance_m) or not 0 < tolerance_m <= 2.0:
        raise ValueError('invalid shoulder Route goal tolerance')
    for position in (requested_goal, accepted_route_goal):
        if (position is None or len(position) < 2 or
                not all(math.isfinite(float(value)) for value in position[:2])):
            raise ValueError('non-finite shoulder Route goal coordinates')
    displacement = math.hypot(
        float(requested_goal[0])-float(accepted_route_goal[0]),
        float(requested_goal[1])-float(accepted_route_goal[1]))
    source = 'requested_goal_proximity'
    if displacement > tolerance_m:
        error = 'native Route goal diverges from requested shoulder target'
        if not modification_fresh or modified_goal is None or selected_shoulder is None:
            raise ValueError(error)
        poses = (requested_goal, accepted_route_goal, modified_goal)
        if any(len(p) < 3 or not all(math.isfinite(float(v)) for v in p[:3]) for p in poses):
            raise ValueError(error)
        if (math.dist(accepted_route_goal[:2], modified_goal[:2]) > .01 or
                abs((accepted_route_goal[2]-modified_goal[2]+math.pi) % (2*math.pi)-math.pi) > .001):
            raise ValueError(error)
        from .geometry import footprint, contained
        # footprint() keeps the real Crown dimensions and the existing .15m
        # margin. No buffering, clipped footprint or joined shoulder is used.
        if not all(contained(footprint(*p[:3]), selected_shoulder)
                   for p in (requested_goal, accepted_route_goal)):
            raise ValueError(error)
        source = 'fresh_native_modification_within_selected_shoulder'
    return {'requested_to_native_route_goal_m': round(displacement, 4),
            'tolerance_m': tolerance_m, 'association': source}
