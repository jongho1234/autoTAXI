"""ROS-independent evidence cache. Never interprets missing input as clearance."""
import math


def parse_bpp_lane_change_collision_parameters(values):
    """Read the BPP object-safety switches required for moving bypass."""
    if len(values) != 3 or any(int(getattr(value, 'type', 0)) != 1 for value in values):
        return None
    return {
        'use_all_predicted_paths': bool(values[0].bool_value),
        'unknown_is_collision_target': bool(values[1].bool_value),
        'check_current_lane_objects': bool(values[2].bool_value),
    }


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def yaw(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def route_id(route):
    return bytes(route.uuid.uuid).hex()


def same_pose(a, b, tolerance=1e-4):
    values = [a.position.x, a.position.y, a.position.z,
              b.position.x, b.position.y, b.position.z, yaw(a.orientation), yaw(b.orientation)]
    return (all(math.isfinite(v) for v in values) and
            math.dist(values[:3], values[3:6]) <= tolerance and
            abs((values[6]-values[7]+math.pi) % (2*math.pi)-math.pi) <= tolerance)


def route_reference_speed(path, *, ego_xy, route_lane_ids, max_distance_m=2.0):
    """Read the BPP route speed at Ego, before motion-velocity obstacle caps.

    PathWithLaneId has no Route UUID. Require a fresh map-frame path at Ego
    whose lane IDs intersect the active Route; callers must additionally
    enforce message freshness and Route/Goal generation ownership.
    """
    if path is None or getattr(getattr(path, "header", None), "frame_id", None) != "map":
        return {"valid": False, "reason": "BPP_REFERENCE_PATH_MISSING_OR_WRONG_FRAME"}
    allowed = {int(value) for value in route_lane_ids}
    if not allowed:
        return {"valid": False, "reason": "ACTIVE_ROUTE_LANE_IDS_MISSING"}
    try:
        ex, ey = map(float, ego_xy)
        rows = []
        for index, item in enumerate(path.points):
            point = item.point
            x, y, speed = (float(point.pose.position.x), float(point.pose.position.y),
                           float(point.longitudinal_velocity_mps))
            lane_ids = {int(value) for value in item.lane_ids}
            if not all(math.isfinite(v) for v in (x, y, speed)) or speed < 0:
                continue
            if not lane_ids.intersection(allowed):
                continue
            rows.append((math.hypot(x-ex, y-ey), index, speed))
    except (AttributeError, TypeError, ValueError, OverflowError):
        return {"valid": False, "reason": "BPP_REFERENCE_PATH_INVALID"}
    if not rows:
        return {"valid": False, "reason": "NO_ACTIVE_ROUTE_POINT_NEAR_EGO"}
    distance, index, speed = min(rows)
    if distance > float(max_distance_m):
        return {"valid": False, "reason": "BPP_REFERENCE_PATH_NOT_AT_EGO",
                "nearest_distance_m": distance}
    return {"valid": True, "reason": "ACTIVE_ROUTE_BPP_REFERENCE",
            "speed_mps": speed, "point_index": index,
            "distance_m": distance}


def trajectory_speed_at_ego(trajectory, *, ego_xy, max_distance_m=2.0):
    """Sample final trajectory velocity near Ego for cap-cause comparison only."""
    if trajectory is None or getattr(getattr(trajectory, "header", None), "frame_id", None) != "map":
        return {"valid": False, "reason": "FINAL_TRAJECTORY_MISSING_OR_WRONG_FRAME"}
    try:
        ex, ey = map(float, ego_xy)
        rows = []
        for index, point in enumerate(trajectory.points):
            x, y, speed = (float(point.pose.position.x), float(point.pose.position.y),
                           float(point.longitudinal_velocity_mps))
            if all(math.isfinite(value) for value in (x, y, speed)) and speed >= 0:
                rows.append((math.hypot(x-ex, y-ey), index, speed))
    except (AttributeError, TypeError, ValueError, OverflowError):
        return {"valid": False, "reason": "FINAL_TRAJECTORY_INVALID"}
    if not rows:
        return {"valid": False, "reason": "FINAL_TRAJECTORY_HAS_NO_VALID_SPEED"}
    distance, index, speed = min(rows)
    if distance > float(max_distance_m):
        return {"valid": False, "reason": "FINAL_TRAJECTORY_NOT_AT_EGO",
                "nearest_distance_m": distance}
    return {"valid": True, "reason": "FINAL_TRAJECTORY_AT_EGO",
            "speed_mps": speed, "point_index": index,
            "distance_m": distance}


class LiveInputs:
    def __init__(self):
        self.values = {}

    def receive(self, name, message, monotonic):
        self.values[name] = (message, monotonic)

    def fresh(self, name, now, ros_now, max_age=0.5, after=None):
        item = self.values.get(name)
        if item is None:
            return None
        message, received = item
        if not 0 <= now-received <= max_age or (after is not None and received <= after):
            return None
        header = getattr(message, 'header', None)
        stamp = getattr(header, 'stamp', getattr(message, 'stamp', None))
        if stamp is None:
            return None
        age = ros_now-stamp_seconds(stamp)
        return message if math.isfinite(age) and 0 <= age <= max_age else None


def planner_evidence(cache, *, now, ros_now, after, side, target_lane, ego_xy,
                     require_rtc_execution=False):
    """Require post-Route BPP, RTC, Validator and final output together.

    There is no inferred UUID on Trajectory. Association is temporal, is
    fenced separately by the actual unchanged LaneletRoute, and requires a
    target-lane BPP path. This remains a pre-admission check, not a collision
    checker or a replacement for Autoware's scene/footprint checks.
    """
    keys = ('behavior', 'trajectory', 'validator', 'candidate_'+side)
    messages = {key: cache.fresh(key, now, ros_now, after=after) for key in keys}
    if any(value is None for value in messages.values()):
        return False, 'FRESH_POST_ROUTE_PLANNER_EVIDENCE_REQUIRED'
    path, trajectory = messages['behavior'], messages['trajectory']
    candidate = messages['candidate_'+side]
    if (path.header.frame_id != 'map' or trajectory.header.frame_id != 'map' or
            candidate.header.frame_id != 'map' or
            (not candidate.points and not require_rtc_execution) or
            len(trajectory.points) < 2):
        return False, 'EMPTY_OR_WRONG_FRAME_PLANNER_PATH'
    if not any(int(target_lane) in [int(v) for v in point.lane_ids] for point in path.points):
        return False, 'BPP_PATH_DOES_NOT_USE_TARGET_LANE'
    status = messages['validator']
    names = status.get_fields_and_field_types()
    checks = [bool(getattr(status, name)) for name in names if name.startswith('is_valid_')]
    if not checks or not all(checks):
        return False, 'VALIDATOR_REJECTED_OR_SCHEMA_UNKNOWN'
    if abs(stamp_seconds(status.stamp)-stamp_seconds(trajectory.header.stamp)) > 0.05:
        return False, 'VALIDATOR_TRAJECTORY_TIME_MISMATCH'
    # Installed RTC arrays have a wall-clock envelope, while each status has
    # a ROS simulation stamp. Check receipt age and the inner stamps; comparing
    # the array stamp with /clock would permanently reject every candidate.
    rtc_item = cache.values.get('rtc_'+side)
    if not rtc_item or not 0 <= now-rtc_item[1] <= .5 or rtc_item[1] <= after:
        return False, 'RTC_NOT_FRESH_AFTER_ROUTE'
    statuses = rtc_item[0].statuses
    if not statuses or not all(item.safe and
            0 <= ros_now-stamp_seconds(item.stamp) <= .5 for item in statuses):
        return False, 'RTC_NOT_SAFE'
    if require_rtc_execution:
        module_type = 1 if side == 'left' else 2
        matching = [item for item in statuses
                    if int(getattr(getattr(item, 'module', None), 'type', -1)) == module_type]
        if not matching:
            return False, 'RTC_STATUS_FOR_REQUESTED_LANE_CHANGE_MISSING'
        def rtc_authorized(item):
            state_type=int(item.state.type)
            auto_running=bool(item.auto_mode) and state_type == 1
            explicit_approval=(bool(item.requested) and
                (bool(item.auto_mode) or int(item.command_status.type) == 1) and
                state_type in (0, 1))
            return bool(item.safe) and (auto_running or explicit_approval)
        if not any(rtc_authorized(item) for item in matching):
            return False, 'RTC_NOT_REQUESTED_OR_APPROVED'
    stamps = [stamp_seconds(item.header.stamp) for item in (path, candidate, trajectory)]
    if max(stamps)-min(stamps) > 0.2:
        return False, 'PLANNER_STREAMS_NOT_TIME_ALIGNED'
    if min(math.hypot(p.pose.position.x-ego_xy[0], p.pose.position.y-ego_xy[1])
           for p in trajectory.points) > 2:
        return False, 'TRAJECTORY_NOT_AT_EGO'
    if any(not all(math.isfinite(v) for v in (p.pose.position.x, p.pose.position.y,
                                              p.longitudinal_velocity_mps))
           for p in trajectory.points):
        return False, 'NONFINITE_TRAJECTORY'
    return True, 'POST_ROUTE_PLANNER_CHECKS_PASS'
