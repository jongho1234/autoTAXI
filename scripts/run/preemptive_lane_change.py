"""Find a graph-valid early lane-change checkpoint for a late-change route."""
from __future__ import annotations

import math
import time


def route_topology_fallback_reason(diagnostics, enabled=True):
    """Return only the statically diagnosed route-topology fallback trigger.

    Dynamic obstacle/safety results and empty planner candidate collections are
    deliberately not accepted as reasons here.
    """
    if not enabled or not diagnostics:
        return None
    if diagnostics[-1].get("reason") == \
            "NO_EARLIER_LEGAL_TRANSITION_ON_SELECTED_ROUTE":
        return diagnostics[-1]["reason"]
    return None


def same_goal_fallback_trigger(diagnostics, completion_space=None, enabled=True):
    """Require both route-topology and measured completion-space evidence."""
    reason = route_topology_fallback_reason(diagnostics, enabled=enabled)
    if reason is None or not isinstance(completion_space, dict):
        return None
    if (completion_space.get("status") == "INSUFFICIENT" and
            completion_space.get("reason") ==
            "GOAL_COMPLETION_SPACE_BELOW_BPP_LOWER_BOUND"):
        return reason
    return None


def same_goal_route_preview(direct_distance_m, alternative_distance_m,
                           completion_space, from_lanelet, to_lanelet):
    """Build an auditable pre-request preview using comparable route distances."""
    try:
        direct = float(direct_distance_m)
        alternative = float(alternative_distance_m)
    except (TypeError, ValueError):
        return None
    if (not math.isfinite(direct) or not math.isfinite(alternative) or
            direct <= 0.0 or alternative <= 0.0 or
            not isinstance(completion_space, dict) or
            completion_space.get("status") != "INSUFFICIENT" or
            completion_space.get("reason") !=
            "GOAL_COMPLETION_SPACE_BELOW_BPP_LOWER_BOUND"):
        return None
    detour = alternative - direct
    return {
        "status": "PREVIEW",
        "reason": "선택 경로의 목표 전 차선 변경 완료 공간이 BPP 하한보다 짧음",
        "selected_route_completion": completion_space,
        "selected_route_distance_m": direct,
        "alternative_route_distance_m": alternative,
        "detour_distance_m": detour,
        "detour_ratio": alternative / direct,
        "distance_basis": "full Lanelet2 centerline length sum; same method for both routes",
        "lane_change_from_lanelet": int(from_lanelet),
        "lane_change_to_lanelet": int(to_lanelet),
        "planner_validation": "PENDING_AUTOWARE",
    }


def select_goal_lanelet_by_pose(lanelet_map, traffic_rules, goal_pose,
                                max_heading_error_deg=60.0,
                                same_surface_tolerance_m=0.10):
    """Select a passable terminal Lanelet for an overlapping Goal pose.

    The pose must be inside the lanelet and on the same surface. Among those
    candidates, centerline proximity is primary and the Goal's directed yaw
    breaks geometric overlaps. This avoids relying on OSM relation order.
    """
    import math
    from lanelet2 import core, geometry

    x, y, z = (float(goal_pose.position.x), float(goal_pose.position.y),
               float(goal_pose.position.z))
    q = goal_pose.orientation
    goal_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    point = core.BasicPoint2d(x, y)

    def angle_delta(a, b):
        return abs((a - b + math.pi) % (2.0 * math.pi) - math.pi)

    candidates, rejected = [], []
    for lanelet in lanelet_map.laneletLayer:
        if not geometry.inside(lanelet, point):
            continue
        lanelet_id = int(lanelet.id)
        if not traffic_rules.canPass(lanelet):
            rejected.append({"lanelet_id": lanelet_id, "reason": "NOT_PASSABLE"})
            continue
        best = None
        points = list(lanelet.centerline)
        station = 0.0
        traversed = 0.0
        for a, b in zip(points, points[1:]):
            dx, dy = float(b.x - a.x), float(b.y - a.y)
            length = math.hypot(dx, dy)
            if length <= 1e-9:
                continue
            fraction = max(0.0, min(1.0,
                ((x - a.x) * dx + (y - a.y) * dy) / (length * length)))
            qx, qy = a.x + fraction * dx, a.y + fraction * dy
            distance = math.hypot(x - qx, y - qy)
            metric = (distance, math.atan2(dy, dx),
                      float(a.z + fraction * (b.z - a.z)),
                      traversed + fraction * length)
            if best is None or metric[0] < best[0]:
                best = metric
            traversed += length
        if best is None:
            rejected.append({"lanelet_id": lanelet_id, "reason": "NO_CENTERLINE"})
            continue
        heading_error = math.degrees(angle_delta(best[1], goal_yaw))
        surface_delta = abs(best[2] - z)
        detail = {"lanelet_id": lanelet_id,
                  "centerline_distance_m": best[0],
                  "goal_heading_error_deg": heading_error,
                  "surface_z_m": best[2], "surface_delta_m": surface_delta}
        if heading_error > float(max_heading_error_deg):
            rejected.append({**detail, "reason": "GOAL_DIRECTION_MISMATCH"})
            continue
        if surface_delta > float(same_surface_tolerance_m):
            rejected.append({**detail, "reason": "GOAL_SURFACE_MISMATCH"})
            continue
        candidates.append(detail)

    def dominates(a, b):
        keys = ("centerline_distance_m", "goal_heading_error_deg", "surface_delta_m")
        no_worse = all(a[key] <= b[key] + 1e-6 for key in keys)
        strictly_better = any(a[key] < b[key] - 1e-6 for key in keys)
        return no_worse and strictly_better

    frontier = [candidate for candidate in candidates
                if not any(other is not candidate and dominates(other, candidate)
                           for other in candidates)]
    frontier.sort(key=lambda item: (item["goal_heading_error_deg"],
                                    item["centerline_distance_m"],
                                    item["surface_delta_m"],
                                    item["lanelet_id"]))
    if not candidates:
        return {"status": "NO_PASSABLE_GOAL_LANELET",
                "reason": "NO_PASSABLE_DIRECTION_AND_SURFACE_MATCH",
                "candidates": [], "rejected": rejected}
    return {"status": "SELECTED", "selected_lanelet_id": frontier[0]["lanelet_id"],
            "candidates": candidates, "selection_frontier": frontier,
            "rejected": rejected}


def goal_lanelet_disambiguation_waypoint(
        lanelet_map, routing, traffic_rules, start_lanelet_id,
        selected_goal_lanelet_id, goal_pose, same_direction_tolerance_deg=15.0,
        same_surface_tolerance_m=0.10, start_xy=None, bpp_profile=None):
    """Constrain an ambiguous pose goal to its shortest forward-only native route.

    LaneletRoute accepts a pose, not the Lanelet ID selected by the GUI pose
    validator. At overlapping junction geometry Autoware can therefore resolve
    the same pose to a different terminal Lanelet and take a much longer route.
    This returns an intermediate route point only when multiple passable,
    same-surface, same-direction Lanelets contain the unchanged goal pose, and
    the shorter route has an unambiguous waypoint after its branch point.
    Any lateral transitions in compared routes must pass a conservative BPP
    space lower-bound check. It never changes the goal pose or authorizes motion.

    Routes with lateral transitions are eligible only when the active BPP
    profile and mapped geometry prove a conservative lower bound for prepare,
    legal-change and completion space. BPP still performs final validation.
    """
    import math
    from lanelet2 import core, geometry

    x = float(goal_pose.position.x)
    y = float(goal_pose.position.y)
    z = float(goal_pose.position.z)
    goal_yaw = math.atan2(
        2.0 * (goal_pose.orientation.w * goal_pose.orientation.z),
        1.0 - 2.0 * goal_pose.orientation.z * goal_pose.orientation.z,
    )
    goal_point = core.BasicPoint2d(x, y)
    start = lanelet_map.laneletLayer.get(int(start_lanelet_id))
    selected = lanelet_map.laneletLayer.get(int(selected_goal_lanelet_id))

    def angle_delta(a, b):
        return abs((a - b + math.pi) % (2.0 * math.pi) - math.pi)

    def pose_on_lanelet(lanelet, px, py):
        points = list(lanelet.centerline)
        best = None
        station = 0.0
        traversed = 0.0
        for a, b in zip(points, points[1:]):
            dx, dy = float(b.x - a.x), float(b.y - a.y)
            length = math.hypot(dx, dy)
            if length <= 1e-9:
                continue
            fraction = max(0.0, min(1.0,
                ((px - a.x) * dx + (py - a.y) * dy) / (length * length)))
            qx, qy = a.x + fraction * dx, a.y + fraction * dy
            distance = math.hypot(px - qx, py - qy)
            candidate = (distance, math.atan2(dy, dx),
                         float(a.z + fraction * (b.z - a.z)),
                         traversed + fraction * length)
            if best is None or distance < best[0]:
                best = candidate
            traversed += length
        return best

    selected_metric = pose_on_lanelet(selected, x, y)
    if (selected_metric is None or not traffic_rules.canPass(selected) or
            not geometry.inside(selected, goal_point)):
        return {"status": "NOT_APPLICABLE", "reason": "SELECTED_GOAL_LANELET_INVALID"}
    selected_heading_error = angle_delta(selected_metric[1], goal_yaw)
    candidates = []
    rejected = []
    for lanelet in lanelet_map.laneletLayer:
        if not traffic_rules.canPass(lanelet) or not geometry.inside(lanelet, goal_point):
            continue
        metric = pose_on_lanelet(lanelet, x, y)
        if metric is None:
            continue
        heading_error = angle_delta(metric[1], goal_yaw)
        direction_delta = angle_delta(metric[1], selected_metric[1])
        surface_delta = abs(metric[2] - selected_metric[2])
        candidate_info = {
            "lanelet_id": int(lanelet.id),
            "centerline_distance_m": metric[0],
            "goal_heading_error_deg": math.degrees(heading_error),
            "selected_heading_delta_deg": math.degrees(direction_delta),
            "surface_z_m": metric[2],
            "surface_delta_m": surface_delta,
        }
        if (direction_delta > math.radians(same_direction_tolerance_deg) or
                heading_error > selected_heading_error +
                math.radians(same_direction_tolerance_deg)):
            rejected.append({**candidate_info, "reason": "GOAL_DIRECTION_MISMATCH"})
            continue
        if surface_delta > same_surface_tolerance_m:
            rejected.append({**candidate_info, "reason": "GOAL_SURFACE_MISMATCH"})
            continue
        native_route = routing.getRoute(start, lanelet)
        if not native_route:
            rejected.append({**candidate_info, "reason": "NO_NATIVE_ROUTE"})
            continue
        path = list(native_route.shortestPath())
        lane_change_checks = []
        route_is_evaluable = True
        for index, (source, target) in enumerate(zip(path, path[1:])):
            relations = [r for r in routing.followingRelations(source)
                         if int(r.lanelet.id) == int(target.id)]
            if any("successor" in str(r.relationType).lower() for r in relations):
                continue
            left_lane = getattr(routing, "left", lambda _lane: None)(source)
            right_lane = getattr(routing, "right", lambda _lane: None)(source)
            if left_lane is not None and int(left_lane.id) == int(target.id):
                side = "left"
            elif right_lane is not None and int(right_lane.id) == int(target.id):
                side = "right"
            else:
                route_is_evaluable = False
                rejected.append({**candidate_info,
                                 "reason": "NON_SUCCESSOR_ROUTE_EDGE_UNCLASSIFIED",
                                 "from_lanelet": int(source.id),
                                 "to_lanelet": int(target.id)})
                break
            if start_xy is None or not isinstance(bpp_profile, dict):
                route_is_evaluable = False
                rejected.append({**candidate_info,
                                 "reason": "LANE_CHANGE_PROFILE_OR_START_UNAVAILABLE",
                                 "from_lanelet": int(source.id),
                                 "to_lanelet": int(target.id)})
                break
            assessment = lane_change_space_assessment(
                {int(l.id): l for l in lanelet_map.laneletLayer},
                source, target, side,
                [int(l.id) for l in path[index + 1:]],
                [int(l.id) for l in path[:index + 1]],
                (x, y), start_xy, bpp_profile)
            lane_change_checks.append({
                "from_lanelet": int(source.id), "to_lanelet": int(target.id),
                "side": side, **assessment,
            })
            if assessment.get("status") != "SUFFICIENT_LOWER_BOUND_ONLY":
                route_is_evaluable = False
                rejected.append({**candidate_info,
                                 "reason": "LANE_CHANGE_COMPLETION_NOT_PROVEN",
                                 "lane_change_checks": lane_change_checks})
                break
        if not route_is_evaluable:
            continue
        length = float(native_route.length2d())
        if not math.isfinite(length) or length <= 0.0:
            rejected.append({**candidate_info, "reason": "INVALID_NATIVE_ROUTE_LENGTH"})
            continue
        candidates.append({**candidate_info, "route_length_m": length,
                           "route_lanelets": [int(l.id) for l in path],
                           "lane_change_count": len(lane_change_checks),
                           "lane_change_checks": lane_change_checks})

    selected_id = int(selected_goal_lanelet_id)
    if len(candidates) < 2 or not any(c["lanelet_id"] == selected_id for c in candidates):
        return {
            "status": "NOT_APPLICABLE",
            "reason": "NO_MULTIPLE_DIRECTION_VALID_NATIVE_GOAL_CANDIDATES",
            "candidates": candidates,
            "rejected": rejected,
        }
    candidates.sort(key=lambda c: (c["route_length_m"], c["lanelet_id"]))
    best, runner_up = candidates[0], candidates[1]
    if runner_up["route_length_m"] <= best["route_length_m"] + 1e-3:
        return {"status": "NOT_APPLICABLE", "reason": "ROUTE_LENGTHS_NOT_DISTINCT",
                "candidates": candidates, "rejected": rejected}

    paths = [candidate["route_lanelets"] for candidate in candidates]
    common = 0
    while common < min(map(len, paths)) and all(path[common] == paths[0][common]
                                                 for path in paths[1:]):
        common += 1
    if common >= len(best["route_lanelets"]):
        return {"status": "NOT_APPLICABLE", "reason": "NO_ROUTE_BRANCH_POINT",
                "candidates": candidates, "rejected": rejected}

    # Choose the first uniquely projectable point after the route branches.
    # If a junction has coincident Lanelet geometry, continue farther along
    # the selected route rather than inserting an ambiguous via point.
    best_goal = lanelet_map.laneletLayer.get(best["lanelet_id"])
    for lanelet_id in best["route_lanelets"][common:]:
        lanelet = lanelet_map.laneletLayer.get(lanelet_id)
        points = list(lanelet.centerline)
        if len(points) < 2:
            continue
        segments = [(math.hypot(b.x - a.x, b.y - a.y), a, b)
                    for a, b in zip(points, points[1:])]
        total = sum(item[0] for item in segments)
        if total <= 1e-6:
            continue
        for fraction in (0.5, 0.35, 0.65, 0.2, 0.8):
            target_station = total * fraction
            traversed = 0.0
            for length, a, b in segments:
                if traversed + length < target_station:
                    traversed += length
                    continue
                part = (target_station - traversed) / length
                wx = float(a.x + part * (b.x - a.x))
                wy = float(a.y + part * (b.y - a.y))
                wz = float(a.z + part * (b.z - a.z))
                point = core.BasicPoint2d(wx, wy)
                if not geometry.inside(lanelet, point):
                    break
                nearest = geometry.findNearest(lanelet_map.laneletLayer, point, 3)
                if (not nearest or int(nearest[0][1].id) != lanelet_id or
                        (len(nearest) > 1 and
                         nearest[1][0] <= nearest[0][0] + 1e-3)):
                    break
                suffixes = []
                for candidate in candidates:
                    endpoint = lanelet_map.laneletLayer.get(candidate["lanelet_id"])
                    suffix = routing.getRoute(lanelet, endpoint)
                    if suffix:
                        suffixes.append((float(suffix.length2d()), candidate["lanelet_id"],
                                         [int(l.id) for l in suffix.shortestPath()]))
                suffixes.sort()
                if (not suffixes or suffixes[0][1] != best["lanelet_id"] or
                        (len(suffixes) > 1 and suffixes[1][0] <= suffixes[0][0] + 1e-3)):
                    break
                yaw = math.atan2(float(b.y - a.y), float(b.x - a.x))
                return {
                    "status": "WAYPOINT_SELECTED",
                    "reason": "SHORTEST_DIRECTION_VALID_SUCCESSOR_ROUTE",
                    "selected_goal_lanelet": best["lanelet_id"],
                    "selected_route_length_m": best["route_length_m"],
                    "runner_up_goal_lanelet": runner_up["lanelet_id"],
                    "runner_up_route_length_m": runner_up["route_length_m"],
                    "route_saving_m": runner_up["route_length_m"] - best["route_length_m"],
                    "candidate_routes": candidates,
                    "rejected_candidates": rejected,
                    "waypoint_lanelet_id": lanelet_id,
                    "waypoint": {"x": wx, "y": wy, "z": wz, "yaw_rad": yaw},
                    "suffix_routes": [{"length_m": length, "goal_lanelet": goal_id,
                                       "lanelets": path}
                                      for length, goal_id, path in suffixes],
                    "lane_change_count": best["lane_change_count"],
                    "lane_change_completion": (
                        "NOT_REQUIRED_SUCCESSOR_ONLY_ROUTE" if not best["lane_change_count"]
                        else "BPP_LOWER_BOUND_SUFFICIENT_FINAL_PLANNER_VALIDATION_REQUIRED"),
                }
            # Try another route Lanelet if this point is ambiguous.
    # Some roundabout goals lie before the candidate Lanelets' geometry
    # actually separates. In that case no post-branch point can be both
    # unique and before the final Goal. Anchor the request on the latest
    # uniquely projectable Lanelet in the shared approach prefix instead.
    # This point is topologically before every candidate terminal Lanelet;
    # Autoware still resolves and validates the unchanged final Goal pose.
    for lanelet_id in reversed(best["route_lanelets"][:common]):
        lanelet = lanelet_map.laneletLayer.get(lanelet_id)
        points = list(lanelet.centerline)
        if len(points) < 2:
            continue
        segments = [(math.hypot(b.x - a.x, b.y - a.y), a, b)
                    for a, b in zip(points, points[1:])]
        total = sum(item[0] for item in segments)
        if total <= 1e-6:
            continue
        for fraction in (0.5, 0.65, 0.35, 0.8, 0.2):
            target_station = total * fraction
            traversed = 0.0
            for length, a, b in segments:
                if traversed + length < target_station:
                    traversed += length
                    continue
                part = (target_station - traversed) / length
                wx = float(a.x + part * (b.x - a.x))
                wy = float(a.y + part * (b.y - a.y))
                wz = float(a.z + part * (b.z - a.z))
                point = core.BasicPoint2d(wx, wy)
                nearest = geometry.findNearest(lanelet_map.laneletLayer, point, 3)
                if (not nearest or int(nearest[0][1].id) != lanelet_id or
                        (len(nearest) > 1 and
                         nearest[1][0] <= nearest[0][0] + 1e-3)):
                    break
                suffixes = []
                for candidate in candidates:
                    endpoint = lanelet_map.laneletLayer.get(candidate["lanelet_id"])
                    suffix = routing.getRoute(lanelet, endpoint)
                    if suffix:
                        suffixes.append((float(suffix.length2d()), candidate["lanelet_id"],
                                         [int(l.id) for l in suffix.shortestPath()]))
                suffixes.sort()
                if (not suffixes or suffixes[0][1] != best["lanelet_id"] or
                        (len(suffixes) > 1 and suffixes[1][0] <= suffixes[0][0] + 1e-3)):
                    break
                yaw = math.atan2(float(b.y - a.y), float(b.x - a.x))
                return {
                    "status": "WAYPOINT_SELECTED",
                    "reason": "UNIQUE_SHARED_APPROACH_WAYPOINT_BEFORE_GOAL_BRANCH",
                    "selected_goal_lanelet": best["lanelet_id"],
                    "selected_route_length_m": best["route_length_m"],
                    "runner_up_goal_lanelet": runner_up["lanelet_id"],
                    "runner_up_route_length_m": runner_up["route_length_m"],
                    "route_saving_m": runner_up["route_length_m"] - best["route_length_m"],
                    "candidate_routes": candidates,
                    "rejected_candidates": rejected,
                    "waypoint_lanelet_id": lanelet_id,
                    "waypoint": {"x": wx, "y": wy, "z": wz, "yaw_rad": yaw},
                    "suffix_routes": [{"length_m": amount, "goal_lanelet": goal_id,
                                       "lanelets": path}
                                      for amount, goal_id, path in suffixes],
                    "lane_change_count": best["lane_change_count"],
                    "lane_change_completion": (
                        "NOT_REQUIRED_SUCCESSOR_ONLY_ROUTE" if not best["lane_change_count"]
                        else "BPP_LOWER_BOUND_SUFFICIENT_FINAL_PLANNER_VALIDATION_REQUIRED"),
                }
                break
    return {"status": "NOT_APPLICABLE", "reason": "NO_UNAMBIGUOUS_BRANCH_WAYPOINT",
            "candidates": candidates, "rejected": rejected}


def _polyline_metrics(points):
    stations = [0.0]
    for a, b in zip(points, points[1:]):
        stations.append(stations[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    return stations


def _project_station(points, x, y):
    stations = _polyline_metrics(points)
    best = None
    for index, (a, b) in enumerate(zip(points, points[1:])):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length2 = dx * dx + dy * dy
        if length2 <= 1e-12:
            continue
        fraction = max(0.0, min(1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / length2))
        px, py = a[0] + fraction * dx, a[1] + fraction * dy
        distance = math.hypot(x - px, y - py)
        value = (distance, stations[index] + fraction * math.sqrt(length2))
        if best is None or value < best:
            best = value
    return best


def _sample_centerline(points, station):
    stations = _polyline_metrics(points)
    station = max(0.0, min(stations[-1], station))
    for index, (a, b) in enumerate(zip(points, points[1:])):
        length = stations[index + 1] - stations[index]
        if stations[index + 1] >= station:
            fraction = (station - stations[index]) / length if length else 0.0
            return (a[0] + fraction * (b[0] - a[0]),
                    a[1] + fraction * (b[1] - a[1]))
    return points[-1]


def _lane_length(lane):
    points = [(float(p.x), float(p.y)) for p in lane.centerline]
    return _polyline_metrics(points)[-1] if len(points) >= 2 else None


def lane_change_space_assessment(
        lanes, source, target, side, route_after_change, route_to_source,
        goal_xy, start_xy, profile, routing=None):
    """Conservatively compare mapped completion/prepare room to BPP limits.

    The lateral S-curve calculation is a physics lower bound using the active
    BPP speed/acceleration/jerk limits. It can prove a space shortage, but a
    pass only establishes geometric room; Autoware still must validate the
    actual path and scene.
    """
    required_keys = ("min_velocity_mps", "max_lateral_accel_mps2",
                     "max_lateral_jerk_mps3", "finish_buffer_m",
                     "min_prepare_duration_s")
    if not isinstance(profile, dict) or any(key not in profile for key in required_keys):
        return {"status": "UNKNOWN", "reason": "BPP_PROFILE_UNAVAILABLE"}
    try:
        profile = {key: float(profile[key]) for key in required_keys}
    except (TypeError, ValueError):
        return {"status": "UNKNOWN", "reason": "BPP_PROFILE_INVALID"}
    if any(not math.isfinite(value) for value in profile.values()) or any(
            profile[key] <= 0.0 for key in required_keys if key != "finish_buffer_m") or \
            profile["finish_buffer_m"] < 0.0:
        return {"status": "UNKNOWN", "reason": "BPP_PROFILE_INVALID"}
    source_points = [(float(p.x), float(p.y)) for p in source.centerline]
    target_points = [(float(p.x), float(p.y)) for p in target.centerline]
    if len(source_points) < 2 or len(target_points) < 2 or not route_after_change:
        return {"status": "UNKNOWN", "reason": "LANE_GEOMETRY_UNAVAILABLE"}
    goal_lane_id = int(route_after_change[-1])
    if goal_lane_id not in lanes:
        return {"status": "UNKNOWN", "reason": "GOAL_LANE_GEOMETRY_UNAVAILABLE"}
    goal_lane_points = [(float(p.x), float(p.y)) for p in lanes[goal_lane_id].centerline]
    goal_lane_projection = _project_station(goal_lane_points, goal_xy[0], goal_xy[1])
    if goal_lane_projection is None or goal_lane_projection[0] > 2.0:
        return {"status": "UNKNOWN", "reason": "GOAL_LANE_PROJECTION_UNCERTAIN"}
    completion_space = sum(_lane_length(lanes[int(lane_id)])
                           for lane_id in route_after_change[:-1]) + goal_lane_projection[1]

    # Maximum sampled lateral centerline separation is used so the lower bound
    # does not assume a narrower maneuver than the actual paired lane geometry.
    source_stations = _polyline_metrics(source_points)
    target_stations = _polyline_metrics(target_points)
    source_length, target_length = source_stations[-1], target_stations[-1]
    lateral_offset = 0.0
    for index in range(21):
        fraction = index / 20.0
        a = _sample_centerline(source_points, fraction * source_length)
        b = _sample_centerline(target_points, fraction * target_length)
        lateral_offset = max(lateral_offset, math.hypot(a[0] - b[0], a[1] - b[1]))
    if lateral_offset <= 0.05:
        return {"status": "UNKNOWN", "reason": "LATERAL_OFFSET_UNRESOLVED"}

    max_accel = float(profile["max_lateral_accel_mps2"])
    max_jerk = float(profile["max_lateral_jerk_mps3"])
    jerk_ramp_s = max_accel / max_jerk
    triangular_limit_m = 2.0 * max_jerk * jerk_ramp_s ** 3
    if lateral_offset <= triangular_limit_m:
        jerk_time_s = (lateral_offset / (2.0 * max_jerk)) ** (1.0 / 3.0)
        maneuver_duration_s = 4.0 * jerk_time_s
    else:
        # Symmetric jerk-limited profile with a constant-acceleration plateau.
        a = max_accel
        discriminant = (3.0 * a * jerk_ramp_s) ** 2 + 4.0 * a * (
            lateral_offset - 2.0 * a * jerk_ramp_s ** 2)
        plateau_s = (-3.0 * a * jerk_ramp_s + math.sqrt(max(0.0, discriminant))) / (2.0 * a)
        maneuver_duration_s = 4.0 * jerk_ramp_s + 2.0 * plateau_s
    maneuver_min_m = float(profile["min_velocity_mps"]) * maneuver_duration_s
    required_completion = maneuver_min_m + float(profile["finish_buffer_m"])

    source_bound = source.leftBound if side == "left" else source.rightBound
    bound_points = [(float(p.x), float(p.y)) for p in source_bound]
    boundary_length = _polyline_metrics(bound_points)[-1] if len(bound_points) >= 2 else None
    # A paint-permission interval may span serial Lanelets. Extend only over
    # a unique pair of Native successors retaining the SAME legal adjacency;
    # an intersection gap, forbidden boundary or branch ends the interval.
    if routing is not None and boundary_length is not None:
        a, b, seen = source, target, {(int(source.id), int(target.id))}
        while True:
            pairs = [(x, y) for x in routing.following(a) for y in routing.following(b)
                     if getattr(getattr(routing, side)(x), 'id', None) == y.id]
            if len(pairs) != 1:
                break
            a, b = pairs[0]
            pair = (int(a.id), int(b.id))
            if pair in seen:
                break
            seen.add(pair)
            bound = a.leftBound if side == 'left' else a.rightBound
            points = [(float(p.x), float(p.y)) for p in bound]
            if len(points) < 2:
                break
            boundary_length += _polyline_metrics(points)[-1]
    prepare_space = None
    if start_xy is not None and route_to_source:
        start_id = int(route_to_source[0])
        if start_id in lanes and len(route_to_source) >= 1:
            start_points = [(float(p.x), float(p.y)) for p in lanes[start_id].centerline]
            start_projection = _project_station(start_points, start_xy[0], start_xy[1])
            if start_projection is not None and start_projection[0] <= 2.0:
                prepare_space = max(0.0, _lane_length(lanes[start_id]) - start_projection[1])
                for lane_id in route_to_source[1:-1]:
                    prepare_space += _lane_length(lanes[int(lane_id)])
    min_prepare = (float(profile["min_velocity_mps"]) *
                   float(profile["min_prepare_duration_s"]))
    if completion_space < required_completion:
        status, reason = "INSUFFICIENT", "GOAL_COMPLETION_SPACE_BELOW_BPP_LOWER_BOUND"
    elif boundary_length is None or boundary_length < maneuver_min_m:
        status, reason = "INSUFFICIENT", "LEGAL_CHANGE_SECTION_BELOW_BPP_LOWER_BOUND"
    elif prepare_space is None:
        status, reason = "UNKNOWN", "PREPARE_SPACE_UNAVAILABLE"
    elif prepare_space < min_prepare:
        status, reason = "INSUFFICIENT", "PREPARE_SPACE_BELOW_BPP_MINIMUM"
    else:
        status, reason = "SUFFICIENT_LOWER_BOUND_ONLY", "PLANNER_VALIDATION_STILL_REQUIRED"
    return {
        "status": status, "reason": reason,
        "available_completion_space_m": completion_space,
        "required_completion_space_lower_bound_m": required_completion,
        "available_change_section_m": boundary_length,
        "required_change_section_lower_bound_m": maneuver_min_m,
        "available_prepare_space_m": prepare_space,
        "required_prepare_space_m": min_prepare,
        "lateral_centerline_offset_m": lateral_offset,
        "min_lane_change_velocity_mps": float(profile["min_velocity_mps"]),
        "max_lateral_accel_mps2": max_accel,
        "max_lateral_jerk_mps3": max_jerk,
        "finish_buffer_m": float(profile["finish_buffer_m"]),
    }


def early_adjacent_lane_waypoint(routing, start, goal, backoff_m=2.0,
                                max_candidate_checks=64,
                                max_elapsed_s=0.25, diagnostics=None,
                                include_intermediate=False, candidate_filter=None, prefer_early_checkpoint=False):
    """Return a candidate point on an adjacent route, or None if not suitable.

    The returned point is only an Autoware route waypoint. This function does
    not authorize movement; normal path, scene, footprint and Coordinator
    checks remain mandatory.
    """
    started = time.monotonic()

    def over_budget(checks):
        elapsed = time.monotonic() - started
        if checks > max_candidate_checks or elapsed > max_elapsed_s:
            if diagnostics is not None:
                diagnostics.append({
                    "reason": "SEARCH_BUDGET_EXCEEDED",
                    "candidate_checks": checks,
                    "max_candidate_checks": max_candidate_checks,
                    "elapsed_ms": elapsed * 1000.0,
                    "max_elapsed_ms": max_elapsed_s * 1000.0,
                })
            return True
        return False

    original_path = routing.shortestPath(start, goal)
    if over_budget(0):
        return None
    if not original_path or len(original_path) < 2:
        if diagnostics is not None:
            diagnostics.append({"reason": "ROUTE_UNAVAILABLE"})
        return None
    original = list(original_path)
    last, target = original[-2], original[-1]
    following = lambda lane: {int(x.id) for x in routing.following(lane)}
    if int(target.id) in following(last):
        changes = [(a, b) for a, b in zip(original, original[1:])
                   if int(b.id) not in following(a)] if include_intermediate else []
        if not changes:
            if diagnostics is not None:
                diagnostics.append({"reason": "NO_TERMINAL_LANE_CHANGE"})
            return None
        last, target = changes[-1]

    right, left = routing.right(last), routing.left(last)
    if not ((right is not None and int(right.id) == int(target.id)) or
            (left is not None and int(left.id) == int(target.id))):
        if diagnostics is not None:
            diagnostics.append({"reason": "TERMINAL_EDGE_NOT_ADJACENT"})
        return None

    # A terminal lane change may be avoidable even when the start lane has no
    # adjacent lane. Search the route prefix for a legal lateral transition
    # onto a lane with a forward-only suffix to the goal. This preserves the
    # native graph's direction and lane-change rules; it does not synthesize a
    # path or authorize motion.
    candidate_checks = 0
    prefixes = [(original[:i + 1], sum(_lane_length(lane) for lane in original[:i]))
                for i in range(len(original) - 1)]
    if prefer_early_checkpoint:
        # Parallel approach branches can rejoin at the same terminal lane.
        # Walk their forward-only prefixes in map distance order, then prove
        # the exact lateral edge using the native route through the waypoint.
        import heapq
        import itertools

        def forward_prefixes():
            serial = itertools.count()
            queue = [(0.0, next(serial), [start])]
            visited = set()
            while queue and not over_budget(len(visited)):
                distance, _, prefix = heapq.heappop(queue)
                source = prefix[-1]
                if int(source.id) in visited:
                    continue
                visited.add(int(source.id))
                if int(source.id) == int(goal.id):
                    continue
                yield prefix, distance
                for nxt in routing.following(source):
                    if int(nxt.id) not in visited:
                        heapq.heappush(queue, (distance + _lane_length(source),
                                               next(serial), prefix + [nxt]))

        prefixes = forward_prefixes()
    for source_prefix, _distance in prefixes:
        source_index = len(source_prefix) - 1
        source = source_prefix[-1]
        for adjacent in (routing.right(source), routing.left(source)):
            if adjacent is None:
                continue
            candidate_checks += 1
            if over_budget(candidate_checks):
                return None
            suffix_path = routing.shortestPath(adjacent, goal, 0, False)
            if over_budget(candidate_checks):
                return None
            if not suffix_path:
                continue
            suffix = list(suffix_path)
            if (len(suffix) < 2 and not prefer_early_checkpoint) or any(
                int(b.id) not in following(a) for a, b in zip(suffix, suffix[1:])
            ):
                continue
            # For an intermediate late change, constrain the route BEFORE
            # that change. A waypoint near the final Goal leaves the same
            # short late-change path preferred by Native shortestPath.
            via = (adjacent if prefer_early_checkpoint or
                   (include_intermediate and int(target.id) != int(goal.id)) else suffix[-2])
            prefix_path = routing.shortestPath(start, via)
            if over_budget(candidate_checks):
                return None
            if not prefix_path:
                continue
            prefix = list(prefix_path)
            # Keep the already selected route up to the lane-change source,
            # then require exactly this one legal lateral edge and a forward
            # continuation. Do not accept a graph shortcut or another late
            # lane change as an "early" checkpoint.
            prefix_ids = [int(l.id) for l in prefix]
            original_prefix = [int(l.id) for l in source_prefix]
            if (prefix_ids[:source_index + 1] != original_prefix or
                    len(prefix_ids) <= source_index + 1 or
                    prefix_ids[source_index + 1] != int(adjacent.id)):
                continue
            lateral = [(a, b) for a, b in zip(prefix, prefix[1:])
                       if int(b.id) not in following(a)]
            if (len(lateral) != 1 or
                    int(lateral[0][0].id) != int(source.id) or
                    int(lateral[0][1].id) != int(adjacent.id)):
                continue
            if any(int(b.id) not in following(a)
                   for a, b in zip(prefix[source_index + 1:],
                                   prefix[source_index + 2:])):
                continue

            points = [(float(p.x), float(p.y)) for p in via.centerline]
            if len(points) < 2:
                continue
            segments = [math.hypot(b[0] - a[0], b[1] - a[1])
                        for a, b in zip(points, points[1:])]
            total = sum(segments)
            if total <= backoff_m or backoff_m <= 0:
                continue
            station = total - backoff_m
            traversed = 0.0
            x = y = yaw = None
            for (a, b), length in zip(zip(points, points[1:]), segments):
                if traversed + length >= station:
                    fraction = (station - traversed) / length if length else 0.0
                    x = a[0] + fraction * (b[0] - a[0])
                    y = a[1] + fraction * (b[1] - a[1])
                    yaw = math.atan2(b[1] - a[1], b[0] - a[0])
                    break
                traversed += length
            if x is None:
                continue
            candidate = {
                "lanelet_id": int(via.id), "via_length_m": total,
                "x": x, "y": y, "yaw": yaw,
                "search_elapsed_ms": (time.monotonic() - started) * 1000.0,
                "search_candidate_checks": candidate_checks,
                "lane_change_from_lanelet": int(source.id),
                "lane_change_to_lanelet": int(adjacent.id),
                "prefix_lanelets": prefix_ids,
                "suffix_lanelets": [int(l.id) for l in suffix],
                "original_lanelets": [int(l.id) for l in original],
            }
            if candidate_filter is not None and not candidate_filter(candidate):
                continue
            return candidate
    if diagnostics is not None:
        diagnostics.append({
            "reason": "NO_EARLIER_LEGAL_TRANSITION_ON_SELECTED_ROUTE",
            "original_lanelets": [int(l.id) for l in original],
            "terminal_lane_change": [int(last.id), int(target.id)],
        })
    return None


def terminal_corridor_reentry(route_ids, corridor_ids):
    """Reject a route that leaves the destination's lateral corridor and returns.

    RouteHandler treats all lateral neighbors of its terminal lane as goal
    lanelets. Visiting that corridor early, leaving it and returning cannot be
    represented as a single ordered Autoware route corridor.
    """
    corridor = set(corridor_ids)
    entered = left = False
    for index, lane_id in enumerate(route_ids):
        if int(lane_id) in corridor:
            if left:
                return {"reason": "AUTOWARE_TERMINAL_CORRIDOR_REENTRY",
                        "reentry_index": index, "reentry_lanelet": int(lane_id),
                        "goal_corridor_lanelets": sorted(corridor)}
            entered = True
        elif entered:
            left = True
    return None


def legal_same_goal_lane_change_waypoint(
        routing, start, goal, *, roundabout_lanelets=(), backoff_m=2.0,
        max_candidate_checks=30000, max_elapsed_s=0.5, diagnostics=None):
    """Find a same-goal route requiring one explicitly permitted lane change.

    This only supplies a route waypoint. It does not mark a planner candidate
    safe or authorize motion; Autoware path, scene, footprint and Coordinator
    checks remain authoritative. A timeout or incomplete graph evidence fails
    closed.
    """
    began = time.monotonic()
    roundabouts = {int(value) for value in roundabout_lanelets}
    checks = 0
    rejected_routes = []

    def finish(reason, **extra):
        if diagnostics is not None:
            diagnostics.append({"reason": reason, "candidate_checks": checks,
                                "elapsed_ms": (time.monotonic() - began) * 1000.0,
                                "rejected_routes": rejected_routes,
                                **extra})
        return None

    def tick():
        nonlocal checks
        checks += 1
        return (checks <= max_candidate_checks and
                time.monotonic() - began <= max_elapsed_s)

    # Match RouteHandler's terminal lateral corridor, including adjacent lanes
    # where a lateral move itself is prohibited. This is a route-representation
    # check, not permission to change lanes.
    goal_corridor = {int(goal.id)}
    goal_queue = [goal]
    for lane in goal_queue:
        for name in ("left", "right", "adjacentLeft", "adjacentRight"):
            query = getattr(routing, name, None)
            if query is None:
                continue
            if not tick():
                return finish("SEARCH_BUDGET_EXCEEDED")
            neighbor = query(lane)
            if neighbor is not None and int(neighbor.id) not in goal_corridor:
                goal_corridor.add(int(neighbor.id))
                goal_queue.append(neighbor)

    # Restrict exploration to lanelets that can reach this exact goal through
    # forward connections. This avoids scanning the whole map while preserving
    # routes that branch far away from the selected shortest path.
    if not hasattr(routing, "previous"):
        return finish("FORWARD_CONNECTIVITY_QUERY_UNAVAILABLE")
    can_reach_goal = {int(goal.id)}
    reverse_queue = [goal]
    reverse_cursor = 0
    while reverse_cursor < len(reverse_queue):
        lane = reverse_queue[reverse_cursor]
        reverse_cursor += 1
        for previous in sorted(routing.previous(lane), key=lambda item: int(item.id)):
            if not tick():
                return finish("SEARCH_BUDGET_EXCEEDED")
            previous_id = int(previous.id)
            if previous_id not in can_reach_goal:
                can_reach_goal.add(previous_id)
                reverse_queue.append(previous)

    def forward_path(source, destination):
        """Deterministic shortest-hop path using only native following edges."""
        source_id, destination_id = int(source.id), int(destination.id)
        if source_id == destination_id:
            return [source]
        queue = [source]
        parent = {source_id: None}
        cursor = 0
        while cursor < len(queue):
            lane = queue[cursor]
            cursor += 1
            for nxt in sorted(routing.following(lane), key=lambda item: int(item.id)):
                if not tick():
                    return None
                nxt_id = int(nxt.id)
                if nxt_id not in can_reach_goal:
                    continue
                if nxt_id in parent:
                    continue
                parent[nxt_id] = int(lane.id)
                queue.append(nxt)
                if nxt_id == destination_id:
                    by_id = {int(item.id): item for item in queue}
                    ids, item_id = [nxt_id], nxt_id
                    while parent[item_id] is not None:
                        item_id = parent[item_id]
                        ids.append(item_id)
                    return [by_id[value] for value in reversed(ids)]
        return []

    def shared_boundary_allows(source, adjacent, side):
        # Native RoutingGraph adjacency is necessary but the explicit OSM
        # boundary permission is checked too; dashed appearance alone is not
        # treated as permission.
        bound = source.leftBound if side == "left" else source.rightBound
        attributes = bound.attributes
        try:
            value = str(attributes[f"lane_change:{side}"]).strip().lower()
        except (KeyError, TypeError):
            value = ""
        return value == "yes"

    def native_route_via(adjacent):
        route_via = getattr(routing, "getRouteVia", None)
        if route_via is None:
            return None
        try:
            route = route_via(start, [adjacent], goal, 0)
        except (TypeError, RuntimeError):
            return None
        if route is None:
            return []
        try:
            return list(route.shortestPath())
        except (AttributeError, RuntimeError):
            return None

    start_prefixes = {}
    queue = [start]
    start_prefixes[int(start.id)] = [start]
    cursor = 0
    while cursor < len(queue):
        lane = queue[cursor]
        cursor += 1
        for nxt in sorted(routing.following(lane), key=lambda item: int(item.id)):
            if not tick():
                return finish("SEARCH_BUDGET_EXCEEDED")
            nxt_id = int(nxt.id)
            if nxt_id not in can_reach_goal:
                continue
            if nxt_id in start_prefixes:
                continue
            start_prefixes[nxt_id] = start_prefixes[int(lane.id)] + [nxt]
            queue.append(nxt)

    candidates = []
    for source_id in sorted(start_prefixes):
        source = start_prefixes[source_id][-1]
        if source_id in roundabouts:
            continue
        prefix = start_prefixes[source_id]
        for side in ("right", "left"):
            adjacent = getattr(routing, side)(source)
            if adjacent is None or int(adjacent.id) in roundabouts:
                continue
            if not tick():
                return finish("SEARCH_BUDGET_EXCEEDED")
            if not shared_boundary_allows(source, adjacent, side):
                continue
            suffix = forward_path(adjacent, goal)
            if suffix is None:
                return finish("SEARCH_BUDGET_EXCEEDED")
            if not suffix:
                continue
            route = native_route_via(adjacent)
            if route is None:
                route = prefix + suffix
            if not route:
                continue
            ids = [int(item.id) for item in route]
            if len(ids) != len(set(ids)):
                continue
            reentry = terminal_corridor_reentry(ids, goal_corridor)
            if reentry is not None:
                rejected_routes.append({**reentry, "route_lanelets": ids})
                continue
            if int(adjacent.id) not in ids or int(source.id) not in ids:
                # Must have forward travel after entering the target lane.
                continue
            crossing_index = next((i for i, (a, b) in enumerate(zip(route, route[1:]))
                                   if int(a.id) == source_id and
                                   int(b.id) == int(adjacent.id)), None)
            if crossing_index is None:
                continue
            lateral_edges = [(int(a.id), int(b.id))
                             for a, b in zip(route, route[1:])
                             if int(b.id) not in
                             {int(item.id) for item in routing.following(a)}]
            if lateral_edges != [(source_id, int(adjacent.id))]:
                continue
            if len(route) - crossing_index - 2 < 1:
                # Require a forward continuation after entering the target.
                continue
            if any(int(item.id) in roundabouts for item in
                   (route[crossing_index], route[crossing_index + 1])):
                continue
            prefix = route[:crossing_index + 1]
            suffix = route[crossing_index + 1:]
            lengths = []
            for item in route:
                centerline = list(item.centerline)
                lengths.append(sum(math.hypot(float(b.x) - float(a.x),
                                              float(b.y) - float(a.y))
                                   for a, b in zip(centerline, centerline[1:])))
            candidates.append((sum(lengths), ids, prefix, adjacent, suffix, side))

    if not candidates:
        return finish("NO_LEGAL_CONNECTED_SAME_GOAL_ALTERNATIVE")
    candidates.sort(key=lambda item: (item[0], item[1]))
    route_length, ids, prefix, target_lane, suffix, side = candidates[0]
    points = [(float(point.x), float(point.y)) for point in target_lane.centerline]
    segments = [math.hypot(b[0] - a[0], b[1] - a[1])
                for a, b in zip(points, points[1:])]
    target_length = sum(segments)
    if backoff_m <= 0 or target_length <= backoff_m:
        return finish("TARGET_LANE_TOO_SHORT_FOR_WAYPOINT",
                      target_lanelet=int(target_lane.id),
                      target_lane_length_m=target_length)
    station = target_length - backoff_m
    traversed = 0.0
    x = y = yaw = None
    for (a, b), length in zip(zip(points, points[1:]), segments):
        if traversed + length >= station:
            fraction = (station - traversed) / length if length else 0.0
            x = a[0] + fraction * (b[0] - a[0])
            y = a[1] + fraction * (b[1] - a[1])
            yaw = math.atan2(b[1] - a[1], b[0] - a[0])
            break
        traversed += length
    if x is None:
        return finish("TARGET_LANE_WAYPOINT_PROJECTION_FAILED")
    lateral_source = prefix[-1]
    return {
        "lanelet_id": int(target_lane.id), "via_length_m": target_length,
        "x": x, "y": y, "yaw": yaw, "route_length_m": route_length,
        "search_elapsed_ms": (time.monotonic() - began) * 1000.0,
        "search_candidate_checks": checks,
        "lane_change_from_lanelet": int(lateral_source.id),
        "lane_change_to_lanelet": int(target_lane.id),
        "lane_change_direction": side,
        "prefix_lanelets": [int(item.id) for item in prefix],
        "suffix_lanelets": [int(item.id) for item in suffix],
        "fallback_reason": "NO_EARLIER_LEGAL_TRANSITION_ON_SELECTED_ROUTE",
        "planner_validation": "PENDING_AUTOWARE",
    }
