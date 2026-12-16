"""Read-only lead assessment and guarded lane-change request state machine.

This module does not control vehicle actuators. Its only maneuver output is a
route-via request for the caller to submit through Autoware's SetRoutePoints
API after the Coordinator confirms this feature's physical STOP.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any


def _detect_front_objects(objects, ego, *, vehicle_filter, max_range_m=55.0,
                          corridor_extra_m=0.55, ego_length_m=4.9,
                          max_object_age_s=0.5,
                          max_heading_error_deg=60.0):
    ex, ey, yaw = float(ego["x"]), float(ego["y"]), float(ego["yaw_rad"])
    fx, fy = math.cos(yaw), math.sin(yaw)
    rx, ry = -fy, fx
    result = []
    for obj in objects:
        is_vehicle = obj.get("vehicle") is True
        if vehicle_filter is not None and is_vehicle is not vehicle_filter:
            continue
        values = (obj.get("x"), obj.get("y"), obj.get("yaw_rad"),
                  obj.get("speed_mps"), obj.get("length_m"), obj.get("width_m"),
                  obj.get("age_s"))
        try:
            x, y, object_yaw, speed, length, width, age = map(float, values)
        except (TypeError, ValueError):
            continue
        if not all(math.isfinite(v) for v in (x, y, object_yaw, speed, length, width, age)):
            continue
        dx, dy = x - ex, y - ey
        longitudinal = dx * fx + dy * fy
        lateral = dx * rx + dy * ry
        angle = (object_yaw - yaw + math.pi) % (2 * math.pi) - math.pi
        if age > float(max_object_age_s) or abs(angle) > math.radians(max_heading_error_deg):
            continue
        object_half_length = 0.5 * (length * abs(math.cos(angle)) + width * abs(math.sin(angle)))
        gap = longitudinal - 0.5 * ego_length_m - object_half_length
        corridor = 0.5 * (float(ego.get("width_m", 2.0)) + width) + corridor_extra_m
        if 0.0 < gap <= float(max_range_m) and abs(lateral) <= corridor:
            result.append({**obj, "gap_m": gap, "lateral_m": lateral,
                           "relative_speed_mps": float(ego.get("speed_mps", 0.0)) - speed})
    return sorted(result, key=lambda item: item["gap_m"])


def detect_front_vehicles(objects, ego, **kwargs):
    """Return only positively classified vehicles ahead of Ego.

    Unknown classifications are never promoted to vehicles.
    """
    return _detect_front_objects(objects, ego, vehicle_filter=True, **kwargs)


def detect_front_nonvehicles(objects, ego, **kwargs):
    """Find unknown/non-vehicle obstacles that block the optional bypass.

    This is a read-only policy gate. Autoware's normal obstacle planner remains
    responsible for slowing or stopping; this function never commands motion.
    """
    return _detect_front_objects(objects, ego, vehicle_filter=False, **kwargs)


def normalize_predicted_objects(message, ego, *, now_ros_sec,
                               max_age_s=0.5,
                               vehicle_labels=(1, 2, 3, 4, 5)):
    """Normalize the installed Autoware PredictedObjects schema fail-closed.

    Uses `header`, `objects[].classification`, `kinematics.initial_pose_with_covariance`,
    `initial_twist_with_covariance`, and `shape` fields verified from the live
    V4 container's `ros2 interface show` output. It does not infer lane
    membership; `detect_front_vehicles` applies the geometric ego corridor.
    """
    header = message.header
    stamp = float(header.stamp.sec) + float(header.stamp.nanosec) * 1e-9
    now = float(now_ros_sec)
    age = now - stamp
    if (header.frame_id != ego.get("frame_id") or not math.isfinite(age) or
            age < 0.0 or age > float(max_age_s)):
        return {"valid": False, "age_s": age,
                "reason": "OBJECTS_STALE_OR_FRAME_MISMATCH", "objects": []}
    normalized = []
    for obj in message.objects:
        labels = [int(classification.label) for classification in obj.classification]
        is_vehicle = any(label in (1, 2, 3, 4, 5) for label in labels)
        if vehicle_labels is not None and not any(int(classification.label) in vehicle_labels
                                                  for classification in obj.classification):
            continue
        pose = obj.kinematics.initial_pose_with_covariance.pose
        twist = obj.kinematics.initial_twist_with_covariance.twist.linear
        shape = obj.shape
        length, width = abs(float(shape.dimensions.x)), abs(float(shape.dimensions.y))
        if length <= 0.0 or width <= 0.0:
            points = list(shape.footprint.points)
            if len(points) < 3:
                return {"valid": False, "age_s": age, "reason": "OBJECT_SHAPE_UNKNOWN", "objects": []}
            xs, ys = [float(p.x) for p in points], [float(p.y) for p in points]
            length, width = max(xs) - min(xs), max(ys) - min(ys)
        q = pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if (not all(math.isfinite(float(v)) for v in
                    (pose.position.x, pose.position.y, twist.x, twist.y, yaw, length, width)) or
                min(length,width) <= 0):
            return {"valid": False, "age_s": age, "reason": "INVALID_OBJECT_GEOMETRY", "objects": []}
        normalized.append({
            "x": float(pose.position.x), "y": float(pose.position.y),
            "yaw_rad": yaw,
            # Speed magnitude is used only to distinguish stopped vs moving;
            # sign/frame semantics are intentionally not inferred.
            "speed_mps": math.hypot(float(twist.x), float(twist.y)),
            "length_m": max(length, width), "width_m": min(length, width),
            "vehicle": is_vehicle,
            "classification_labels": labels,
            "classification_known": bool(labels) and any(label != 0 for label in labels),
            "track_id": bytes(obj.object_id.uuid).hex(), "age_s": age,
            "existence_probability": float(obj.existence_probability),
        })
    return {"valid": True, "age_s": age, "reason": "FRESH_MATCHED_FRAME",
            "objects": normalized}


def normalize_traffic_context(signal_message, factor_messages, *, now_ros_sec,
                              relevant_signal_group_ids, route_map_match,
                              max_age_s=0.5):
    """Extract only current-Route signal groups and fail closed on ambiguity.

    `relevant_signal_group_ids` must be resolved from the active Native map and
    Route. The type/field names here match the running Autoware interfaces:
    TrafficLightGroupArray.stamp/groups/elements and PlanningFactorArray.
    Any active STOP planning factor blocks bypass conservatively.
    """
    if route_map_match is not True or relevant_signal_group_ids is None:
        return {"valid": False, "reason": "ROUTE_MAP_SIGNAL_SCOPE_UNVERIFIED",
                "traffic_signal": [], "traffic_factors": []}
    ids = {int(value) for value in relevant_signal_group_ids}

    def age_of(stamp):
        return float(now_ros_sec) - (float(stamp.sec) + float(stamp.nanosec) * 1e-9)

    try:
        signal_age = age_of(signal_message.stamp)
        factor_ages = [age_of(message.header.stamp) for message in factor_messages]
    except (AttributeError, TypeError, ValueError):
        return {"valid": False, "reason": "TRAFFIC_CONTEXT_TIMESTAMP_UNAVAILABLE",
                "traffic_signal": [], "traffic_factors": []}
    if (not math.isfinite(signal_age) or signal_age < 0 or signal_age > max_age_s or
            any(not math.isfinite(age) or age < 0 or age > max_age_s for age in factor_ages)):
        return {"valid": False, "reason": "TRAFFIC_CONTEXT_STALE",
                "signal_age_s": signal_age, "factor_ages_s": factor_ages,
                "traffic_signal": [], "traffic_factors": []}

    color_names = {1: "RED", 2: "AMBER", 3: "GREEN"}
    found = {}
    for group in signal_message.traffic_light_groups:
        group_id = int(group.traffic_light_group_id)
        if group_id not in ids:
            continue
        colors = []
        for element in group.elements:
            color = color_names.get(int(element.color), "UNKNOWN")
            if int(element.status) == 3:  # TrafficLightElement.FLASHING
                color = "FLASHING"
            colors.append(color)
        found[group_id] = colors or ["UNKNOWN"]
    signals = []
    for group_id in sorted(ids):
        signals.extend(found.get(group_id, ["UNKNOWN"]))

    stop_factors = []
    for array in factor_messages:
        for factor in array.factors:
            if int(factor.behavior) == 3:  # PlanningFactor.STOP
                stop_factors.append({"module": str(factor.module),
                                     "detail": str(factor.detail)})
    return {"valid": True, "reason": "CURRENT_ROUTE_MAP_SCOPE_CHECKED",
            "signal_age_s": signal_age, "factor_ages_s": factor_ages,
            "traffic_signal": signals, "traffic_factors": stop_factors}


def classify_front_scene(*, front_vehicles, stopped_duration_s,
                         traffic_signal, traffic_factors, stopped_vehicle_count,
                         signal_age_s, factor_age_s, context_max_age_s=0.5,
                         traffic_context_valid=False, stopped_speed_mps=0.3,
                         observation_s=3.0, front_nonvehicles=()):
    """Return CLEAR / STOPPED_LEAD / SIGNAL_WAIT / CONGESTION / UNKNOWN.

    Missing or stale signal/factor context is never interpreted as permission
    to pass a stopped vehicle.
    """
    if front_nonvehicles:
        obstacle = front_nonvehicles[0]
        known = obstacle.get("classification_known") is True
        return {"classification": "UNKNOWN",
                "reason": ("FRONT_NON_VEHICLE_OBSTACLE" if known else
                           "FRONT_OBJECT_CLASSIFICATION_UNKNOWN"),
                "blocking_obstacle": obstacle}
    if not front_vehicles:
        return {"classification": "CLEAR", "reason": "NO_FRONT_VEHICLE"}
    nearest = front_vehicles[0]
    if float(stopped_vehicle_count) >= 2:
        return {"classification": "CONGESTION", "reason": "MULTIPLE_STOPPED_VEHICLES",
                "lead": nearest}
    if (signal_age_s is None or factor_age_s is None or
            signal_age_s > context_max_age_s or factor_age_s > context_max_age_s):
        return {"classification": "UNKNOWN", "reason": "TRAFFIC_CONTEXT_STALE",
                "lead": nearest}
    if traffic_context_valid is not True:
        return {"classification": "UNKNOWN", "reason": "TRAFFIC_AHEAD_SCOPE_UNVERIFIED",
                "lead": nearest}
    if any(str(value).upper() != "GREEN" for value in (traffic_signal or [])):
        return {"classification": "SIGNAL_WAIT", "reason": "SIGNAL_NOT_CONFIRMED_GO",
                "lead": nearest}
    if traffic_factors:
        return {"classification": "SIGNAL_WAIT", "reason": "ACTIVE_STOP_PLANNING_FACTOR",
                "lead": nearest}
    if float(nearest.get("speed_mps", math.inf)) > stopped_speed_mps:
        return {"classification": "LOW_SPEED_LEAD", "reason": "LEAD_NOT_STOPPED",
                "lead": nearest}
    if float(stopped_duration_s) < observation_s:
        return {"classification": "OBSERVING", "reason": "STOPPED_DURATION_NOT_MET",
                "lead": nearest, "stopped_duration_s": float(stopped_duration_s)}
    return {"classification": "STOPPED_LEAD", "reason": "STATIONARY_LEAD_CONFIRMED",
            "lead": nearest, "stopped_duration_s": float(stopped_duration_s)}


def lane_change_needed(scene):
    """Only a persistent, isolated stopped vehicle is eligible for a bypass."""
    return scene.get("classification") == "STOPPED_LEAD"


def assess_moving_lead_need(*, lead_speed_mps, ego_speed_mps, gap_m,
                            road_speed_limit_mps, route_reference_speed_mps,
                            same_track_duration_s, competing_slowdown_reasons=(),
                            minimum_speed_deficit_mps=None,
                            minimum_observation_s=None,
                            following_gap_m=None):
    """Assess a persistent moving lead against free-flow route intent.

    The reference is the lesser of an explicit road limit and the BPP
    PathWithLaneId speed at Ego, not the obstacle-capped final trajectory.
    This function is diagnostic/policy evidence only; it does not request a
    lane change. Missing or uncommissioned thresholds fail closed.
    """
    names = ("lead_speed_mps", "ego_speed_mps", "gap_m",
             "road_speed_limit_mps", "route_reference_speed_mps",
             "same_track_duration_s", "minimum_speed_deficit_mps",
             "minimum_observation_s", "following_gap_m")
    raw = (lead_speed_mps, ego_speed_mps, gap_m, road_speed_limit_mps,
           route_reference_speed_mps, same_track_duration_s,
           minimum_speed_deficit_mps, minimum_observation_s, following_gap_m)
    try:
        values = [float(value) for value in raw]
    except (TypeError, ValueError):
        return {"eligible": False, "reason": "SPEED_REFERENCE_OR_POLICY_THRESHOLD_UNAVAILABLE"}
    if not all(math.isfinite(value) for value in values):
        return {"eligible": False, "reason": "SPEED_REFERENCE_OR_POLICY_THRESHOLD_NONFINITE"}
    lead, ego, gap, road_limit, route_target, duration, deficit_min, observe_min, gap_min = values
    if min(lead, ego, gap, road_limit, route_target, duration, deficit_min,
           observe_min, gap_min) < 0 or road_limit <= 0 or route_target <= 0:
        return {"eligible": False, "reason": "INVALID_SPEED_REFERENCE_OR_THRESHOLD"}
    target = min(road_limit, route_target)
    deficit = target - lead
    result = {"eligible": False, "reason": "MOVING_LEAD_NOT_CONSTRAINING",
              "reference_speed_mps": target,
              "reference_sources": ["EXPLICIT_ROAD_LIMIT", "ACTIVE_ROUTE_BPP_PATH"],
              "speed_deficit_mps": deficit, "gap_m": gap,
              "same_track_duration_s": duration,
              "competing_slowdown_reasons": sorted(set(map(str, competing_slowdown_reasons)))}
    if competing_slowdown_reasons:
        result["reason"] = "OTHER_SPEED_RESTRICTION_ACTIVE"
    elif deficit < deficit_min:
        result["reason"] = "LEAD_SPEED_NOT_ENOUGH_BELOW_ROUTE_TARGET"
    elif duration < observe_min:
        result["reason"] = "SPEED_DEFICIT_NOT_PERSISTENT"
    elif gap > gap_min:
        result["reason"] = "FOLLOWING_GAP_NOT_CONSTRAINING"
    else:
        result["eligible"] = True
        result["reason"] = "PERSISTENT_MOVING_LEAD_REDUCES_ROUTE_TARGET"
    return result


@dataclass
class PreferredLaneChangeMachine:
    """One-shot, in-motion request through Autoware's preferred-lane API.

    This does not replace BPP: completion requires a matching target-lane BPP
    path, safe RTC authorization, Validator acceptance, and observed lane
    occupancy. It never sends STOP/DRIVE or changes the Route goal.
    """
    enabled: bool = False
    state: str = "DISABLED"
    key: tuple[Any, ...] | None = None
    selected_lead_id: Any = None
    selected_route_uuid: Any = None
    selected_candidate: dict | None = None
    requested_at: float | None = None
    cooldown_until: float = 0.0
    failure_reason: str | None = None
    completion_since: float | None = None
    request_timeout_s: float = 8.0
    execution_timeout_s: float = 60.0
    retry_cooldown_s: float = 30.0

    def reset(self, key):
        self.key = key
        self.state = "OBSERVING" if self.enabled else "DISABLED"
        self.selected_candidate = None
        self.selected_lead_id = None
        self.selected_route_uuid = None
        self.requested_at = None
        self.failure_reason = None
        self.completion_since = None

    def tick(self, *, now, key, route_uuid, lead_id, assessment, candidates, coordinator,
             predicted_paths_enabled, unknown_objects_checked=False,
             current_lane_objects_checked=False, service_result=None,
             route_preference_confirmed=False, planner_safe=False,
             lane_change_completed=False, goal_unchanged=True):
        if self.key != key:
            if self.state in ("REQUESTING", "WAITING_FOR_ROUTE", "WAITING_FOR_BPP", "EXECUTING"):
                self.state = "ABORTED"
                self.failure_reason = "LEAD_ROUTE_OR_GOAL_GENERATION_CHANGED"
                return {"state": self.state, "action": None, "reason": self.failure_reason}
            self.reset(key)
        if not self.enabled:
            self.state = "DISABLED"
            return {"state": self.state, "action": None, "reason": "FEATURE_OFF"}

        active = self.state in ("REQUESTING", "WAITING_FOR_ROUTE", "WAITING_FOR_BPP",
                                "EXECUTING")
        if not goal_unchanged:
            self.state = "ABORTED"
            self.failure_reason = "GOAL_OR_ROUTE_IDENTITY_CHANGED"
            return {"state": self.state, "action": None, "reason": self.failure_reason}
        if active and (not coordinator or coordinator.get("state") != "DRIVING" or
                       coordinator.get("pending") or coordinator.get("drive_inhibit")):
            self.state = "ABORTED"
            self.failure_reason = "STOP_HOLD_OR_COORDINATOR_STATE_CHANGED"
            return {"state": self.state, "action": None, "reason": self.failure_reason}
        if (self.state in ("REQUESTING", "WAITING_FOR_ROUTE") and
                lead_id != self.selected_lead_id):
            self.state = "ABORTED"
            self.failure_reason = "LEAD_TRACK_CHANGED_DURING_MANEUVER"
            return {"state": self.state, "action": None, "reason": self.failure_reason}
        if active and route_uuid != self.selected_route_uuid:
            self.state = "ABORTED"
            self.failure_reason = "ROUTE_UUID_CHANGED_DURING_MANEUVER"
            return {"state": self.state, "action": None, "reason": self.failure_reason}
        if self.state in ("COMPLETE", "FAILED", "ABORTED"):
            return {"state": self.state, "action": None,
                    "reason": self.failure_reason or "ONE_ATTEMPT_PER_ROUTE_GOAL_LEAD"}

        if self.state in ("REQUESTING", "WAITING_FOR_ROUTE", "WAITING_FOR_BPP",
                          "EXECUTING") and self.requested_at is not None:
            limit = self.request_timeout_s if self.state in ("REQUESTING", "WAITING_FOR_ROUTE") else self.execution_timeout_s
            if now - self.requested_at > limit:
                timed_out_state = self.state
                self.state = "FAILED"
                self.failure_reason = timed_out_state + "_TIMEOUT"
                self.cooldown_until = now + self.retry_cooldown_s
                return {"state": self.state, "action": None, "reason": self.failure_reason}

        if self.state == "REQUESTING":
            if service_result is None:
                return {"state": self.state, "action": None, "reason": "SERVICE_PENDING"}
            if service_result.get("success") is not True:
                self.state = "FAILED"
                self.failure_reason = service_result.get("reason", "PREFERRED_LANE_SERVICE_REJECTED")
                self.cooldown_until = now + self.retry_cooldown_s
                return {"state": self.state, "action": None, "reason": self.failure_reason}
            # The service reports its local request result before the mission
            # planner's asynchronous preferred-primitive response is known.
            self.state = "WAITING_FOR_ROUTE"

        if self.state == "WAITING_FOR_ROUTE":
            if route_preference_confirmed:
                self.state = "WAITING_FOR_BPP"
            else:
                return {"state": self.state, "action": None,
                        "reason": "WAITING_FOR_SAME_UUID_PREFERRED_ROUTE_UPDATE"}

        if self.state == "WAITING_FOR_BPP":
            if planner_safe:
                self.state = "EXECUTING"
            else:
                return {"state": self.state, "action": None,
                        "reason": "WAITING_FOR_TARGET_PATH_RTC_AND_VALIDATOR"}

        if self.state == "EXECUTING":
            if lane_change_completed:
                self.state = "COMPLETE"
                self.cooldown_until = now + self.retry_cooldown_s
                return {"state": self.state, "action": None,
                        "reason": "TARGET_LANE_FOOTPRINT_CONFIRMED"}
            return {"state": self.state, "action": None,
                    "reason": "MONITORING_AUTOWARE_LANE_CHANGE"}

        if now < self.cooldown_until:
            self.state = "COOLDOWN"
            return {"state": self.state, "action": None, "reason": "RETRY_COOLDOWN"}
        if assessment.get("eligible") is not True or lead_id is None:
            self.state = "OBSERVING"
            return {"state": self.state, "action": None,
                    "reason": assessment.get("reason", "LEAD_NOT_ELIGIBLE")}
        if predicted_paths_enabled is not True:
            self.state = "BLOCKED"
            return {"state": self.state, "action": None,
                    "reason": "BPP_ALL_PREDICTED_PATH_COLLISION_CHECK_REQUIRED"}
        if unknown_objects_checked is not True:
            self.state = "BLOCKED"
            return {"state": self.state, "action": None,
                    "reason": "BPP_UNKNOWN_OBJECT_COLLISION_CHECK_REQUIRED"}
        if current_lane_objects_checked is not True:
            self.state = "BLOCKED"
            return {"state": self.state, "action": None,
                    "reason": "BPP_CURRENT_LANE_COLLISION_CHECK_REQUIRED"}
        if (not coordinator or coordinator.get("state") != "DRIVING" or
                coordinator.get("pending") or coordinator.get("drive_inhibit")):
            self.state = "BLOCKED"
            return {"state": self.state, "action": None,
                    "reason": "COORDINATOR_NOT_IN_UNINTERRUPTED_DRIVING_STATE"}
        candidate = choose_legal_candidate(candidates)
        if candidate is None:
            self.state = "BLOCKED"
            return {"state": self.state, "action": None,
                    "reason": "NO_VERIFIED_ADJACENT_LANE_AND_GOAL_PATH"}
        self.selected_candidate = candidate
        self.selected_lead_id = lead_id
        self.selected_route_uuid = route_uuid
        self.requested_at = now
        self.state = "REQUESTING"
        return {"state": self.state, "action": "REQUEST_PREFERRED_LANE",
                "side": candidate["side"], "target_lane": candidate["target_lane"],
                "source_lane": candidate["source_lane"],
                "lead_id": lead_id, "route_uuid": route_uuid,
                "goal_generation": key[0]}


def safe_stopping_distance_m(speed_mps, *, reaction_time_s=1.0,
                             comfortable_deceleration_mps2=2.0,
                             standstill_margin_m=5.0):
    """Conservative screening envelope; Autoware remains responsible for braking.

    This is not a brake command or a substitute for the planner. If current
    speed/gap data are absent, callers must not authorize a bypass.
    """
    try:
        speed = float(speed_mps)
        reaction = float(reaction_time_s)
        decel = float(comfortable_deceleration_mps2)
        margin = float(standstill_margin_m)
    except (TypeError, ValueError):
        return None
    if (not all(math.isfinite(v) for v in (speed, reaction, decel, margin)) or
            speed < 0 or reaction < 0 or decel <= 0 or margin < 0):
        return None
    return margin + speed * reaction + speed * speed / (2.0 * decel)


def coordinator_stop_owner(snapshot):
    """Normalize persisted Coordinator ownership without inferring a source."""
    if not isinstance(snapshot, dict):
        return None, None
    record = snapshot.get("last_stop_source")
    if isinstance(record, dict):
        return record.get("source"), record.get("epoch")
    if isinstance(record, str):
        return record, snapshot.get("epoch")
    return None, None


def assess_adjacent_lane(*, front_gap_m, front_speed_mps, rear_gap_m,
                         rear_speed_mps, ego_speed_mps, age_s,
                         reaction_time_s=2.0, decel_mps2=2.0,
                         standstill_gap_m=8.0, minimum_rear_ttc_s=6.0,
                         max_age_s=0.5):
    """Conservative longitudinal occupancy check for a candidate lane.

    Unknown/stale measurements are rejected. Planner collision and footprint
    validation remain mandatory and are performed after route generation.
    """
    values = (front_gap_m, front_speed_mps, rear_gap_m, rear_speed_mps,
              ego_speed_mps, age_s)
    try:
        front_gap, vf, rear_gap, vr, ve, age = map(float, values)
    except (TypeError, ValueError):
        return {"safe": False, "reason": "ADJACENT_LANE_DATA_UNAVAILABLE"}
    if not all(math.isfinite(v) for v in (front_gap, vf, rear_gap, vr, ve, age)) or age > max_age_s:
        return {"safe": False, "reason": "ADJACENT_LANE_DATA_STALE"}
    if min(front_gap, rear_gap, vf, vr, ve) < 0:
        return {"safe": False, "reason": "INVALID_ADJACENT_LANE_MEASUREMENT"}
    reaction = max(0.0, ve - vf) * reaction_time_s
    braking = max(0.0, ve * ve - vf * vf) / (2.0 * decel_mps2)
    required_front = standstill_gap_m + reaction + braking
    rear_closing = max(0.0, vr - ve)
    rear_ttc = math.inf if rear_closing < 1e-3 else rear_gap / rear_closing
    rear_required = standstill_gap_m + vr * reaction_time_s + vr * vr / (2.0 * decel_mps2)
    if front_gap < required_front:
        return {"safe": False, "reason": "ADJACENT_FRONT_GAP_TOO_SMALL",
                "front_gap_m": front_gap, "required_front_gap_m": required_front,
                "rear_ttc_s": rear_ttc}
    if rear_gap < rear_required or rear_ttc < minimum_rear_ttc_s:
        return {"safe": False, "reason": "ADJACENT_REAR_GAP_TOO_SMALL",
                "rear_gap_m": rear_gap, "required_rear_gap_m": rear_required,
                "rear_ttc_s": rear_ttc}
    return {"safe": True, "reason": "GAPS_PASS_POLICY",
            "front_gap_m": front_gap, "required_front_gap_m": required_front,
            "rear_gap_m": rear_gap, "required_rear_gap_m": rear_required,
            "rear_ttc_s": rear_ttc}


def assess_route_change_window(*, available_distance_m, prepare_distance_m,
                               lateral_change_distance_m,
                               completion_distance_m, safety_margin_m):
    """Compare current-route space with the active BPP/profile requirements.

    Distances must be measured on the current forward route and taken from the
    loaded BPP profile/vehicle model. No defaults are supplied intentionally.
    """
    values = (available_distance_m, prepare_distance_m,
              lateral_change_distance_m, completion_distance_m, safety_margin_m)
    try:
        available, prepare, lateral, completion, margin = map(float, values)
    except (TypeError, ValueError):
        return {"sufficient": False, "reason": "ROUTE_WINDOW_EVIDENCE_UNAVAILABLE"}
    if not all(math.isfinite(v) for v in
               (available, prepare, lateral, completion, margin)):
        return {"sufficient": False, "reason": "ROUTE_WINDOW_EVIDENCE_UNAVAILABLE"}
    if min(available, prepare, lateral, completion, margin) < 0:
        return {"sufficient": False, "reason": "INVALID_ROUTE_WINDOW_DISTANCE"}
    required = prepare + lateral + completion + margin
    return {"sufficient": available >= required,
            "available_distance_m": available,
            "prepare_distance_m": prepare,
            "lateral_change_distance_m": lateral,
            "completion_distance_m": completion,
            "safety_margin_m": margin,
            "required_distance_m": required,
            "reason": "SPACE_SUFFICIENT" if available >= required else
                      "ROUTE_WINDOW_TOO_SHORT"}


def choose_legal_candidate(candidates):
    """Choose the shortest verified, legal route-via candidate; fail closed."""
    required = ("same_direction", "native_change_allowed", "outside_forbidden_zone",
                "space_sufficient", "goal_reachable", "footprint_safe",
                "adjacent_safe", "waypoint_valid")
    viable = []
    for candidate in candidates:
        if not all(candidate.get(key) is True for key in required):
            continue
        try:
            cost = float(candidate["route_distance_m"])
        except (KeyError, TypeError, ValueError):
            continue
        if math.isfinite(cost) and cost > 0:
            viable.append((cost, str(candidate["side"]), candidate))
    return min(viable, key=lambda row: (row[0], row[1]))[2] if viable else None


def assess_legal_change_candidate(*, route_window, lanelet_relation,
                                  marking_rule, adjacent_gap,
                                  planner_bounds, goal_reachable,
                                  footprint_safe, waypoint_valid):
    """Join independently measured evidence; missing evidence fails closed.

    `route_window` must come from the current Route, `lanelet_relation` from
    the active Native Lanelet2 RoutingGraph, and `marking_rule` from the
    active map's directional lane-change permission. BPP/RTC and scene checks
    remain authoritative after route submission.
    """
    checks = {
        "same_direction": lanelet_relation.get("same_direction") is True,
        "native_change_allowed": lanelet_relation.get("lateral_connected") is True,
        "outside_forbidden_zone": marking_rule.get("allowed") is True and
                                  marking_rule.get("in_roundabout") is False,
        "space_sufficient": route_window.get("sufficient") is True and
                            planner_bounds.get("sufficient") is True,
        "adjacent_safe": adjacent_gap.get("safe") is True,
        "goal_reachable": goal_reachable is True,
        "footprint_safe": footprint_safe is True,
        "waypoint_valid": waypoint_valid is True,
    }
    missing = [name for name, passed in checks.items() if not passed]
    return {"eligible": not missing, "checks": checks,
            "rejected_by": missing,
            "reason": "ALL_EVIDENCE_PASS" if not missing else "REQUIRED_EVIDENCE_MISSING_OR_FAILED"}


@dataclass
class FrontVehicleResponseMachine:
    """One maneuver attempt per Route UUID/Goal generation; no side oscillation."""
    enabled: bool = False
    state: str = "DISABLED"
    route_key: tuple[Any, Any] | None = None
    lead_id: Any = None
    stopped_since: float | None = None
    stop_epoch: int | None = None
    stop_request_epoch: int | None = None
    selected_side: str | None = None
    selected_candidate: dict | None = None
    cooldown_until: float = 0.0
    route_uuid: Any = None
    failure_reason: str | None = None
    _route_requested: bool = False
    _drive_requested: bool = False
    _goal_generation: Any = None
    _mission_id: Any = None
    _original_route_uuid: Any = None
    _last_gap_check: float = 0.0
    _stop_only_reason: str | None = None
    _stop_requested: bool = False
    _timed_state: str | None = None
    _state_entered_at: float = 0.0
    _monitor_started_at: float | None = None
    _last_progress_m: float | None = None
    _last_progress_at: float | None = None
    observation_s: float = 3.0
    retry_cooldown_s: float = 30.0
    gap_recheck_s: float = 1.0
    minimum_stop_margin_m: float = 5.0
    reaction_time_s: float = 1.0
    comfortable_deceleration_mps2: float = 2.0
    stop_confirm_timeout_s: float = 30.0
    route_response_timeout_s: float = 8.0
    planner_validation_timeout_s: float = 20.0
    drive_admission_timeout_s: float = 30.0
    no_motion_timeout_s: float = 5.0
    no_progress_timeout_s: float = 8.0
    maneuver_timeout_s: float = 60.0
    freshness_max_age_s: float = 0.5

    def reset_for_route(self, route_uuid, goal_generation, mission_id=None):
        self.route_key = (route_uuid, goal_generation, mission_id)
        self._original_route_uuid = route_uuid
        self._goal_generation = goal_generation
        self._mission_id = mission_id
        self.state = "IDLE" if self.enabled else "DISABLED"
        self.lead_id = None
        self.stopped_since = None
        self.stop_epoch = None
        self.stop_request_epoch = None
        self.selected_side = None
        self.selected_candidate = None
        self.route_uuid = route_uuid
        self.failure_reason = None
        self._route_requested = False
        self._drive_requested = False
        self._stop_only_reason = None
        self._stop_requested = False
        self._timed_state = None
        self._monitor_started_at = None
        self._last_progress_m = None
        self._last_progress_at = None

    def tick(self, *, now, route_uuid, goal_generation, perception_age,
             odometry_age, front_scene, candidates=(), coordinator=None,
             route_result=None, planner_route_uuid=None, planner_safe=False,
             drive_result=None, lane_change_completed=False, route_arrived=False,
             route_progress_m=None, ego_speed_mps=None, mission_id=None):
        """Return an action record; caller invokes only existing safe adapters."""
        # A route UUID change is expected after our own route-via request.
        # Only a new Goal generation resets the attempt. An unrelated external
        # Route replacement aborts the active attempt instead of oscillating.
        if (self.route_key is None or goal_generation != self._goal_generation or
                mission_id != self._mission_id):
            self.reset_for_route(route_uuid, goal_generation, mission_id)
        elif (route_uuid != self._original_route_uuid and
              route_uuid != self.route_uuid and
              not (self.state == "REQUESTING_ROUTE" and route_result and
                   route_result.get("route_uuid") == route_uuid and
                   route_result.get("goal_matches") is True and route_result.get("success") is True) and
              self.state not in ("IDLE", "OBSERVING", "WAITING_FOR_SIGNAL",
                                 "WAITING_FOR_FRESH_DATA", "COOLDOWN", "DISABLED")):
            return self.abort("UNEXPECTED_ROUTE_REPLACEMENT", now)
        if not self.enabled:
            self.state = "DISABLED"
            return {"state": self.state, "action": None}
        if self.state != self._timed_state:
            self._timed_state = self.state
            self._state_entered_at = now
        state_timeout = {
            "REQUESTING_SAFE_STOP": self.stop_confirm_timeout_s,
            "REQUESTING_ROUTE": self.route_response_timeout_s,
            "VALIDATING_ROUTE": self.planner_validation_timeout_s,
            "REQUESTING_COORDINATED_DRIVE": self.drive_admission_timeout_s,
        }.get(self.state)
        if state_timeout is not None and now - self._state_entered_at > state_timeout:
            return self.abort(self.state + "_TIMEOUT", now)
        if (perception_age is None or odometry_age is None or
                not math.isfinite(perception_age) or not math.isfinite(odometry_age) or
                not 0 <= perception_age <= self.freshness_max_age_s or
                not 0 <= odometry_age <= self.freshness_max_age_s):
            active_states = {"REQUESTING_SAFE_STOP", "WAITING_FOR_GAP",
                             "REQUESTING_ROUTE", "VALIDATING_ROUTE",
                             "REQUESTING_COORDINATED_DRIVE", "MONITORING_LANE_CHANGE"}
            if self.state in active_states:
                return {"state": self.state, "action": None,
                        "reason": "STALE_PERCEPTION_OR_ODOMETRY"}
            self.state = "WAITING_FOR_FRESH_DATA"
            self.lead_id = None
            self.stopped_since = None
            return {"state": self.state, "action": None, "reason": "STALE_PERCEPTION_OR_ODOMETRY"}

        classification = front_scene.get("classification", "UNKNOWN")
        if self.state == "WAITING_FOR_GAP":
            if (classification != "STOPPED_LEAD" or
                    front_scene.get("lead", {}).get("track_id") != self.lead_id):
                return {"state": self.state, "action": None,
                        "reason": "LEAD_SCENE_NO_LONGER_ELIGIBLE"}
            if now - self._last_gap_check < self.gap_recheck_s:
                return {"state": self.state, "action": None,
                        "reason": "ADJACENT_GAP_RECHECK_DELAY"}
            stop_source, source_epoch = coordinator_stop_owner(coordinator)
            if not coordinator or coordinator.get("state") != "HOLD" or \
                    coordinator.get("confirmed") is not True or \
                    stop_source != "front_vehicle_response" or \
                    source_epoch != coordinator.get("epoch") or \
                    coordinator.get("epoch") != self.stop_epoch:
                return self.abort("STOP_OWNERSHIP_OR_EPOCH_CHANGED", now)
            candidate = choose_legal_candidate(candidates)
            self._last_gap_check = now
            if candidate is None:
                return {"state": self.state, "action": None,
                        "reason": "NO_VERIFIED_LEGAL_ADJACENT_ROUTE"}
            self.selected_candidate = candidate
            self.selected_side = candidate["side"]
            self._route_requested = True
            self.state = "REQUESTING_ROUTE"
            return {"state": self.state, "action": "REQUEST_AUTOWARE_ROUTE",
                    "candidate": candidate, "goal_must_remain_unchanged": True}
        if self.state in ("IDLE", "OBSERVING", "WAITING_FOR_SIGNAL", "WAITING_FOR_CONGESTION", "BLOCKED_BY_COORDINATOR",
                          "WAITING_FOR_FRESH_DATA", "COOLDOWN"):
            if classification == "CLEAR":
                self.state = "IDLE"
                self.lead_id = None
                self.stopped_since = None
                return {"state": self.state, "action": None}
            if classification == "OBSERVING":
                lead = front_scene.get("lead", {})
                lead_id = lead.get("track_id")
                if lead_id != self.lead_id:
                    self.lead_id, self.stopped_since = lead_id, now
                self.state = "OBSERVING"
                return {"state": self.state, "action": None,
                        "reason": front_scene.get("reason", "STOPPED_LEAD_OBSERVATION")}
            if classification in ("SIGNAL_WAIT", "CONGESTION"):
                self.state = "WAITING_FOR_SIGNAL" if classification == "SIGNAL_WAIT" else "WAITING_FOR_CONGESTION"
                return {"state": self.state, "action": None,
                        "reason": front_scene.get("reason")}
            if classification in ("LOW_SPEED_LEAD", "SLOW_MOVING_LEAD"):
                self.state = "FOLLOWING_MOVING_LEAD"
                return {"state": self.state, "action": None,
                        "reason": "MOVING_LANE_CHANGE_NOT_INTEGRATED"}
            if classification != "STOPPED_LEAD":
                self.state = "OBSERVING" if classification == "OBSERVING" else "WAITING_FOR_FRESH_DATA"
                return {"state": self.state, "action": None,
                        "reason": front_scene.get("reason", "SCENE_UNCERTAIN")}
            lead = front_scene.get("lead", {})
            lead_id = lead.get("track_id")
            if self.lead_id != lead_id:
                self.lead_id, self.stopped_since = lead_id, now
                self.state = "OBSERVING"
                return {"state": self.state, "action": None, "reason": "NEW_STOPPED_LEAD"}
            observed_duration = float(front_scene.get("stopped_duration_s", 0.0) or 0.0)
            if (self.stopped_since is None or
                    max(now - self.stopped_since, observed_duration) < self.observation_s):
                self.state = "OBSERVING"
                return {"state": self.state, "action": None}
            if now < self.cooldown_until:
                self.state = "COOLDOWN"
                return {"state": self.state, "action": None}
            if not self._route_requested and not self._stop_requested:
                if (not coordinator or coordinator.get("state") != "DRIVING" or
                        coordinator.get("pending")):
                    self.state = "BLOCKED_BY_COORDINATOR"
                    self.failure_reason = "COORDINATOR_NOT_DRIVING_OR_REQUEST_PENDING"
                    return {"state": self.state, "action": None,
                            "reason": self.failure_reason}
                try:
                    self.stop_request_epoch = int(coordinator["epoch"])
                except (KeyError, TypeError, ValueError):
                    self.state = "BLOCKED_BY_COORDINATOR"
                    self.failure_reason = "COORDINATOR_EPOCH_UNAVAILABLE"
                    return {"state": self.state, "action": None,
                            "reason": self.failure_reason}
                lead = front_scene.get("lead", {})
                # Stopping distance is a screening guard. If it is not
                # evidenced, still issue STOP but mark the later bypass
                # ineligible.
                gap, speed = lead.get("gap_m"), lead.get("ego_speed_mps")
                required = safe_stopping_distance_m(
                    speed, reaction_time_s=self.reaction_time_s,
                    comfortable_deceleration_mps2=self.comfortable_deceleration_mps2,
                    standstill_margin_m=self.minimum_stop_margin_m)
                if (required is None or gap is None or not math.isfinite(float(gap)) or
                        float(gap) < required):
                    self._stop_only_reason = "INSUFFICIENT_CONFIRMED_STOPPING_ENVELOPE"
                self._stop_requested = True
                self.state = "REQUESTING_SAFE_STOP"
                return {"state": self.state, "action": "REQUEST_COORDINATED_STOP",
                        "source": "front_vehicle_response", "lead_id": lead_id,
                        "ticket_epoch": self.stop_request_epoch}

        if self.state == "REQUESTING_SAFE_STOP":
            lead = front_scene.get("lead", {})
            if (front_scene.get("classification") != "STOPPED_LEAD" or
                    lead.get("track_id") != self.lead_id):
                self.state = "HOLDING_NO_BYPASS"
                self.failure_reason = "LEAD_SCENE_NO_LONGER_ELIGIBLE"
                return {"state": self.state, "action": None,
                        "reason": self.failure_reason}
            stop_source, source_epoch = coordinator_stop_owner(coordinator)
            if coordinator and coordinator.get("state") == "HOLD" and \
                    coordinator.get("confirmed") is True and \
                    stop_source == "front_vehicle_response" and \
                    source_epoch == coordinator.get("epoch") and \
                    coordinator.get("epoch") == self.stop_request_epoch + 1:
                self.stop_epoch = int(coordinator.get("epoch"))
                if self._stop_only_reason:
                    self.state = "HOLDING_NO_BYPASS"
                    self.failure_reason = self._stop_only_reason
                    return {"state": self.state, "action": None,
                            "reason": self.failure_reason}
                candidate = choose_legal_candidate(candidates)
                if candidate is None:
                    self.state = "WAITING_FOR_GAP"
                    self._last_gap_check = now
                    return {"state": self.state, "action": None,
                            "reason": "NO_VERIFIED_LEGAL_ADJACENT_ROUTE"}
                self.selected_candidate = candidate
                self.selected_side = candidate["side"]
                self._route_requested = True
                self.state = "REQUESTING_ROUTE"
                return {"state": self.state, "action": "REQUEST_AUTOWARE_ROUTE",
                        "candidate": candidate, "goal_must_remain_unchanged": True}

            if coordinator and coordinator.get("state") in ("HOLD", "ERROR"):
                owner, owner_epoch = coordinator_stop_owner(coordinator)
                if (owner != "front_vehicle_response" or
                        owner_epoch != self.stop_request_epoch + 1):
                    return self.abort("STOP_OWNERSHIP_OR_EPOCH_CHANGED", now)
            return {"state": self.state, "action": None,
                    "reason": "WAITING_FOR_FEATURE_OWNED_CONFIRMED_STOP"}

        if self.state == "REQUESTING_ROUTE":
            if route_result is None:
                return {"state": self.state, "action": None}
            if not route_result.get("success") or route_result.get("goal_matches") is not True or \
                    not route_result.get("route_uuid"):
                self.state = "FAILED"
                self.failure_reason = route_result.get("reason", "ROUTE_REJECTED_OR_GOAL_CHANGED")
                return {"state": self.state, "action": None, "reason": self.failure_reason}
            self.route_uuid = route_result["route_uuid"]
            self.state = "VALIDATING_ROUTE"

        if self.state == "VALIDATING_ROUTE":
            if planner_route_uuid != self.route_uuid or not planner_safe:
                return {"state": self.state, "action": None,
                        "reason": "WAITING_FOR_MATCHED_SAFE_PLANNER_ROUTE"}
            if not self._drive_requested:
                self._drive_requested = True
                self.state = "REQUESTING_COORDINATED_DRIVE"
                return {"state": self.state, "action": "REQUEST_EXISTING_COORDINATED_DRIVE",
                        "ticket_epoch": self.stop_epoch}

        if self.state == "REQUESTING_COORDINATED_DRIVE":
            if drive_result is None:
                return {"state": self.state, "action": None}
            if drive_result.get("accepted") is not True:
                self.state = "FAILED"
                self.failure_reason = drive_result.get("reason", "COORDINATED_DRIVE_REJECTED")
                return {"state": self.state, "action": None, "reason": self.failure_reason}
            self.state = "MONITORING_LANE_CHANGE"

        if self.state == "MONITORING_LANE_CHANGE":
            if route_arrived:
                self.state = "ARRIVED"
                return {"state": self.state, "action": None}
            if self._monitor_started_at is None:
                self._monitor_started_at = now
                self._last_progress_at = now
                try:
                    self._last_progress_m = float(route_progress_m)
                except (TypeError, ValueError):
                    self._last_progress_m = None
            if now - self._monitor_started_at > self.maneuver_timeout_s:
                return self.abort("LANE_CHANGE_COMPLETION_TIMEOUT", now)
            if route_progress_m is not None:
                try:
                    progress = float(route_progress_m)
                    if math.isfinite(progress) and (self._last_progress_m is None or
                            progress > self._last_progress_m + 0.5):
                        self._last_progress_m = progress
                        self._last_progress_at = now
                except (TypeError, ValueError):
                    pass
            try:
                speed = float(ego_speed_mps)
            except (TypeError, ValueError):
                speed = math.nan
            if (now - self._monitor_started_at > self.no_motion_timeout_s and
                    (not math.isfinite(speed) or speed < 0.2) and
                    (self._last_progress_m is None or self._last_progress_m <= 0.5)):
                return self.abort("RECOVERY_NO_MOTION", now)
            if (self._last_progress_at is not None and
                    now - self._last_progress_at > self.no_progress_timeout_s and
                    now - self._monitor_started_at > self.no_motion_timeout_s):
                return self.abort("LANE_CHANGE_NO_PROGRESS", now)
            if lane_change_completed:
                self.state = "LANE_CHANGE_COMPLETE"
                self.cooldown_until = now + self.retry_cooldown_s
                return {"state": self.state, "action": None}
            return {"state": self.state, "action": None}

        if self.state == "LANE_CHANGE_COMPLETE":
            if route_arrived:
                self.state = "ARRIVED"
            return {"state": self.state, "action": None}

        return {"state": self.state, "action": None,
                "reason": self.failure_reason}

    def abort(self, reason, now):
        self.state = "ABORTED"
        self.failure_reason = reason
        self.cooldown_until = now + 30.0
        self._route_requested = False
        self._drive_requested = False
        return {"state": self.state, "action": None, "reason": reason}


def make_set_route_points_request(request_type, *, goal_pose, waypoint_pose, stamp):
    """Build the verified ADAPI SetRoutePoints request with original Goal intact."""
    request = request_type()
    request.header.frame_id = "map"
    request.header.stamp = stamp
    request.option.allow_goal_modification = False
    request.goal = goal_pose
    request.waypoints = [waypoint_pose]
    return request


def submit_autoware_route_via(*, service, request_type, goal_pose,
                              waypoint_pose, stamp, coordinator, expected_epoch):
    """Submit a same-Goal route via the verified Autoware ADAPI service.

    This is deliberately not a DRIVE action. It requires a confirmed feature-
    owned HOLD at the same epoch and a ready `/api/routing/set_route_points`
    client. Normal Mission Planner/BPP/Validator processing remains in force.
    """
    source, source_epoch = coordinator_stop_owner(coordinator)
    if (not coordinator or coordinator.get("state") != "HOLD" or
            coordinator.get("confirmed") is not True or
            source != "front_vehicle_response" or source_epoch != expected_epoch or
            coordinator.get("epoch") != expected_epoch):
        raise RuntimeError("feature-owned confirmed HOLD at current epoch required")
    if not service.service_is_ready():
        raise RuntimeError("Autoware SetRoutePoints service is not ready")
    request = make_set_route_points_request(
        request_type, goal_pose=goal_pose, waypoint_pose=waypoint_pose,
        stamp=stamp)
    return service.call_async(request)


def load_policy_config(path):
    """Load the separate feature policy; callers should keep disabled by default."""
    import yaml
    values = yaml.safe_load(Path(path).read_text()) or {}
    if not isinstance(values, dict):
        raise ValueError("front-vehicle response config must be a mapping")
    return values


def machine_from_config(config):
    """Create the FSM from configured timing/safety screening values."""
    return FrontVehicleResponseMachine(
        enabled=bool(config.get("enabled", False)),
        observation_s=float(config.get("stopped_lead_observation_s", 3.0)),
        retry_cooldown_s=float(config.get("same_goal_retry_cooldown_s", 30.0)),
        gap_recheck_s=float(config.get("adjacent_gap_recheck_s", 1.0)),
        minimum_stop_margin_m=float(config.get("minimum_standstill_margin_m", 5.0)),
        reaction_time_s=float(config.get("stop_reaction_time_s", 1.0)),
        comfortable_deceleration_mps2=float(
            config.get("comfortable_deceleration_mps2", 2.0)),
        stop_confirm_timeout_s=float(config.get("stop_confirm_timeout_s", 30.0)),
        route_response_timeout_s=float(config.get("route_response_timeout_s", 8.0)),
        planner_validation_timeout_s=float(config.get("planner_validation_timeout_s", 20.0)),
        drive_admission_timeout_s=float(config.get("drive_admission_timeout_s", 30.0)),
        no_motion_timeout_s=float(config.get("no_motion_timeout_s", 5.0)),
        no_progress_timeout_s=float(config.get("no_progress_timeout_s", 8.0)),
        maneuver_timeout_s=float(config.get("maneuver_timeout_s", 60.0)),
        freshness_max_age_s=float(config.get("perception_max_age_s", 0.5)),
    )

