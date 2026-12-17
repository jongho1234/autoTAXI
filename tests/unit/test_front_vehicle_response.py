import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as NS

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from front_vehicle_response.policy import (
    FrontVehicleResponseMachine,
    assess_adjacent_lane,
    assess_legal_change_candidate,
    assess_moving_lead_need,
    assess_route_change_window,
    choose_legal_candidate,
    classify_front_scene,
    detect_front_vehicles,
    detect_front_nonvehicles,
    lane_change_needed,
    load_policy_config,
    machine_from_config,
    make_set_route_points_request,
    normalize_predicted_objects,
    normalize_traffic_context,
    safe_stopping_distance_m,
    submit_autoware_route_via,
)


FRESH = dict(perception_age=0.05, odometry_age=0.04)
STOPPED = {"classification": "STOPPED_LEAD", "reason": "STATIONARY_LEAD_CONFIRMED",
           "stopped_duration_s": 4.0,
           "lead": {"track_id": "lead-1", "gap_m": 30.0,
                    "speed_mps": 0.0, "ego_speed_mps": 8.0}}
COORDINATOR_HOLD = {"state": "HOLD", "confirmed": True,
                    "last_stop_source": {"source": "front_vehicle_response", "epoch": 9},
                    "epoch": 9}
COORDINATOR_DRIVING = {"state": "DRIVING", "confirmed": False,
                       "last_stop_source": None, "epoch": 8, "pending": {}}


def legal_candidate(side="left", **updates):
    result = {"side": side, "route_distance_m": 140.0,
              "same_direction": True, "native_change_allowed": True,
              "outside_forbidden_zone": True, "space_sufficient": True,
              "goal_reachable": True, "footprint_safe": True,
              "adjacent_safe": True, "waypoint_valid": True}
    result.update(updates)
    return result


def observe_then_request_stop(machine):
    first = machine.tick(now=0.0, route_uuid="r1", goal_generation=1,
                         front_scene={"classification": "OBSERVING",
                                      "lead": STOPPED["lead"],
                                      "stopped_duration_s": 0.5}, **FRESH)
    assert first["action"] is None
    return machine.tick(now=3.1, route_uuid="r1", goal_generation=1,
                        front_scene=STOPPED, coordinator=COORDINATOR_DRIVING,
                        **FRESH)


class FrontVehiclePolicyTest(unittest.TestCase):
    def test_moving_lead_assessment_uses_route_target_capped_by_road_limit(self):
        result = assess_moving_lead_need(
            lead_speed_mps=5.0, ego_speed_mps=8.0, gap_m=12.0,
            road_speed_limit_mps=16.0, route_reference_speed_mps=18.0,
            same_track_duration_s=4.0, minimum_speed_deficit_mps=2.0,
            minimum_observation_s=3.0, following_gap_m=20.0)
        self.assertTrue(result["eligible"])
        self.assertEqual(result["reference_speed_mps"], 16.0)
        self.assertEqual(result["reason"], "PERSISTENT_MOVING_LEAD_REDUCES_ROUTE_TARGET")

    def test_moving_lead_competing_restriction_and_missing_sources_fail_closed(self):
        kwargs = dict(lead_speed_mps=5.0, ego_speed_mps=8.0, gap_m=12.0,
            road_speed_limit_mps=16.0, route_reference_speed_mps=18.0,
            same_track_duration_s=4.0, minimum_speed_deficit_mps=2.0,
            minimum_observation_s=3.0, following_gap_m=20.0)
        blocked = assess_moving_lead_need(**kwargs,
            competing_slowdown_reasons=("TRAFFIC_SIGNAL",))
        self.assertFalse(blocked["eligible"])
        self.assertEqual(blocked["reason"], "OTHER_SPEED_RESTRICTION_ACTIVE")
        missing = assess_moving_lead_need(**{**kwargs, "road_speed_limit_mps": None})
        self.assertFalse(missing["eligible"])
        self.assertEqual(missing["reason"], "SPEED_REFERENCE_OR_POLICY_THRESHOLD_UNAVAILABLE")

    def test_moving_lead_does_not_enter_stopped_route_change_flow(self):
        scene = classify_front_scene(
            front_vehicles=[{"track_id": "moving-1", "speed_mps": 2.0}],
            stopped_duration_s=10.0, traffic_signal=["GREEN"], traffic_factors=[],
            stopped_vehicle_count=0, signal_age_s=0.1, factor_age_s=0.1,
            traffic_context_valid=True)
        machine = FrontVehicleResponseMachine(enabled=True)
        result = machine.tick(now=1.0, route_uuid="route", goal_generation=1,
            front_scene=scene, candidates=[legal_candidate()], coordinator=COORDINATOR_DRIVING,
            **FRESH)
        self.assertEqual(result["state"], "FOLLOWING_MOVING_LEAD")
        self.assertIsNone(result["action"])

    def test_config_is_separate_and_feature_defaults_off(self):
        config = load_policy_config(ROOT / "config/front_vehicle_response.yaml")
        machine = machine_from_config(config)
        self.assertFalse(machine.enabled)
        self.assertEqual(machine.observation_s, 3.0)
        self.assertEqual(machine.retry_cooldown_s, 30.0)

    def test_no_front_vehicle_does_not_request_stop_or_route(self):
        machine = FrontVehicleResponseMachine(enabled=True)
        scene = {"classification": "CLEAR", "reason": "NO_FRONT_VEHICLE"}
        result = machine.tick(now=0.0, route_uuid="r1", goal_generation=1,
                              front_scene=scene, **FRESH)
        self.assertEqual(result["state"], "IDLE")
        self.assertIsNone(result["action"])

    def test_stale_perception_or_odometry_never_requests_maneuver(self):
        machine = FrontVehicleResponseMachine(enabled=True)
        for ages in ((0.8, 0.1), (0.1, 0.8), (None, 0.1)):
            result = machine.tick(now=0, route_uuid="r1", goal_generation=1,
                                  perception_age=ages[0], odometry_age=ages[1],
                                  front_scene=STOPPED,
                                  coordinator=COORDINATOR_DRIVING)
            self.assertIsNone(result["action"])
            self.assertEqual(result["state"], "WAITING_FOR_FRESH_DATA")

    def test_new_mission_resets_previous_lane_change_attempt(self):
        machine = FrontVehicleResponseMachine(enabled=True)
        machine.reset_for_route("r1", 1, "mission-a")
        machine.state = "FAILED"
        machine.failure_reason = "old failure"
        result = machine.tick(now=0.0, route_uuid="r1", goal_generation=1,
                              mission_id="mission-b", front_scene={
                                  "classification": "CLEAR"}, **FRESH)
        self.assertEqual(result["state"], "IDLE")
        self.assertIsNone(machine.failure_reason)

    def test_stopped_lead_and_free_adjacent_lane_uses_coordinator_then_route_api(self):
        machine = FrontVehicleResponseMachine(enabled=True)
        first = observe_then_request_stop(machine)
        self.assertEqual(first["action"], "REQUEST_COORDINATED_STOP")
        self.assertEqual(first["ticket_epoch"], 8)
        waiting = machine.tick(now=3.2, route_uuid="r1", goal_generation=1,
                               front_scene=STOPPED, **FRESH)
        self.assertIsNone(waiting["action"])  # no duplicate STOP
        requested = machine.tick(now=3.3, route_uuid="r1", goal_generation=1,
                                 front_scene=STOPPED, candidates=[legal_candidate()],
                                 coordinator=COORDINATOR_HOLD, **FRESH)
        self.assertEqual(requested["action"], "REQUEST_AUTOWARE_ROUTE")
        self.assertTrue(requested["goal_must_remain_unchanged"])

        goal = NS(position=NS(x=12.0, y=34.0, z=0.0),
                  orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))
        waypoint = NS(position=NS(x=20.0, y=34.0, z=0.0),
                      orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))
        class Request:
            def __init__(self):
                self.header = NS(frame_id="", stamp=None)
                self.option = NS(allow_goal_modification=True)
                self.goal = None
                self.waypoints = []
        request = make_set_route_points_request(Request, goal_pose=goal,
                                                waypoint_pose=waypoint, stamp="stamp")
        self.assertIs(request.goal, goal)
        self.assertEqual(request.waypoints, [waypoint])
        self.assertFalse(request.option.allow_goal_modification)

        valid = machine.tick(now=3.4, route_uuid="r1", goal_generation=1,
                             front_scene=STOPPED,
                             route_result={"success": True, "goal_matches": True,
                                           "route_uuid": "r2"},
                             planner_route_uuid="r2", planner_safe=True, **FRESH)
        self.assertEqual(valid["action"], "REQUEST_EXISTING_COORDINATED_DRIVE")
        drive = machine.tick(now=3.5, route_uuid="r2", goal_generation=1,
                             front_scene=STOPPED,
                             drive_result={"accepted": True}, **FRESH)
        self.assertEqual(drive["state"], "MONITORING_LANE_CHANGE")
        done = machine.tick(now=3.6, route_uuid="r2", goal_generation=1,
                            front_scene=STOPPED, lane_change_completed=True, **FRESH)
        self.assertEqual(done["state"], "LANE_CHANGE_COMPLETE")

    def test_unvalidated_or_unmatched_planner_route_never_requests_drive(self):
        machine = FrontVehicleResponseMachine(enabled=True)
        observe_then_request_stop(machine)
        route = machine.tick(now=3.2, route_uuid="r1", goal_generation=1,
                             front_scene=STOPPED,
                             candidates=[legal_candidate()],
                             coordinator=COORDINATOR_HOLD, **FRESH)
        self.assertEqual(route["action"], "REQUEST_AUTOWARE_ROUTE")
        waiting = machine.tick(now=3.3, route_uuid="r1", goal_generation=1,
                               front_scene=STOPPED,
                               route_result={"success": True, "goal_matches": True,
                                             "route_uuid": "r2"},
                               planner_route_uuid="old", planner_safe=True, **FRESH)
        self.assertEqual(waiting["state"], "VALIDATING_ROUTE")
        self.assertIsNone(waiting["action"])
        rejected = machine.tick(now=3.4, route_uuid="r2", goal_generation=1,
                                front_scene=STOPPED, planner_route_uuid="r2",
                                planner_safe=False, **FRESH)
        self.assertEqual(rejected["state"], "VALIDATING_ROUTE")
        self.assertIsNone(rejected["action"])

    def test_occupied_adjacent_lane_waits_and_rechecks_without_duplicate_stop(self):
        machine = FrontVehicleResponseMachine(enabled=True)
        observe_then_request_stop(machine)
        blocked = machine.tick(now=3.2, route_uuid="r1", goal_generation=1,
                               front_scene=STOPPED,
                               candidates=[legal_candidate(adjacent_safe=False)],
                               coordinator=COORDINATOR_HOLD, **FRESH)
        self.assertEqual(blocked["state"], "WAITING_FOR_GAP")
        self.assertIsNone(blocked["action"])
        early = machine.tick(now=3.8, route_uuid="r1", goal_generation=1,
                             front_scene=STOPPED, candidates=[legal_candidate()],
                             coordinator=COORDINATOR_HOLD, **FRESH)
        self.assertIsNone(early["action"])
        free = machine.tick(now=4.3, route_uuid="r1", goal_generation=1,
                            front_scene=STOPPED, candidates=[legal_candidate()],
                            coordinator=COORDINATOR_HOLD, **FRESH)
        self.assertEqual(free["action"], "REQUEST_AUTOWARE_ROUTE")

    def test_signal_wait_and_congestion_are_never_bypassed(self):
        signal = classify_front_scene(
            front_vehicles=[{"track_id": 2, "speed_mps": 0.0}],
            stopped_duration_s=10, traffic_signal=["RED"], traffic_factors=[],
            stopped_vehicle_count=1, signal_age_s=0.1, factor_age_s=0.1,
            traffic_context_valid=True)
        self.assertEqual(signal["classification"], "SIGNAL_WAIT")
        machine = FrontVehicleResponseMachine(enabled=True)
        result = machine.tick(now=0, route_uuid="r1", goal_generation=1,
                              front_scene=signal, candidates=[legal_candidate()], **FRESH)
        self.assertIsNone(result["action"])
        self.assertFalse(lane_change_needed(signal))
        congestion = classify_front_scene(
            front_vehicles=[{"track_id": 2, "speed_mps": 0.0}],
            stopped_duration_s=10, traffic_signal=["GREEN"], traffic_factors=[],
            stopped_vehicle_count=2, signal_age_s=0.1, factor_age_s=0.1,
            traffic_context_valid=True)
        self.assertEqual(congestion["classification"], "CONGESTION")
        self.assertFalse(lane_change_needed(congestion))

    def test_uncertain_stale_or_forbidden_candidates_fail_closed(self):
        scene = classify_front_scene(
            front_vehicles=[{"track_id": 2, "speed_mps": 0.0}],
            stopped_duration_s=10, traffic_signal=["GREEN"], traffic_factors=[],
            stopped_vehicle_count=1, signal_age_s=2.0, factor_age_s=0.1)
        self.assertEqual(scene["classification"], "UNKNOWN")
        self.assertIsNone(choose_legal_candidate([legal_candidate(native_change_allowed=False)]))
        self.assertIsNone(choose_legal_candidate([legal_candidate(outside_forbidden_zone=False)]))
        result = assess_legal_change_candidate(
            route_window={"sufficient": True},
            lanelet_relation={"same_direction": True, "lateral_connected": True},
            marking_rule={"allowed": False, "in_roundabout": True},
            adjacent_gap={"safe": True}, planner_bounds={"sufficient": True},
            goal_reachable=True, footprint_safe=True, waypoint_valid=True)
        self.assertFalse(result["eligible"])
        self.assertIn("outside_forbidden_zone", result["rejected_by"])

    def test_adjacent_gap_and_stopping_distance(self):
        self.assertAlmostEqual(safe_stopping_distance_m(10.0), 40.0)
        self.assertFalse(assess_adjacent_lane(
            front_gap_m=5, front_speed_mps=0, rear_gap_m=30,
            rear_speed_mps=0, ego_speed_mps=10, age_s=0.1)["safe"])
        self.assertFalse(assess_adjacent_lane(
            front_gap_m=100, front_speed_mps=10, rear_gap_m=10,
            rear_speed_mps=20, ego_speed_mps=10, age_s=0.1)["safe"])
        self.assertFalse(assess_adjacent_lane(
            front_gap_m=100, front_speed_mps=10, rear_gap_m=100,
            rear_speed_mps=10, ego_speed_mps=10, age_s=1.0)["safe"])

    def test_route_window_uses_measured_active_profile_requirements(self):
        sufficient = assess_route_change_window(
            available_distance_m=120, prepare_distance_m=20,
            lateral_change_distance_m=35, completion_distance_m=30,
            safety_margin_m=10)
        self.assertTrue(sufficient["sufficient"])
        self.assertEqual(sufficient["required_distance_m"], 95)
        insufficient = assess_route_change_window(
            available_distance_m=90, prepare_distance_m=20,
            lateral_change_distance_m=35, completion_distance_m=30,
            safety_margin_m=10)
        self.assertFalse(insufficient["sufficient"])
        unknown = assess_route_change_window(
            available_distance_m=90, prepare_distance_m=None,
            lateral_change_distance_m=35, completion_distance_m=30,
            safety_margin_m=10)
        self.assertEqual(unknown["reason"], "ROUTE_WINDOW_EVIDENCE_UNAVAILABLE")

    def test_stop_is_still_requested_if_bypass_stopping_envelope_is_missing(self):
        machine = FrontVehicleResponseMachine(enabled=True)
        scene = {**STOPPED, "lead": {**STOPPED["lead"], "ego_speed_mps": None}}
        machine.tick(now=0, route_uuid="r1", goal_generation=1,
                     front_scene={"classification": "OBSERVING",
                                  "lead": scene["lead"],
                                  "stopped_duration_s": 0.5}, **FRESH)
        stop = machine.tick(now=3.1, route_uuid="r1", goal_generation=1,
                            front_scene=scene, coordinator=COORDINATOR_DRIVING,
                            **FRESH)
        self.assertEqual(stop["action"], "REQUEST_COORDINATED_STOP")
        held = machine.tick(now=3.2, route_uuid="r1", goal_generation=1,
                            front_scene=scene, coordinator=COORDINATOR_HOLD,
                            candidates=[legal_candidate()], **FRESH)
        self.assertEqual(held["state"], "HOLDING_NO_BYPASS")
        self.assertEqual(held["reason"], "INSUFFICIENT_CONFIRMED_STOPPING_ENVELOPE")

    def test_route_epoch_or_owner_change_aborts_without_drive(self):
        machine = FrontVehicleResponseMachine(enabled=True)
        observe_then_request_stop(machine)
        owner_changed = {**COORDINATOR_HOLD,
                         "last_stop_source": {"source": "user", "epoch": 9}}
        result = machine.tick(now=3.2, route_uuid="r1", goal_generation=1,
                              front_scene=STOPPED, candidates=[legal_candidate()],
                              coordinator=owner_changed, **FRESH)
        self.assertIsNone(result["action"])
        self.assertEqual(result["state"], "ABORTED")
        self.assertEqual(result["reason"], "STOP_OWNERSHIP_OR_EPOCH_CHANGED")
        wrong_epoch = {**COORDINATOR_HOLD,
                       "last_stop_source": {"source": "front_vehicle_response", "epoch": 9},
                       "epoch": 10}
        # Once feature-owned HOLD was captured, an epoch change aborts rechecks.
        machine.state = "WAITING_FOR_GAP"
        machine.stop_epoch = 9
        machine._last_gap_check = 0.0
        result = machine.tick(now=4.3, route_uuid="r1", goal_generation=1,
                              front_scene=STOPPED,
                              candidates=[legal_candidate(adjacent_safe=False)],
                              coordinator=wrong_epoch, **FRESH)
        self.assertEqual(result["state"], "ABORTED")

    def test_route_submission_requires_feature_owned_confirmed_hold(self):
        goal = object()
        waypoint = object()
        calls = []
        class Service:
            def __init__(self, ready=True): self.ready = ready
            def service_is_ready(self): return self.ready
            def call_async(self, request):
                calls.append(request)
                return "future"
        class Request:
            def __init__(self):
                self.header = NS(frame_id="", stamp=None)
                self.option = NS(allow_goal_modification=True)
                self.goal = None
                self.waypoints = []
        with self.assertRaisesRegex(RuntimeError, "feature-owned confirmed HOLD"):
            submit_autoware_route_via(
                service=Service(), request_type=Request, goal_pose=goal,
                waypoint_pose=waypoint, stamp="now", coordinator={
                    "state": "HOLD", "confirmed": True, "epoch": 9,
                    "last_stop_source": "user"}, expected_epoch=9)
        with self.assertRaisesRegex(RuntimeError, "not ready"):
            submit_autoware_route_via(
                service=Service(False), request_type=Request, goal_pose=goal,
                waypoint_pose=waypoint, stamp="now",
                coordinator=COORDINATOR_HOLD, expected_epoch=9)
        future = submit_autoware_route_via(
            service=Service(), request_type=Request, goal_pose=goal,
            waypoint_pose=waypoint, stamp="now",
            coordinator=COORDINATOR_HOLD, expected_epoch=9)
        self.assertEqual(future, "future")
        self.assertEqual(len(calls), 1)
        self.assertIs(calls[0].goal, goal)
        self.assertEqual(calls[0].waypoints, [waypoint])
        self.assertFalse(calls[0].option.allow_goal_modification)

    def test_detector_uses_forward_same_lane_corridor_and_bumper_gap(self):
        ego = {"x": 0, "y": 0, "yaw_rad": 0, "speed_mps": 5,
               "width_m": 2.0}
        objects = [
            {"x": 12, "y": 0, "yaw_rad": 0, "speed_mps": 0,
             "length_m": 4.0, "width_m": 1.8, "vehicle": True,
             "track_id": "ahead", "age_s": 0.1},
            {"x": -8, "y": 0, "yaw_rad": 0, "speed_mps": 0,
             "length_m": 4.0, "width_m": 1.8, "vehicle": True,
             "track_id": "behind", "age_s": 0.1},
            {"x": 8, "y": 3.5, "yaw_rad": 0, "speed_mps": 0,
             "length_m": 4.0, "width_m": 1.8, "vehicle": True,
             "track_id": "adjacent", "age_s": 0.1},
        ]
        found = detect_front_vehicles(objects, ego)
        self.assertEqual([item["track_id"] for item in found], ["ahead"])
        self.assertAlmostEqual(found[0]["gap_m"], 7.55)
        stale = {**objects[0], "track_id": "old", "age_s": 2.0}
        opposing = {**objects[0], "track_id": "oncoming", "yaw_rad": 3.14159}
        self.assertEqual(detect_front_vehicles([stale, opposing], ego), [])

    def test_live_predicted_objects_schema_normalization_is_fresh_and_frame_checked(self):
        quaternion = NS(x=0.0, y=0.0, z=0.0, w=1.0)
        object_pose = NS(position=NS(x=10.0, y=0.0, z=0.0), orientation=quaternion)
        object_velocity = NS(x=0.0, y=0.0, z=0.0)
        obj = NS(
            classification=[NS(label=1)],
            kinematics=NS(
                initial_pose_with_covariance=NS(pose=object_pose),
                initial_twist_with_covariance=NS(twist=NS(linear=object_velocity))),
            shape=NS(dimensions=NS(x=4.0, y=2.0), footprint=NS(points=[])),
            object_id=NS(uuid=bytes(range(16))), existence_probability=0.9)
        message = NS(header=NS(frame_id="map", stamp=NS(sec=100, nanosec=0)),
                     objects=[obj])
        ego = {"frame_id": "map"}
        parsed = normalize_predicted_objects(message, ego, now_ros_sec=100.2)
        self.assertTrue(parsed["valid"])
        self.assertEqual(parsed["objects"][0]["track_id"], bytes(range(16)).hex())
        self.assertEqual(parsed["objects"][0]["speed_mps"], 0.0)
        unknown_object = NS(
            classification=[NS(label=0)], kinematics=obj.kinematics,
            shape=obj.shape, object_id=NS(uuid=bytes(range(16))),
            existence_probability=0.9)
        unknown_message = NS(header=message.header, objects=[unknown_object])
        unknown = normalize_predicted_objects(
            unknown_message, ego, now_ros_sec=100.2, vehicle_labels=None)
        self.assertTrue(unknown["valid"])
        self.assertFalse(unknown["objects"][0]["vehicle"])
        self.assertFalse(unknown["objects"][0]["classification_known"])
        ego_pose = {"x": 0.0, "y": 0.0, "yaw_rad": 0.0,
                    "speed_mps": 0.0, "width_m": 2.0}
        self.assertEqual(detect_front_vehicles(unknown["objects"], ego_pose), [])
        blockers = detect_front_nonvehicles(unknown["objects"], ego_pose)
        self.assertEqual(len(blockers), 1)
        scene = classify_front_scene(
            front_vehicles=[], front_nonvehicles=blockers,
            stopped_duration_s=10.0, traffic_signal=["GREEN"],
            traffic_factors=[], stopped_vehicle_count=0,
            signal_age_s=0.1, factor_age_s=0.1,
            traffic_context_valid=True)
        self.assertEqual(scene["classification"], "UNKNOWN")
        self.assertEqual(scene["reason"], "FRONT_OBJECT_CLASSIFICATION_UNKNOWN")
        self.assertFalse(lane_change_needed(scene))
        machine = FrontVehicleResponseMachine(enabled=True)
        result = machine.tick(now=1.0, route_uuid="r1", goal_generation=1,
            perception_age=0.1, odometry_age=0.1, front_scene=scene,
            candidates=[legal_candidate()], coordinator=COORDINATOR_DRIVING)
        self.assertIsNone(result["action"])
        stale = normalize_predicted_objects(message, ego, now_ros_sec=102.0)
        self.assertFalse(stale["valid"])
        wrong_frame = normalize_predicted_objects(
            message, {"frame_id": "odom"}, now_ros_sec=100.2)
        self.assertFalse(wrong_frame["valid"])

    def test_native_candidate_generation_requires_confirmed_lead(self):
        from front_vehicle_response.native_evidence import NativeEvidence
        native = object.__new__(NativeEvidence)
        self.assertEqual(native.candidates(ego=None, objects=[], lead=None,
            route_ids=[], goal=None, profile=None, config={}), [])

    def test_signal_context_uses_only_route_scoped_current_map_ids_and_stop_factors(self):
        signal = NS(stamp=NS(sec=10, nanosec=0), traffic_light_groups=[
            NS(traffic_light_group_id=11,
               elements=[NS(color=3, status=2)]),
            NS(traffic_light_group_id=99,
               elements=[NS(color=1, status=2)]),
        ])
        factor = NS(header=NS(stamp=NS(sec=10, nanosec=0)), factors=[])
        green = normalize_traffic_context(
            signal, [factor], now_ros_sec=10.2,
            relevant_signal_group_ids=[11], route_map_match=True)
        self.assertTrue(green["valid"])
        self.assertEqual(green["traffic_signal"], ["GREEN"])
        blocked = normalize_traffic_context(
            signal, [factor], now_ros_sec=10.2,
            relevant_signal_group_ids=[99], route_map_match=True)
        self.assertEqual(blocked["traffic_signal"], ["RED"])
        factor.factors = [NS(behavior=3, module="traffic_light", detail="stop ahead")]
        with_factor = normalize_traffic_context(
            signal, [factor], now_ros_sec=10.2,
            relevant_signal_group_ids=[11], route_map_match=True)
        self.assertTrue(with_factor["traffic_factors"])
        unknown = normalize_traffic_context(
            signal, [factor], now_ros_sec=10.2,
            relevant_signal_group_ids=None, route_map_match=False)
        self.assertFalse(unknown["valid"])


if __name__ == "__main__":
    unittest.main()


class LaneReturnPriorityTest(unittest.TestCase):
    def test_return_yields_to_downstream_lane_choice(self):
        from types import SimpleNamespace
        from front_vehicle_response.lane_return import LaneReturnManager

        def section(preferred, *lanes):
            return SimpleNamespace(preferred_primitive=SimpleNamespace(id=preferred),
                                   primitives=[SimpleNamespace(id=lane) for lane in lanes])

        original = ((11, (11, 12)), (21, (21, 22)), (30, (30,)))
        manager = LaneReturnManager((1, 2), 3, 'current', 11, 12, 'lead', original)
        route = SimpleNamespace(segments=[section(12, 11, 12), section(22, 21, 22), section(30, 30)])
        self.assertIsNone(manager.target(token=(1, 2), epoch=3, route_uuid='current',
                                         route=route, lane=12))

    def test_return_preserves_next_required_lane(self):
        from types import SimpleNamespace
        from front_vehicle_response.lane_return import LaneReturnManager

        def section(preferred, *lanes):
            return SimpleNamespace(preferred_primitive=SimpleNamespace(id=preferred),
                                   primitives=[SimpleNamespace(id=lane) for lane in lanes])

        original = ((11, (11, 12)), (21, (21,)), (30, (30,)))
        manager = LaneReturnManager((1, 2), 3, 'current', 11, 12, 'lead', original)
        route = SimpleNamespace(segments=[section(12, 11, 12), section(21, 21), section(30, 30)])
        self.assertEqual(manager.target(token=(1, 2), epoch=3, route_uuid='current',
                                        route=route, lane=12)['next_preferred'], 21)
