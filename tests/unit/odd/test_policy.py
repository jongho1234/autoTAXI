"""Synthetic-input unit tests, NOT CARLA or Autoware end-to-end evidence."""
import copy
import importlib.util
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src"))
try:
    import yaml
except ImportError as exc:
    raise RuntimeError("Install PyYAML in the test environment: python3 -m pip install PyYAML") from exc
from odd_monitor.policy import ODDPolicy, BASE_STREAMS, validate_config
from odd_monitor.status_gate import require_status
from odd_monitor.carla_observer import sample_world


def config():
    return yaml.safe_load((ROOT / "config/odd.yaml").read_text())


def world(t=0.0, **overrides):
    value = dict(world_id=1, ego_id=7, ego_count=1, frame=int(round(t*20))+100,
                 sim_time=1000.0+t, map_name="/Game/Carla/Maps/Town01",
                 x=240.0, y=2.0, speed_mps=2.0, on_driving_lane=True,
                 road_id=1, lane_id=1, is_junction=False, lateral_error_m=0.05,
                 heading_error_deg=0.0, sun_altitude_deg=45.0, cloudiness=5.0,
                 precipitation=0.0, wetness=0.0, fog_density=0.0, other_vehicles=0,
                 walkers=0, synchronous_mode=True, fixed_delta_seconds=0.05)
    value.update(overrides)
    return value


def feed(policy, t, skip=(), **overrides):
    for name in (*BASE_STREAMS, "trajectory"):
        if name in skip:
            continue
        if name == "world":
            policy.set_world(world(t, **overrides), t)
        else:
            policy.feed(name, 10.0+t, t, ros_stamp=None if name == "clock" else 10.0+t)
    return policy.evaluate(t)


def ready():
    policy = ODDPolicy(config(), "short", 0.0)
    policy.localized = True
    policy.mode = dict(autonomous=False, stopped=True, control_enabled=True, transition=False)
    for i in range(13):
        status = feed(policy, i/10)
    assert status["state"] == "NORMAL", status
    return policy


class ConfigurationTests(unittest.TestCase):
    def test_shipped_configuration(self):
        self.assertEqual(validate_config(config())["schema_version"], 1)

    def test_unknown_root_field_rejected(self):
        c=config(); c["typo"]=1
        with self.assertRaises(ValueError): validate_config(c)

    def test_unknown_nested_field_rejected(self):
        c=config(); c["health"]["timeot"]=1
        with self.assertRaises(ValueError): validate_config(c)

    def test_missing_field_rejected(self):
        c=config(); del c["weather"]["max_fog_density"]
        with self.assertRaises(ValueError): validate_config(c)

    def test_nan_rejected(self):
        c=config(); c["motion"]["maximum_speed_mps"]=math.nan
        with self.assertRaises(ValueError): validate_config(c)

    def test_infinite_rejected(self):
        c=config(); c["health"]["failure_wall_s"]=math.inf
        with self.assertRaises(ValueError): validate_config(c)

    def test_reversed_speed_thresholds(self):
        c=config(); c["motion"]["warning_speed_mps"]=10
        with self.assertRaises(ValueError): validate_config(c)

    def test_negative_timeout(self):
        c=config(); c["health"]["failure_wall_s"]=-1
        with self.assertRaises(ValueError): validate_config(c)

    def test_boolean_numeric_rejected(self):
        c=config(); c["motion"]["maximum_speed_mps"]=True
        with self.assertRaises(ValueError): validate_config(c)

    def test_unknown_profile(self):
        with self.assertRaises(ValueError): ODDPolicy(config(), "Town99", 0)

    def test_empty_lane_allowlist(self):
        c=config(); c["profiles"]["short"]["allowed_road_lanes"]=[]
        with self.assertRaises(ValueError): validate_config(c)

    def test_invalid_bounds(self):
        c=config(); c["profiles"]["short"]["bounds_xy_m"]=[2,1,0,1]
        with self.assertRaises(ValueError): validate_config(c)

    def test_bool_junction_required(self):
        c=config(); c["profiles"]["short"]["allow_junction"]="false"
        with self.assertRaises(ValueError): validate_config(c)

    def test_config_copy_does_not_mutate_caller(self):
        c=config(); p=ODDPolicy(c,"short",0); c["motion"]["maximum_speed_mps"]=100
        self.assertLess(p.config["motion"]["maximum_speed_mps"], 10)


class PolicyTests(unittest.TestCase):
    def test_no_inputs_is_not_ready(self):
        s=ODDPolicy(config(),"short",0).evaluate(0)
        self.assertEqual(s["state"],"NOT_READY"); self.assertFalse(s["admission_allowed"])

    def test_startup_missing_inputs_does_not_latch_forever(self):
        p=ODDPolicy(config(),"short",0); p.evaluate(0)
        p.localized=True; p.mode=dict(autonomous=False, stopped=True, control_enabled=True, transition=False)
        for i in range(31): s=feed(p,i/10)
        self.assertEqual(s["state"],"NORMAL")

    def test_healthy_streams_reach_normal(self):
        self.assertEqual(ready().evaluate(1.2)["state"],"NORMAL")

    def test_early_autonomous_missing_inputs_latches_stop(self):
        p=ODDPolicy(config(),"short",0); p.mode=dict(autonomous=True, stopped=False, control_enabled=True)
        self.assertEqual(p.evaluate(0)["state"],"STOP_REQUIRED")

    def assert_fault(self, code, **change):
        s=feed(ready(),1.3,**change)
        self.assertIn(code,s["latched_reasons"]); self.assertEqual(s["state"],"STOP_REQUIRED")

    def test_wrong_map(self): self.assert_fault("WRONG_MAP",map_name="Town02")
    def test_precipitation(self): self.assert_fault("WEATHER_PRECIPITATION",precipitation=0.1)
    def test_night(self): self.assert_fault("WEATHER_SUN_ALTITUDE_DEG",sun_altitude_deg=-5)
    def test_wet_road(self): self.assert_fault("WEATHER_WETNESS",wetness=1)
    def test_fog(self): self.assert_fault("WEATHER_FOG_DENSITY",fog_density=30)
    def test_clouds(self): self.assert_fault("WEATHER_CLOUDINESS",cloudiness=80)
    def test_geo_bounds(self): self.assert_fault("OUTSIDE_GEOGRAPHIC_BOUNDS",x=270)
    def test_road_lane(self): self.assert_fault("ROAD_LANE_NOT_ALLOWED",lane_id=-1)
    def test_off_road(self): self.assert_fault("OFF_DRIVING_LANE",on_driving_lane=False)
    def test_junction(self): self.assert_fault("JUNCTION_NOT_ALLOWED",is_junction=True)
    def test_heading(self): self.assert_fault("HEADING_NOT_ALLOWED",heading_error_deg=160)
    def test_lateral_at_boundary(self): self.assert_fault("LANE_OFFSET_EXCEEDED",lateral_error_m=1.0)
    def test_speed_above_maximum(self): self.assert_fault("ODD_SPEED_EXCEEDED",speed_mps=9.0)
    def test_other_vehicles(self): self.assert_fault("UNSUPPORTED_TRAFFIC",other_vehicles=1)
    def test_pedestrians_do_not_trigger_actor_limit(self):
        self.assertEqual(feed(ready(), 1.3, walkers=1)["state"], "NORMAL")
    def test_asynchronous_world(self): self.assert_fault("SIMULATION_SETTINGS_CHANGED",synchronous_mode=False,fixed_delta_seconds=0.0)
    def test_wrong_timestep(self): self.assert_fault("SIMULATION_SETTINGS_CHANGED",fixed_delta_seconds=0.1)
    def test_multiple_ego(self): self.assert_fault("EGO_COUNT_INVALID",ego_count=2)
    def test_world_reloaded(self): self.assert_fault("WORLD_OR_EGO_CHANGED",world_id=3)
    def test_ego_replaced(self): self.assert_fault("WORLD_OR_EGO_CHANGED",ego_id=9)

    def test_corner_allowed_only_on_whitelist(self):
        c=config(); p=ODDPolicy(c,"corner",0)
        p.localized=True; p.mode=dict(autonomous=False, stopped=True, control_enabled=True)
        for i in range(13): s=feed(p,i/10,x=380,y=20,road_id=11,lane_id=-1,is_junction=True)
        self.assertEqual(s["state"],"NORMAL")
        s=feed(p,1.3,x=380,y=20,road_id=99,lane_id=-1,is_junction=True)
        self.assertIn("ROAD_LANE_NOT_ALLOWED",s["latched_reasons"])

    def test_delayed_sensor_warn_then_stop(self):
        p=ready()
        for i in range(13,22): s=feed(p,i/10,skip=("lidar",))
        self.assertEqual(s["state"],"DEGRADED")
        for i in range(22,34): s=feed(p,i/10,skip=("lidar",))
        self.assertIn("LIDAR_STALE",s["latched_reasons"])

    def test_repeated_stamps_do_not_refresh_progress(self):
        p=ready()
        for i in range(13,35):
            t=i/10; p.feed("lidar",11.2,t,ros_stamp=11.2)
            s=feed(p,t,skip=("lidar",))
        self.assertIn("LIDAR_STALE",s["latched_reasons"])

    def test_ros_clock_frozen_while_receiving(self):
        p=ready()
        for i in range(13,35):
            t=i/10; p.feed("clock",11.2,t); s=feed(p,t,skip=("clock",))
        self.assertIn("CLOCK_STALE",s["latched_reasons"])

    def test_frozen_world_does_not_confirm_stop(self):
        p=ready()
        for i in range(13,50):
            t=i/10; s=feed(p,t,frame=124,sim_time=1001.2,speed_mps=0)
        self.assertIn("WORLD_STALE",s["latched_reasons"]); self.assertFalse(s["stop_confirmed"])

    def test_clock_reversal_requires_new_session(self):
        p=ready(); p.feed("clock",1.0,1.3); s=feed(p,1.3,skip=("clock",))
        self.assertIn("CLOCK_TIME_REVERSED",s["latched_reasons"])

    def test_bad_sensor_payload(self):
        p=ready(); p.feed("lidar",11.3,1.3,ros_stamp=11.3,valid=False)
        self.assertIn("LIDAR_INVALID",feed(p,1.3,skip=("lidar",))["latched_reasons"])

    def test_ros_age_checked_without_carla_epoch_mixing(self):
        p=ready(); self.assertEqual(p.evaluate(1.2)["state"],"NORMAL")
        p.feed("lidar",11.3,1.3,ros_stamp=9999.0)
        self.assertIn("LIDAR_STAMP_INVALID",feed(p,1.3,skip=("lidar",))["latched_reasons"])

    def test_persistent_speed_warning_escalates(self):
        p=ready()
        for i in range(13,46): s=feed(p,i/10,speed_mps=6)
        self.assertIn("DEGRADED_TIMEOUT",s["latched_reasons"])

    def test_warning_recovery_has_hysteresis(self):
        p=ready(); self.assertEqual(feed(p,1.3,speed_mps=6)["state"],"DEGRADED")
        self.assertEqual(feed(p,1.4)["state"],"DEGRADED")
        for i in range(15,26): s=feed(p,i/10)
        self.assertEqual(s["state"],"NORMAL")

    def test_latch_does_not_auto_clear_after_weather_recovers(self):
        p=ready(); feed(p,1.3,precipitation=100)
        for i in range(14,30): s=feed(p,i/10)
        self.assertTrue(s["stop_required"]); self.assertFalse(s["admission_allowed"])

    def test_stop_confirmation_requires_physical_standstill(self):
        p=ready(); feed(p,1.3,precipitation=100)
        self.assertFalse(feed(p,1.4,speed_mps=2)["stop_confirmed"])
        for i in range(15,28): s=feed(p,i/10,speed_mps=0)
        self.assertEqual(s["state"],"STOP_CONFIRMED")

    def test_stop_mode_alone_is_insufficient(self):
        p=ready(); feed(p,1.3,precipitation=100)
        for i in range(14,40): s=feed(p,i/10,speed_mps=1)
        self.assertFalse(s["stop_confirmed"])

    def test_zero_speed_without_stop_mode_is_insufficient(self):
        p=ready(); p.mode.update(stopped=False,autonomous=True)
        for i in range(13,40): s=feed(p,i/10,speed_mps=0,precipitation=100)
        self.assertFalse(s["stop_confirmed"])

    def test_reset_refused_while_moving(self):
        p=ready(); feed(p,1.3,precipitation=10)
        for i in range(14,30): feed(p,i/10)
        self.assertFalse(p.reset(2.9)[0])

    def test_reset_after_health_and_standstill_never_engages(self):
        p=ready(); feed(p,1.3,precipitation=10)
        for i in range(14,30): feed(p,i/10,speed_mps=0)
        self.assertTrue(p.reset(2.9)[0]); self.assertFalse(p.mode["autonomous"])
        self.assertFalse(p.evaluate(2.9)["stop_required"])

    def test_trajectory_only_required_when_autonomous(self):
        p=ready(); del p.streams["trajectory"]
        self.assertEqual(p.evaluate(1.2)["state"],"NORMAL")
        p.mode.update(autonomous=True,stopped=False)
        self.assertIn("TRAJECTORY_MISSING",p.evaluate(1.3)["latched_reasons"])

    def test_malformed_world_json_is_safe_to_log(self):
        p=ready(); s=feed(p,1.3,speed_mps=math.nan)
        self.assertIn("WORLD_INVALID",s["latched_reasons"])
        json.dumps(s,allow_nan=False)

    def test_localization_state_invalid(self):
        p=ready(); p.localized=False
        self.assertIn("LOCALIZATION_NOT_INITIALIZED",feed(p,1.3)["latched_reasons"])

    def test_wall_clock_regression_rejected(self):
        p=ready()
        with self.assertRaises(ValueError): p.evaluate(0)


class GateTests(unittest.TestCase):
    def valid(self): return ready().evaluate(1.2)
    def test_valid_status(self): require_status(self.valid(),1.2,1.3,"short",1,admission=True)
    def test_stale(self):
        with self.assertRaises(RuntimeError): require_status(self.valid(),1,3,"short",1,admission=False)
    def test_missing(self):
        with self.assertRaises(RuntimeError): require_status(None,None,3,"short",1,admission=False)
    def test_wrong_profile(self):
        with self.assertRaises(RuntimeError): require_status(self.valid(),1.2,1.3,"corner",1,admission=True)
    def test_string_boolean_not_accepted(self):
        s=self.valid(); s["admission_allowed"]="true"
        with self.assertRaises(RuntimeError): require_status(s,1.2,1.3,"short",1,admission=True)
    def test_latch_denies_motion(self):
        s=self.valid(); s["stop_required"]=True
        with self.assertRaises(RuntimeError): require_status(s,1.2,1.3,"short",1,admission=False)
    def test_degraded_is_not_admission_ready(self):
        s=self.valid(); s.update(state="DEGRADED",admission_allowed=False)
        with self.assertRaises(RuntimeError): require_status(s,1.2,1.3,"short",1,admission=True)
        require_status(s,1.2,1.3,"short",1,admission=False)


class PassiveObserverTests(unittest.TestCase):
    def test_offroad_is_not_snapped_to_lane(self):
        flags=[]
        class Actors:
            def filter(self,pattern):
                return [NS(id=7,is_alive=True,attributes={"role_name":"ego_vehicle"})] if pattern=="vehicle.*" else []
        actor_snap=NS(get_transform=lambda:NS(location=NS(x=240.,y=2.),rotation=NS(yaw=0.)),
                      get_velocity=lambda:NS(x=0.,y=0.,z=0.))
        snapshot=NS(frame=10,timestamp=NS(elapsed_seconds=100.),find=lambda _id:actor_snap)
        weather=NS(sun_altitude_angle=45.,cloudiness=5.,precipitation=0.,wetness=0.,fog_density=0.)
        world_obj=NS(id=1,get_snapshot=lambda:snapshot,get_actors=Actors,
                     get_weather=lambda:weather,get_settings=lambda:NS(synchronous_mode=True,fixed_delta_seconds=.05))
        def waypoint(location,**kw): flags.append(kw); return None
        map_obj=NS(name="Town01",get_waypoint=waypoint)
        record=sample_world(world_obj,map_obj,"ego_vehicle",NS(LaneType=NS(Driving=1)))
        self.assertFalse(record["on_driving_lane"])
        self.assertIs(flags[0]["project_to_road"],False)

    def test_observer_has_no_actuation_or_tick_calls(self):
        import ast
        tree=ast.parse((ROOT/"src/odd_monitor/carla_observer.py").read_text())
        called={n.func.attr for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute)}
        forbidden={"tick","apply_settings","apply_control","set_autopilot","set_weather","load_world","spawn_actor","set_transform"}
        self.assertFalse(called & forbidden)


if __name__ == "__main__": unittest.main()

class NoRenderingPolicyTests(unittest.TestCase):
    def test_camera_free_profile_still_requires_lidar(self):
        p=ODDPolicy(config(),'short',0.,camera_required=False)
        p.localized=True;p.mode=dict(autonomous=False,stopped=True,control_enabled=True,transition=False)
        for i in range(13):s=feed(p,i/10,skip=('camera',))
        self.assertEqual(s['state'],'NORMAL',s)
        for i in range(13,80):s=feed(p,i/10,skip=('camera','lidar'))
        self.assertNotEqual(s['state'],'NORMAL')
        self.assertTrue(any('LIDAR' in str(r) for r in s['reasons']))
    def test_gui_still_requires_camera(self):
        p=ODDPolicy(config(),'short',0.)
        p.localized=True;p.mode=dict(autonomous=False,stopped=True,control_enabled=True,transition=False)
        for i in range(30):s=feed(p,i/10,skip=('camera',))
        self.assertNotEqual(s['state'],'NORMAL')
