"""Fail-closed ODD/health policy for the Town01 baseline.

Time is explicitly injected for deterministic tests. Watchdogs use monotonic wall
seconds; message ages use ROS time; standstill duration uses advancing CARLA time.
CARLA and ROS epochs are intentionally never subtracted from one another.
No vehicle controls or ROS imports are allowed in this module.
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
from dataclasses import dataclass
from typing import Any

BASE_STREAMS = ("clock", "world", "lidar", "camera", "gnss", "imu", "odom", "velocity")
SCHEMA = {
    "carla": {"host", "port", "rpc_timeout_s", "poll_period_s", "ego_role", "map_name",
              "synchronous_mode", "fixed_delta_seconds"},
    "weather": {"min_sun_altitude_deg", "max_cloudiness", "max_precipitation",
                "max_wetness", "max_fog_density"},
    "motion": {"target_speed_mps", "warning_speed_mps", "maximum_speed_mps",
               "warning_lateral_error_m", "maximum_lateral_error_m",
               "maximum_heading_error_deg", "stopped_speed_mps", "stop_hold_sim_s"},
    "health": {"warning_wall_s", "failure_wall_s", "maximum_ros_stamp_age_s",
               "maximum_future_stamp_s", "healthy_hold_wall_s", "degraded_max_wall_s",
               "status_period_wall_s", "status_timeout_wall_s", "stop_retry_wall_s",
               "service_timeout_wall_s"},
}
PROFILE_KEYS = {"allowed_road_lanes", "allow_junction", "bounds_xy_m",
                "max_other_vehicles"}


def finite(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def validate_config(config: dict) -> dict:
    """Reject missing, misspelled, non-finite and contradictory policy values."""
    root = {"schema_version", "policy_id", "profiles", *SCHEMA}
    if not isinstance(config, dict) or set(config) != root:
        raise ValueError("ODD root keys must be exactly: " + ", ".join(sorted(root)))
    if type(config["schema_version"]) is not int or config["schema_version"] != 1:
        raise ValueError("Unsupported ODD schema_version")
    if not isinstance(config["policy_id"], str) or not config["policy_id"].strip():
        raise ValueError("policy_id must be a nonempty string")
    for section, keys in SCHEMA.items():
        if not isinstance(config[section], dict) or set(config[section]) != keys:
            raise ValueError(f"Invalid or missing keys in {section}")
        for key, value in config[section].items():
            if key in {"host", "ego_role", "map_name"}:
                if not isinstance(value, str) or not value.strip():
                    raise ValueError(f"{section}.{key} must be nonempty text")
            elif key == "synchronous_mode":
                if value is not True:
                    raise ValueError("This policy requires synchronous_mode=true")
            elif not finite(value) or value < 0:
                raise ValueError(f"{section}.{key} must be finite and nonnegative")
    c, w, m, h = (config[k] for k in ("carla", "weather", "motion", "health"))
    if type(c["port"]) is not int or not 1 <= c["port"] <= 65535:
        raise ValueError("Invalid CARLA port")
    if min(c["rpc_timeout_s"], c["poll_period_s"], c["fixed_delta_seconds"]) <= 0:
        raise ValueError("CARLA periods must be positive")
    if not (0 < m["stopped_speed_mps"] < m["target_speed_mps"] < m["warning_speed_mps"] < m["maximum_speed_mps"]):
        raise ValueError("Require stopped < target < warning < maximum speed")
    if not (0 < m["warning_lateral_error_m"] < m["maximum_lateral_error_m"]):
        raise ValueError("Invalid lateral-error thresholds")
    if not (0 < m["maximum_heading_error_deg"] <= 180) or m["stop_hold_sim_s"] <= 0:
        raise ValueError("Invalid heading/stop thresholds")
    if any(v <= 0 for v in h.values()) or not h["warning_wall_s"] < h["failure_wall_s"]:
        raise ValueError("Invalid health timeouts")
    if not h["status_period_wall_s"] < h["status_timeout_wall_s"]:
        raise ValueError("Status watchdog must exceed publish period")
    if c["poll_period_s"] >= h["warning_wall_s"]:
        raise ValueError("CARLA poll period must be below watchdog warning")
    if not 0 < w["min_sun_altitude_deg"] <= 90 or any(
        not 0 <= v <= 100 for k, v in w.items() if k != "min_sun_altitude_deg"
    ):
        raise ValueError("Invalid weather bounds")
    if not isinstance(config["profiles"], dict) or not config["profiles"]:
        raise ValueError("At least one named profile is required")
    for name, p in config["profiles"].items():
        if not isinstance(name, str) or not name or not isinstance(p, dict) or set(p) != PROFILE_KEYS:
            raise ValueError("Invalid profile keys")
        lanes = p["allowed_road_lanes"]
        if not isinstance(lanes, list) or not lanes or any(
            not isinstance(pair, list) or len(pair) != 2 or
            any(type(v) is not int for v in pair) or pair[1] == 0 for pair in lanes
        ):
            raise ValueError("allowed_road_lanes must be nonempty [road_id,lane_id] pairs")
        b = p["bounds_xy_m"]
        if not isinstance(b, list) or len(b) != 4 or not all(finite(v) for v in b) or not (b[0] < b[1] and b[2] < b[3]):
            raise ValueError("Invalid CARLA geographic bounds")
        if type(p["allow_junction"]) is not bool:
            raise ValueError("allow_junction must be boolean")
        for key in ("max_other_vehicles",):
            if type(p[key]) is not int or p[key] < 0:
                raise ValueError("Actor limits must be nonnegative integers")
    return copy.deepcopy(config)


@dataclass
class Stream:
    received: float
    progress: float
    token: float
    ros_stamp: float | None
    valid: bool
    detail: str = ""


class ODDPolicy:
    def __init__(self, config: dict, profile: str, now: float, *, camera_required: bool = True):
        self.config = validate_config(config)
        if profile not in self.config["profiles"]:
            raise ValueError(f"Unknown ODD profile: {profile}")
        self.camera_required = camera_required
        self.base_streams = tuple(n for n in BASE_STREAMS if camera_required or n != "camera")
        self.profile = profile
        self.config_hash = hashlib.sha256(json.dumps(self.config, sort_keys=True).encode()).hexdigest()
        self.streams: dict[str, Stream] = {}
        self.world: dict | None = None
        self.world_identity = None
        self.identity_faults: set[str] = set()
        self.ros_time: float | None = None
        self.mode: dict | None = None
        self.localized: bool | None = None
        self.armed = False
        self.latched: set[str] = set()
        self.healthy_since: float | None = None
        self.degraded_since: float | None = None
        self.stationary_since_sim: float | None = None
        self.previous_stopped_frame: int | None = None
        self.last_now = now
        self.last_reasons: list[dict] = []

    def feed(self, name: str, token: float, now: float, *, ros_stamp: float | None = None,
             valid: bool = True, detail: str = "") -> None:
        if name not in {*BASE_STREAMS, "trajectory"}:
            raise ValueError("Unknown monitored stream: " + name)
        old = self.streams.get(name)
        token_valid = finite(token) and token >= 0
        stamp_valid = ros_stamp is None or (finite(ros_stamp) and ros_stamp >= 0)
        if not token_valid:
            token = old.token if old else 0.0
        if old and token_valid and token < old.token:
            self.identity_faults.add(name.upper() + "_TIME_REVERSED")
        advanced = old is None or token > old.token
        self.streams[name] = Stream(now, now if advanced else old.progress, token,
                                    ros_stamp, bool(valid and token_valid and stamp_valid), detail)
        if name == "clock" and token_valid:
            self.ros_time = float(token)

    def set_world(self, record: dict, now: float) -> None:
        """record comes from one passive CARLA sample; malformed samples fail closed."""
        self.world = dict(record)
        try:
            required = {"world_id", "ego_id", "frame", "sim_time", "map_name", "ego_count",
                        "x", "y", "speed_mps", "on_driving_lane", "road_id", "lane_id",
                        "is_junction", "lateral_error_m", "heading_error_deg", "sun_altitude_deg",
                        "cloudiness", "precipitation", "wetness", "fog_density", "other_vehicles",
                        "walkers", "synchronous_mode", "fixed_delta_seconds"}
            if not required <= set(record) or record.get("error"):
                raise ValueError(record.get("error", "Missing world fields"))
            for k in required - {"map_name", "on_driving_lane", "is_junction", "synchronous_mode"}:
                if not finite(record[k]):
                    raise ValueError(f"Invalid world value: {k}")
            for k in ("on_driving_lane", "is_junction", "synchronous_mode"):
                if type(record[k]) is not bool:
                    raise ValueError(f"Invalid boolean: {k}")
            for k in ("ego_count", "other_vehicles", "walkers", "frame", "world_id", "ego_id", "road_id", "lane_id"):
                if type(record[k]) is not int:
                    raise ValueError(f"Expected integer: {k}")
            if min(record[k] for k in ("speed_mps", "sim_time", "ego_count", "other_vehicles", "walkers")) < 0:
                raise ValueError("Negative speed/time/actor count")
            if not isinstance(record["map_name"], str):
                raise ValueError("Invalid map name")
            identity = (record["world_id"], record["ego_id"])
            if self.world_identity is None:
                self.world_identity = identity
            elif identity != self.world_identity:
                self.identity_faults.add("WORLD_OR_EGO_CHANGED")
            previous = self.streams.get("world")
            if previous and record["sim_time"] < getattr(self, "_last_sim_time", record["sim_time"]):
                self.identity_faults.add("CARLA_TIME_REVERSED")
            self._last_sim_time = record["sim_time"]
            self.feed("world", record["frame"], now)
        except (KeyError, ValueError, TypeError) as exc:
            self.feed("world", self.streams["world"].token if "world" in self.streams else 0,
                      now, valid=False, detail=str(exc))

    def _reasons(self, now: float) -> list[dict]:
        result: list[dict] = []
        def add(code: str, group: str, level: str, detail: str = ""):
            result.append(dict(code=code, group=group, severity=level, detail=detail))
        h = self.config["health"]
        autonomous = bool(self.mode and self.mode.get("autonomous"))
        names = (*self.base_streams, *(("trajectory",) if autonomous else ()))
        for name in names:
            stream = self.streams.get(name)
            if stream is None:
                add(name.upper() + "_MISSING", "health", "STOP")
                continue
            if not stream.valid:
                add(name.upper() + "_INVALID", "health", "STOP", stream.detail)
            age = max(now - stream.received, now - stream.progress)
            if age >= h["failure_wall_s"]:
                add(name.upper() + "_STALE", "health", "STOP", f"watchdog_age_wall_s={age:.3f}")
            elif age >= h["warning_wall_s"]:
                add(name.upper() + "_DELAYED", "health", "WARN", f"watchdog_age_wall_s={age:.3f}")
            if name not in ("clock", "world") and stream.ros_stamp is not None and finite(stream.ros_stamp) and self.ros_time is not None:
                age_ros = self.ros_time - stream.ros_stamp
                if age_ros > h["maximum_ros_stamp_age_s"] or age_ros < -h["maximum_future_stamp_s"]:
                    add(name.upper() + "_STAMP_INVALID", "health", "STOP", f"age_ros_s={age_ros:.3f}")
        for code in sorted(self.identity_faults):
            add(code, "health", "STOP", "Session/clock identity changed; restart the test session")
        if self.localized is not True:
            add("LOCALIZATION_NOT_INITIALIZED", "health", "STOP")
        if self.mode is None:
            add("OPERATION_MODE_UNKNOWN", "health", "STOP")
        elif not autonomous and not self.mode.get("stopped"):
            add("OPERATION_MODE_UNSUPPORTED", "health", "STOP")
        elif autonomous and not self.mode.get("control_enabled"):
            add("AUTOWARE_CONTROL_DISABLED", "health", "STOP")
        wstream = self.streams.get("world")
        if not self.world or not wstream or not wstream.valid:
            return result
        w, p, m, weather = self.world, self.config["profiles"][self.profile], self.config["motion"], self.config["weather"]
        if w["map_name"].split("/")[-1] != self.config["carla"]["map_name"]:
            add("WRONG_MAP", "odd", "STOP")
        if w["ego_count"] != 1:
            add("EGO_COUNT_INVALID", "health", "STOP")
        if not w["synchronous_mode"] or abs(w["fixed_delta_seconds"] - self.config["carla"]["fixed_delta_seconds"]) > 1e-6:
            add("SIMULATION_SETTINGS_CHANGED", "health", "STOP")
        from .weather import weather_reasons
        result.extend(weather_reasons(w, weather))
        b = p["bounds_xy_m"]
        if not (b[0] <= w["x"] <= b[1] and b[2] <= w["y"] <= b[3]):
            add("OUTSIDE_GEOGRAPHIC_BOUNDS", "odd", "STOP")
        if not w["on_driving_lane"]:
            add("OFF_DRIVING_LANE", "odd", "STOP")
        if [w["road_id"], w["lane_id"]] not in p["allowed_road_lanes"]:
            add("ROAD_LANE_NOT_ALLOWED", "odd", "STOP")
        if w["is_junction"] and not p["allow_junction"]:
            add("JUNCTION_NOT_ALLOWED", "odd", "STOP")
        if abs(w["heading_error_deg"]) > m["maximum_heading_error_deg"]:
            add("HEADING_NOT_ALLOWED", "odd", "STOP")
        if abs(w["lateral_error_m"]) >= m["maximum_lateral_error_m"]:
            add("LANE_OFFSET_EXCEEDED", "odd", "STOP")
        elif abs(w["lateral_error_m"]) >= m["warning_lateral_error_m"]:
            add("LANE_OFFSET_WARNING", "odd", "WARN")
        if w["speed_mps"] > m["maximum_speed_mps"] + 1e-6:
            add("ODD_SPEED_EXCEEDED", "odd", "STOP")
        elif w["speed_mps"] > m["warning_speed_mps"]:
            add("SPEED_ABOVE_TARGET", "odd", "WARN")
        if w["other_vehicles"] > p["max_other_vehicles"]:
            add("UNSUPPORTED_TRAFFIC", "odd", "STOP", "Other CARLA vehicles exceed this baseline profile")
        return result

    def _stopped(self, now: float) -> bool:
        """A frozen zero-speed snapshot is never proof of a completed stop."""
        h, m, w = self.config["health"], self.config["motion"], self.world
        mode_ok = bool(self.mode and self.mode.get("stopped") and self.mode.get("control_enabled") and not self.mode.get("transition"))
        fresh = all(n in self.streams and self.streams[n].valid and
                    max(now-self.streams[n].received, now-self.streams[n].progress) < h["warning_wall_s"]
                    for n in ("world", "clock", "velocity"))
        if not (w and fresh and mode_ok and w.get("speed_mps", math.inf) <= m["stopped_speed_mps"]):
            self.stationary_since_sim = None
            self.previous_stopped_frame = None
            return False
        if w["frame"] != self.previous_stopped_frame:
            self.previous_stopped_frame = w["frame"]
            if self.stationary_since_sim is None:
                self.stationary_since_sim = w["sim_time"]
        return self.stationary_since_sim is not None and w["sim_time"]-self.stationary_since_sim >= m["stop_hold_sim_s"]

    def evaluate(self, now: float) -> dict:
        if not finite(now) or now < self.last_now:
            raise ValueError("Monotonic evaluation time cannot move backwards")
        self.last_now = now
        reasons = self._reasons(now)
        h = self.config["health"]
        hard = [r["code"] for r in reasons if r["severity"] == "STOP"]
        warn = any(r["severity"] == "WARN" for r in reasons)
        if reasons:
            self.healthy_since = None
        elif self.healthy_since is None:
            self.healthy_since = now
        healthy = self.healthy_since is not None and now-self.healthy_since >= h["healthy_hold_wall_s"]
        if healthy or (self.mode and self.mode.get("autonomous")):
            self.armed = True
        if warn and not hard and self.armed:
            if self.degraded_since is None:
                self.degraded_since = now
            if now-self.degraded_since >= h["degraded_max_wall_s"]:
                hard.append("DEGRADED_TIMEOUT")
                reasons.append(dict(code="DEGRADED_TIMEOUT", group="health", severity="STOP", detail="Persistent warning"))
        else:
            self.degraded_since = None
        if hard and self.armed:
            self.latched.update(hard)
        stopped = self._stopped(now)
        if self.latched:
            state = "STOP_CONFIRMED" if stopped else "STOP_REQUIRED"
        elif not self.armed or hard:
            state = "NOT_READY"
        elif warn or not healthy:
            state = "DEGRADED"
        else:
            state = "NORMAL"
        self.last_reasons = reasons
        return dict(schema_version=1, policy_id=self.config["policy_id"], config_sha256=self.config_hash,
                    profile=self.profile, camera_required=self.camera_required, state=state, admission_allowed=state == "NORMAL",
                    continue_allowed=state in ("NORMAL", "DEGRADED"), stop_required=bool(self.latched),
                    stop_confirmed=bool(self.latched and stopped), reasons=reasons,
                    latched_reasons=sorted(self.latched), ros_time=self.ros_time,
                    carla_sim_time=self.world.get("sim_time") if self.world and finite(self.world.get("sim_time")) else None,
                    frame=self.world.get("frame") if self.world and finite(self.world.get("frame")) else None,
                    speed_mps=self.world.get("speed_mps") if self.world and finite(self.world.get("speed_mps")) else None,
                    observed_odd_status="OUTSIDE" if any(r["group"] == "odd" and r["severity"] == "STOP" for r in reasons)
                    else ("UNKNOWN" if any(r["group"] == "health" for r in reasons) else "WITHIN_CHECKED_CONDITIONS"),
                    world_observation={k: (v if not isinstance(v, float) or math.isfinite(v) else None)
                                       for k, v in (self.world or {}).items()},
                    stream_watchdogs={k: dict(receive_age_wall_s=round(now-v.received, 4),
                                             progress_age_wall_s=round(now-v.progress, 4), valid=v.valid)
                                      for k, v in self.streams.items()},
                    release_validation="CURRENT_SESSION_EVIDENCE_REQUIRED")

    def reset(self, now: float) -> tuple[bool, str]:
        self.evaluate(now)
        h = self.config["health"]
        if self.last_reasons or self.healthy_since is None or now-self.healthy_since < h["healthy_hold_wall_s"]:
            return False, "Current inputs are not continuously healthy; session changes require restart"
        if not self._stopped(now):
            return False, "Need STOP mode and fresh advancing standstill observations"
        self.latched.clear()
        self.degraded_since = None
        return True, "Latch cleared; autonomous mode is NOT re-enabled"
