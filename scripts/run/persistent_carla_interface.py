#!/usr/bin/env python3
"""Run the installed CARLA interface with a restart-stable simulation clock.

The upstream interface starts its process-local GameTime at zero.  That is fine
for a new Autoware session, but restarting only the bridge makes /clock and all
sensor header stamps jump backwards while the CARLA world itself keeps running.
This opt-in entry point uses CARLA's monotonic world elapsed time instead.  It
does not tick CARLA outside the interface, spawn anything itself, or alter the
installed package on disk.
"""

from __future__ import annotations

import array
from copy import copy
import datetime
import math
import os
import threading
import time

from autoware_carla_interface.modules.carla_data_provider import GameTime
from autoware_carla_interface.carla_ros import carla_ros2_interface
from autoware_carla_interface.modules.carla_wrapper import SensorWrapper
import numpy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from carla_lidar_mapping import apply_optional_lidar_attributes


_upstream_configure_lidar_attributes = SensorWrapper._configure_lidar_attributes


def _configure_lidar_attributes_with_explicit_mapping(self, blueprint, sensor_spec):
    _upstream_configure_lidar_attributes(self, blueprint, sensor_spec)
    apply_optional_lidar_attributes(blueprint, sensor_spec)


# Project-owned bridge entrypoint patch. Baseline mappings omit this optional
# key and retain upstream defaults; reviewed candidates may specify it.
SensorWrapper._configure_lidar_attributes = _configure_lidar_attributes_with_explicit_mapping

_upstream_configure_camera_attributes = SensorWrapper._configure_camera_attributes


def _configure_camera_attributes_with_tick(self, blueprint, sensor_spec):
    _upstream_configure_camera_attributes(self, blueprint, sensor_spec)
    if "sensor_tick" in sensor_spec:
        blueprint.set_attribute("sensor_tick", str(sensor_spec["sensor_tick"]))


SensorWrapper._configure_camera_attributes = _configure_camera_attributes_with_tick

_CLOUD_DTYPE = numpy.dtype(
    [("x", "f4"), ("y", "f4"), ("z", "f4"), ("intensity", "u1"), ("return_type", "u1"), ("channel", "u2")]
)
_CLOUD_FIELDS = [
    PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name="intensity", offset=12, datatype=PointField.UINT8, count=1),
    PointField(name="return_type", offset=13, datatype=PointField.UINT8, count=1),
    PointField(name="channel", offset=14, datatype=PointField.UINT16, count=1),
]


def _publish_lidar_fast(self, measurement, id_, timestamp=None):
    """Publish the same cloud as upstream, without its per-call Python copy.

    Upstream create_cloud held the GIL for over 100 ms on a 128-beam scan, which
    stalled the tick loop and halved simulation speed. Optional roi_* sensor
    parameters drop points the driving stack does not need (far building walls,
    everything well above the road) before any downstream node pays for them.
    Coordinates are in the LiDAR frame, so the height limit grows with range to
    keep the road surface and vehicles on an uphill.
    """
    config = self.sensor_registry.get_sensor(id_)
    publisher = self.pub_lidar.get(id_)
    if not config or publisher is None or publisher.get_subscription_count() == 0:
        return
    raw = numpy.frombuffer(measurement.raw_data, dtype=numpy.float32).reshape(-1, 4)
    parameters = config.parameters
    channels = int(parameters.get("channels", 32))
    rings = numpy.repeat(
        numpy.arange(channels, dtype=numpy.uint16),
        [measurement.get_point_count(i) for i in range(channels)],
    )
    if "roi_x_max" in parameters:
        x, y, z = raw[:, 0], raw[:, 1], raw[:, 2]
        keep = (
            (x > float(parameters["roi_x_min"])) & (x < float(parameters["roi_x_max"]))
            & (numpy.abs(y) < float(parameters["roi_y_abs"]))
            & (z < float(parameters["roi_z_max"])
               + float(parameters["roi_z_slope"]) * numpy.hypot(x, y))
        )
        raw, rings = raw[keep], rings[keep]
    points = numpy.zeros(len(raw), dtype=_CLOUD_DTYPE)
    points["x"], points["y"], points["z"] = raw[:, 0], -raw[:, 1], raw[:, 2]
    points["intensity"] = numpy.clip(raw[:, 3], 0, 1) * 255
    points["channel"] = rings
    message = PointCloud2()
    message.header = self.get_msg_header(
        frame_id=config.frame_id or "base_link", timestamp=timestamp
    )
    message.height, message.width = 1, len(points)
    message.fields = _CLOUD_FIELDS
    message.is_dense = True
    message.point_step = _CLOUD_DTYPE.itemsize
    message.row_step = message.point_step * len(points)
    data = array.array("B")
    data.frombytes(points.tobytes())
    message.data = data
    publisher.publish(message)


carla_ros2_interface.lidar = _publish_lidar_fast


def on_carla_tick_absolute(timestamp) -> None:
    """Keep bridge time continuous across process restarts in one CARLA world."""
    if GameTime._last_frame < timestamp.frame:  # pylint: disable=protected-access
        GameTime._current_game_time = timestamp.elapsed_seconds  # pylint: disable=protected-access
        GameTime._last_frame = timestamp.frame  # pylint: disable=protected-access
        GameTime._platform_timestamp = datetime.datetime.now()  # pylint: disable=protected-access
        GameTime._init = True  # pylint: disable=protected-access
        GameTime._carla_time = timestamp.elapsed_seconds  # pylint: disable=protected-access


GameTime.on_carla_tick = staticmethod(on_carla_tick_absolute)


def initialize_clock_without_zero(self) -> None:
    """Create /clock without publishing a process-local zero sample.

    The first real CARLA tick publishes the world's absolute elapsed time.  A
    transient zero sample is enough to trigger ROS time-jump callbacks even
    when every subsequent tick is monotonic.
    """
    self.clock_publisher = self.ros2_node.create_publisher(Clock, "/clock", 10)


carla_ros2_interface._initialize_clock_publisher = initialize_clock_without_zero

# Some CARLA actors place their origin away from the axle midpoint. Keep the
# sensor kit's base_link at the measured rear axle without modifying the
# installed bridge or pretending the measured wheelbase has another value.
rear_axle_offset = os.environ.get("CARLA_EGO_REAR_AXLE_OFFSET_M", "")
if rear_axle_offset:
    import carla
    from autoware_carla_interface.modules.coordinate_transformer import CoordinateTransformer

    offset_m = float(rear_axle_offset)
    if not 0.5 <= offset_m <= 3.0:
        raise ValueError("Invalid rear-axle-to-actor-origin offset")

    def rear_axle_to_actor_origin(x, y, z, wheelbase=2.850):
        del wheelbase
        return carla.Location(x=x - offset_m, y=y, z=z)

    CoordinateTransformer.carla_base_link_to_vehicle_center_location = staticmethod(
        rear_axle_to_actor_origin
    )
    print(f"[SENSOR FRAME] measured rear axle offset={offset_m:.5f}m", flush=True)


# Keep the final Control command associated with the actuation command that
# Raw Vehicle Command Converter produced from it.  Force braking must not
# infer deceleration from the normalized brake pedal alone: at low requested
# deceleration that mapping can apply several m/s^2 and stop short. The exact
# stamp key also makes callback arrival order irrelevant; a missing pair leaves
# the established pedal-based add_force mapping in use while moving. Only the
# existing low-speed/HOLD handoff uses CARLA's native brake.
_upstream_interface_init = carla_ros2_interface.__init__
_upstream_control_callback = carla_ros2_interface.control_callback


def _stamp_key(stamp):
    return int(stamp.sec), int(stamp.nanosec)


def _cache_control_reference(self, message):
    stamp = _stamp_key(message.stamp)
    longitudinal = message.longitudinal
    reference = {
        "target_speed": float(longitudinal.velocity),
        "target_acceleration": (
            float(longitudinal.acceleration)
            # Autoware's PID controller fills acceleration but never sets this flag.
            # Trusting the flag fell back to the pedal curve: 5 m/s^2 for a 1.7 request.
            if longitudinal.is_defined_acceleration
            or (math.isfinite(longitudinal.acceleration) and longitudinal.acceleration != 0.0)
            else None
        ),
    }
    with self._force_reference_lock:
        self._force_control_references[stamp] = reference
        # Keep a small bounded history for DDS callbacks delivered out of
        # order without allowing stale references to accumulate indefinitely.
        while len(self._force_control_references) > 64:
            self._force_control_references.pop(next(iter(self._force_control_references)))


def _capture_actuation_stamp(self, message):
    actuation = message
    # This option requires convert_steer_cmd=false in the raw converter.
    # Its steer_cmd is then a tyre angle in rad, while CARLA expects [-1, 1].
    if os.environ.get("TOWN03_CROWN_STEER_RADIANS") == "1":
        with self._state_lock:
            actor = self.ego_actor
            physics = self.physics_control
            if actor and actor.type_id == "vehicle.ford.crown" and physics:
                limits = [
                    wheel.max_steer_angle
                    for wheel in physics.wheels
                    if wheel.max_steer_angle > 0.0
                ]
                if limits:
                    limit_rad = math.radians(min(limits))
                    requested = message.actuation.steer_cmd
                    if math.isfinite(limit_rad) and math.isfinite(requested):
                        actuation = copy(message)
                        actuation.actuation = copy(message.actuation)
                        actuation.actuation.steer_cmd = max(-1.0, min(1.0, requested / limit_rad))
    _upstream_control_callback(self, actuation)
    with self._state_lock:
        self._force_actuation_stamp = _stamp_key(message.header.stamp)
        self._force_actuation_control = self.current_control


def _force_reference_for_actuation(self, command):
    with self._state_lock:
        final_control = getattr(self, "_force_final_control", None)
        final_stamp = getattr(self, "_force_final_stamp", None)
        if command is final_control and final_stamp is not None:
            stamp = final_stamp
        elif command is self._force_actuation_control:
            stamp = self._force_actuation_stamp
        else:
            return None
    if stamp is None:
        return None
    with self._force_reference_lock:
        return self._force_control_references.get(stamp)


def _initialize_interface_with_control_reference(self):
    # Initialize metadata before upstream subscriptions can dispatch callbacks.
    self._force_reference_lock = threading.Lock()
    self._force_control_references = {}
    self._force_actuation_stamp = None
    self._force_actuation_control = None
    _upstream_interface_init(self)
    from autoware_control_msgs.msg import Control

    self._force_control_reference_subscription = self.ros2_node.create_subscription(
        Control,
        "/control/command/control_cmd",
        lambda message: _cache_control_reference(self, message),
        10,
    )


carla_ros2_interface.__init__ = _initialize_interface_with_control_reference
carla_ros2_interface.control_callback = _capture_actuation_stamp
carla_ros2_interface.force_reference_for_actuation = _force_reference_for_actuation

from bridge_spawn_hold import install as install_spawn_hold
from autoware_carla_interface.modules.carla_data_provider import CarlaDataProvider

install_spawn_hold(carla_ros2_interface, CarlaDataProvider)

if os.environ.get("INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS") == "1":
    from autoware_carla_interface.modules.carla_utils import carla_rotation_to_ros_quaternion
    from autoware_carla_interface.modules.coordinate_transformer import CoordinateTransformer
    from autoware_perception_msgs.msg import DetectedObject, DetectedObjects, ObjectClassification, Shape
    from geometry_msgs.msg import Quaternion
    from tf_transformations import quaternion_matrix, quaternion_multiply

    _held_step = carla_ros2_interface.run_step
    _vehicle_classes = {
        "truck": ObjectClassification.TRUCK,
        "bus": ObjectClassification.BUS,
        "motorcycle": ObjectClassification.MOTORCYCLE,
        "bicycle": ObjectClassification.BICYCLE,
    }

    def _actor_detection(actor, state):
        box = actor.bounding_box
        transform = state.get_transform()
        position = CoordinateTransformer.carla_to_ros_location(transform.transform(box.location))
        actor_rotation = carla_rotation_to_ros_quaternion(transform.rotation)
        box_rotation = carla_rotation_to_ros_quaternion(box.rotation)
        orientation = quaternion_multiply(
            (actor_rotation.x, actor_rotation.y, actor_rotation.z, actor_rotation.w),
            (box_rotation.x, box_rotation.y, box_rotation.z, box_rotation.w),
        )
        obj = DetectedObject(existence_probability=1.0)
        if actor.type_id.startswith("walker.pedestrian."):
            label = ObjectClassification.PEDESTRIAN
        else:
            label = _vehicle_classes.get(actor.attributes.get("base_type"), ObjectClassification.CAR)
        obj.classification = [ObjectClassification(label=label, probability=1.0)]
        obj.shape.type = Shape.BOUNDING_BOX
        dimensions = obj.shape.dimensions
        dimensions.x, dimensions.y, dimensions.z = 2.0 * box.extent.x, 2.0 * box.extent.y, 2.0 * box.extent.z
        kinematics = obj.kinematics
        pose = kinematics.pose_with_covariance.pose
        pose.position.x, pose.position.y, pose.position.z = position["x"], position["y"], position["z"]
        pose.orientation = Quaternion(
            x=float(orientation[0]), y=float(orientation[1]),
            z=float(orientation[2]), w=float(orientation[3]),
        )
        kinematics.orientation_availability = kinematics.AVAILABLE
        # Autoware object twist is expressed in the object's body frame.
        velocity = CoordinateTransformer.carla_to_ros_location(state.get_velocity())
        local_velocity = quaternion_matrix(orientation)[:3, :3].T @ (
            velocity["x"], velocity["y"], velocity["z"]
        )
        linear = kinematics.twist_with_covariance.twist.linear
        linear.x, linear.y, linear.z = map(float, local_velocity)
        kinematics.has_twist = True
        return obj

    def _step_with_ground_truth_objects(self, input_data, timestamp):
        control = _held_step(self, input_data, timestamp)
        if self.ego_actor is None or timestamp - getattr(self, "_ground_truth_last_attempt", -math.inf) < 0.099:
            return control
        self._ground_truth_last_attempt = timestamp
        try:
            world = self.ego_actor.get_world()
            snapshot = world.get_snapshot()
            if not math.isclose(snapshot.timestamp.elapsed_seconds, timestamp, rel_tol=0.0, abs_tol=1e-6):
                raise RuntimeError("CARLA snapshot time does not match the bridge tick")
            if snapshot.find(self.ego_actor.id) is None:
                raise RuntimeError("Ego is missing from the CARLA snapshot")
            msg = DetectedObjects()
            msg.header.frame_id = "map"
            stamp_ns = round(timestamp * 1e9)
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 10**9)
            actor_ids = []
            actors = world.get_actors()
            for actor in [*actors.filter("vehicle.*"), *actors.filter("walker.pedestrian.*")]:
                if actor.id == self.ego_actor.id:
                    continue
                state = snapshot.find(actor.id)
                if state is None:
                    raise RuntimeError(f"Actor {actor.id} is missing from CARLA frame {snapshot.frame}")
                msg.objects.append(_actor_detection(actor, state))
                actor_ids.append(actor.id)
            self._ground_truth_last_lookup = (snapshot.frame, timestamp, time.monotonic())
            if not hasattr(self, "_ground_truth_object_pub"):
                self._ground_truth_object_pub = self.ros2_node.create_publisher(
                    DetectedObjects, "/perception/object_recognition/detection/carla_ground_truth/objects", 1
                )
            self._ground_truth_object_pub.publish(msg)
            self._ground_truth_last_publish = (snapshot.frame, timestamp, time.monotonic())
            if actor_ids != getattr(self, "_ground_truth_actor_ids", None):
                self._ground_truth_actor_ids = actor_ids
                self.logger.info(
                    f"Ground truth vehicle detections at sim={timestamp:.3f}: actor_ids={actor_ids}"
                )
        except RuntimeError as exc:
            self.logger.warning(
                f"Ground truth unavailable at sim={timestamp:.3f}: {exc}; "
                f"last_lookup={getattr(self, '_ground_truth_last_lookup', None)}, "
                f"last_publish={getattr(self, '_ground_truth_last_publish', None)}",
                throttle_duration_sec=2.0,
            )
        return control

    carla_ros2_interface.run_step = _step_with_ground_truth_objects

import autoware_carla_interface as installed_bridge
installed_bridge.__path__.insert(0, "/project/src/carla_force_brake")
from autoware_carla_interface.carla_autoware import main  # noqa: E402


if __name__ == "__main__":
    print("[PERSISTENT CLOCK] CARLA elapsed time is the ROS/session time", flush=True)
    main()
