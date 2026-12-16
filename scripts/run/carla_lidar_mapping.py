"""Apply explicit optional CARLA LiDAR blueprint settings from sensor mappings."""

# sensor_tick: the bridge publishes at 10 Hz, so ray-casting at every 20 Hz world
# tick wastes half of the simulator time.
OPTIONAL_LIDAR_ATTRIBUTES = ("dropoff_general_rate", "sensor_tick")


def apply_optional_lidar_attributes(blueprint, sensor_spec):
    """Apply only optional attributes explicitly present in the selected spec.

    The installed Autoware CARLA wrapper configures the common LiDAR fields but
    ignores CARLA's general point-dropoff attribute. Keep default profiles
    unchanged; an explicit mapping value must be supported or startup fails.
    """
    for name in OPTIONAL_LIDAR_ATTRIBUTES:
        if name not in sensor_spec:
            continue
        if not blueprint.has_attribute(name):
            raise ValueError(f"CARLA LiDAR blueprint does not support configured {name}")
        blueprint.set_attribute(name, str(sensor_spec[name]))
