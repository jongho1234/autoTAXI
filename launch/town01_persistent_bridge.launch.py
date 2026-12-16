"""Opt-in CARLA bridge launch with restart-stable simulation timestamps."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    sensor_mapping = os.path.join(
        get_package_share_directory("autoware_carla_interface"),
        "config",
        "sensor_mapping_light_weight.yaml",
    )
    converter_config = os.path.join(
        get_package_share_directory("autoware_carla_interface"),
        "config",
        "raw_vehicle_cmd_converter.param.yaml",
    )
    host = LaunchConfiguration("host")
    port = LaunchConfiguration("port")
    spawn = LaunchConfiguration("spawn_point")
    carla_map = LaunchConfiguration("carla_map")
    return LaunchDescription(
        [
            DeclareLaunchArgument("host", default_value="127.0.0.1"),
            DeclareLaunchArgument("port", default_value="2000"),
            DeclareLaunchArgument("spawn_point"),
            DeclareLaunchArgument("carla_map", default_value="Town01"),
            DeclareLaunchArgument("ego_vehicle_model", default_value="vehicle.toyota.prius"),
            DeclareLaunchArgument("ego_rear_axle_offset", default_value=""),
            DeclareLaunchArgument("sensor_mapping_file", default_value=sensor_mapping),
            DeclareLaunchArgument("max_throttle", default_value="0.4"),
            DeclareLaunchArgument("accel_map", default_value=os.path.join(
                get_package_share_directory("autoware_carla_interface"), "accel_map.csv")),
            ExecuteProcess(
                additional_env={"CARLA_EGO_REAR_AXLE_OFFSET_M": LaunchConfiguration("ego_rear_axle_offset")},
                cmd=[
                    "python3",
                    "/project/scripts/run/persistent_carla_interface.py",
                    "--ros-args",
                    "-r",
                    "__node:=autoware_carla_interface",
                    "-p",
                    ["host:=", host],
                    "-p",
                    ["port:=", port],
                    "-p",
                    "timeout:=20",
                    "-p",
                    "sync_mode:=True",
                    "-p",
                    "fixed_delta_seconds:=0.05",
                    "-p",
                    ["carla_map:=", carla_map],
                    "-p",
                    "ego_vehicle_role_name:=ego_vehicle",
                    "-p",
                    ["spawn_point:=", spawn],
                    "-p",
                    ["vehicle_type:=", LaunchConfiguration("ego_vehicle_model")],
                    "-p",
                    "use_traffic_manager:=False",
                    "-p",
                    "max_real_delta_seconds:=0.05",
                    "-p",
                    "sensor_kit_name:=carla_sensor_kit_description",
                    "-p",
                    ["sensor_mapping_file:=", LaunchConfiguration("sensor_mapping_file")],
                ],
                output="screen",
            ),
            Node(
                package="autoware_raw_vehicle_cmd_converter",
                executable="autoware_raw_vehicle_cmd_converter_node",
                name="autoware_raw_vehicle_cmd_converter",
                parameters=[ParameterFile(converter_config, allow_substs=True), {
                    "max_throttle": ParameterValue(LaunchConfiguration("max_throttle"), value_type=float),
                    "csv_path_accel_map": ParameterValue(LaunchConfiguration("accel_map"), value_type=str),
                }],
                remappings=[
                    ("~/input/control_cmd", "/control/command/control_cmd"),
                    ("~/input/odometry", "/localization/kinematic_state"),
                    ("~/input/steering", "/vehicle/status/steering_status"),
                    ("~/output/actuation_cmd", "/control/command/actuation_cmd"),
                ],
                output="screen",
            ),
        ]
    )
