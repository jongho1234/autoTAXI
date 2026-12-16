"""Launch the opt-in student perception baselines without changing Autoware."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    config_path = LaunchConfiguration("config_path")
    pedestrian = ExecuteProcess(
        cmd=[
            "python3", "/project/src/experimental_perception/pedestrian_baseline.py",
            "--ros-args", "-p", ["config_path:=", config_path],
        ],
        output="screen",
    )
    traffic_light = ExecuteProcess(
        cmd=[
            "python3", "/project/src/experimental_perception/traffic_light_baseline.py",
            "--ros-args", "-p", ["config_path:=", config_path],
        ],
        output="screen",
    )
    camera_objects = ExecuteProcess(
        cmd=[
            "python3", "/project/src/experimental_perception/camera_object_baseline.py",
            "--ros-args", "-p", ["config_path:=", config_path],
            "-p", ["model_path:=", LaunchConfiguration("model_path")],
        ],
        output="screen",
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            "config_path", default_value="/project/config/experimental_perception.yaml"
        ),
        DeclareLaunchArgument(
            "model_path",
            default_value="/interactive_logs/experimental-perception/models/yolov5s.onnx",
        ),
        pedestrian,
        traffic_light,
        camera_objects,
    ])
