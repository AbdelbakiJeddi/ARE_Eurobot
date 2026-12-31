"""Launch any camera from config/cameras.yaml, and the node that measures the stones."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from myrobot_vision.camera_config import calibration_path, driver_node, load_camera


def _start_camera(context):
    config_file = LaunchConfiguration("cameras_file").perform(context)
    camera = load_camera(config_file, LaunchConfiguration("camera").perform(context))
    calibration = calibration_path(config_file, camera)

    if calibration.is_file():
        info_url = calibration.resolve().as_uri()
        message = f"Camera '{camera.name}', calibration {calibration.name}"
    else:
        info_url = ""
        message = (
            f"WARNING: camera '{camera.name}' is NOT calibrated at "
            f"{camera.image_size[0]}x{camera.image_size[1]} ({calibration.name} is missing). "
            "Run tools/calibrate_camera.py and rebuild myrobot_vision."
        )

    node = driver_node(camera, info_url)
    return [LogInfo(msg=message),
            Node(**{**node, "parameters": [node["parameters"]]}, output="screen")]


def generate_launch_description():
    share = get_package_share_directory("myrobot_vision")
    return LaunchDescription([
        DeclareLaunchArgument(
            "cameras_file",
            default_value=os.path.join(share, "config", "cameras.yaml"),
            description="List of cameras.",
        ),
        DeclareLaunchArgument(
            "camera",
            default_value="",
            description="Camera name from cameras.yaml (empty: the active one).",
        ),
        DeclareLaunchArgument(
            "vision",
            default_value="true",
            description="Also provide the stone-measuring service (/vision/measure_wall).",
        ),
        OpaqueFunction(function=_start_camera),
        Node(
            package="myrobot_vision",
            executable="vision_node.py",
            name="vision_node",
            condition=IfCondition(LaunchConfiguration("vision")),
            output="screen",
        ),
    ])
