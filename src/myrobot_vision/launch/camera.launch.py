"""Launch the USB (UVC) camera as /camera/image_raw + /camera/camera_info."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("myrobot_vision")
    default_params = os.path.join(share, "config", "camera.yaml")
    calibration_path = os.path.join(share, "config", "camera_calibration.yaml")
    default_info_url = (
        "file://" + calibration_path if os.path.exists(calibration_path) else ""
    )

    params_file = LaunchConfiguration("params_file")
    video_device = LaunchConfiguration("video_device")
    camera_info_url = LaunchConfiguration("camera_info_url")

    args = [
        DeclareLaunchArgument(
            "params_file",
            default_value=default_params,
            description="v4l2_camera parameters YAML.",
        ),
        DeclareLaunchArgument(
            "video_device",
            default_value="/dev/video0",
            description="USB camera device node.",
        ),
        DeclareLaunchArgument(
            "camera_info_url",
            default_value=default_info_url,
            description=(
                "Camera calibration YAML URL from tools/calibrate_camera.py "
                "(empty until the calibration file is installed)."
            ),
        ),
    ]

    camera_node = Node(
        package="v4l2_camera",
        executable="v4l2_camera_node",
        name="v4l2_camera",
        namespace="camera",
        parameters=[
            params_file,
            {
                "video_device": video_device,
                "camera_info_url": camera_info_url,
            },
        ],
        output="screen",
    )

    return LaunchDescription([*args, camera_node])
