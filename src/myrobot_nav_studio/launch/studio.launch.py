import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    port_arg = DeclareLaunchArgument(
        "rosbridge_port",
        default_value="9090",
        description="Port for rosbridge_websocket server.",
    )
    rosbridge_port = LaunchConfiguration("rosbridge_port")

    # Rosbridge WebSocket Node
    rosbridge_node = Node(
        package="rosbridge_server",
        executable="rosbridge_websocket",
        name="rosbridge_websocket",
        output="screen",
        parameters=[{
            "port": 9090,
            "address": "0.0.0.0",
            "retry_startup_delay": 5.0,
            "fragment_timeout": 600,
            "delay_between_messages": 0,
            "max_message_size": None,
            "unregister_timeout": 10.0,
        }],
    )

    # Nav Studio Web Server Node
    web_server_node = Node(
        package="myrobot_nav_studio",
        executable="nav_studio_server.py",
        name="nav_studio_server",
        output="screen",
    )

    return LaunchDescription([
        port_arg,
        rosbridge_node,
        web_server_node,
    ])
