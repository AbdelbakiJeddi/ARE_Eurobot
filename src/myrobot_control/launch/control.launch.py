from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock.",
    )

    navigator_config = LaunchConfiguration("navigator_config")
    navigator_config_arg = DeclareLaunchArgument(
        "navigator_config",
        default_value=PathJoinSubstitution([
            FindPackageShare("myrobot_control"),
            "config",
            "navigator.yaml",
        ]),
        description="Path to navigator_node parameter YAML.",
    )

    launch_mission = LaunchConfiguration("launch_mission")
    launch_mission_arg = DeclareLaunchArgument(
        "launch_mission",
        default_value="false",
        description="Also launch mission_runner_node.",
    )

    mission_file = LaunchConfiguration("mission_file")
    mission_file_arg = DeclareLaunchArgument(
        "mission_file",
        default_value="",
        description="Path to mission YAML file for mission_runner_node.",
    )

    navigator_node = Node(
        package="myrobot_control",
        executable="navigator_node.py",
        name="navigator_node",
        output="screen",
        parameters=[
            {"use_sim_time": use_sim_time},
            navigator_config,
        ],
    )

    mission_runner_node = Node(
        package="myrobot_control",
        executable="mission_runner_node.py",
        name="mission_runner_node",
        output="screen",
        parameters=[
            {"use_sim_time": use_sim_time},
            {"mission_file": mission_file},
            {"auto_start": True},
        ],
        condition=IfCondition(launch_mission),
    )

    return LaunchDescription([
        use_sim_time_arg,
        navigator_config_arg,
        launch_mission_arg,
        mission_file_arg,
        navigator_node,
        mission_runner_node,
    ])
