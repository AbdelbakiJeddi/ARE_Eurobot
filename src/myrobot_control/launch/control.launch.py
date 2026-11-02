from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock.',
    )

    config_file = LaunchConfiguration('config_file')
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('myrobot_control'),
            'config', 'simple_navigator.yaml',
        ]),
        description='Path to simple_navigator & waypoint_follower parameters YAML.',
    )

    launch_follower = LaunchConfiguration('launch_follower')
    launch_follower_arg = DeclareLaunchArgument(
        'launch_follower',
        default_value='true',
        description='Whether to automatically launch the waypoint follower client.',
    )

    navigator_node = Node(
        package='myrobot_control',
        executable='simple_navigator.py',
        name='simple_navigator',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            config_file,
        ],
    )

    waypoint_follower_node = Node(
        package='myrobot_control',
        executable='waypoint_follower.py',
        name='waypoint_follower',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            config_file,
        ],
        condition=IfCondition(launch_follower),
    )

    return LaunchDescription([
        use_sim_time_arg,
        config_file_arg,
        launch_follower_arg,
        navigator_node,
        waypoint_follower_node,
    ])