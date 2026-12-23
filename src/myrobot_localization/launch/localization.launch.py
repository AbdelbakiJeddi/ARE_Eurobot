from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock.",
    )

    imu_node = Node(
        package="myrobot_localization",
        executable="imu_node.py",
        name="imu_node",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
    )

    localization_node = Node(
        package="myrobot_localization",
        executable="localization_node.py",
        name="localization_node",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
    )

    return LaunchDescription([
        use_sim_time_arg,
        imu_node,
        localization_node,
    ])
