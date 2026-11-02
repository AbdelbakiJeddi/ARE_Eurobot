from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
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

    ekf_yaml = PathJoinSubstitution([
        FindPackageShare("myrobot_localization"),
        "config", "ekf.yaml",
    ])

    mpu6050_node = Node(
        package="myrobot_localization",
        executable="mpu6050_driver.py",
        name="mpu6050_driver",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
    )

    # madgwick_filter_node = Node(
    #     package='imu_filter_madgwick',
    #     executable='imu_filter_madgwick_node',
    #     name='imu_filter_madgwick_node',
    #     output='screen',
    #     parameters=[{
    #         'use_sim_time': use_sim_time,
    #         'use_mag': False,
    #         'publish_tf': False,
    #         'world_frame': 'enu',
    #         'fixed_frame': 'odom',
    #         'gain': 0.01,
    #         'zeta': 0.0,
    #         'orientation_stddev': 0.15,
    #     }],
    #     remappings=[
    #         ('imu/data', 'imu/out'),
    #     ]
    # )

    robot_localization_ekf = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[
            ekf_yaml,
            {"use_sim_time": use_sim_time},
        ],
    )

    return LaunchDescription([
        use_sim_time_arg,
        mpu6050_node,
        # madgwick_filter_node,
        robot_localization_ekf,
    ])
