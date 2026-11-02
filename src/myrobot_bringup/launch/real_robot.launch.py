from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    Command,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """
    Robust real-robot bringup entrypoint.

    Lifecycle Sequencing:
      1. robot_state_publisher + controller_manager + localization start up.
      2. joint_state_broadcaster is spawned.
      3. On joint_state_broadcaster exit -> wheel_controller (myrobot_controller) is spawned.
      4. On wheel_controller exit -> navigation stack (simple_navigator + waypoint_follower)
         starts if launch_navigation:=true.
      5. Inside simple_navigator -> safely gates in-process until /odometry/filtered is valid.
      6. Inside waypoint_follower -> safely waits for /navigate_to_pose action server.

    No magic timers. No shell-spawned CLI processes. No conflicting command relays.
    """
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock.",
    )

    launch_navigation = LaunchConfiguration("launch_navigation")
    use_nav_arg = DeclareLaunchArgument(
        "launch_navigation",
        default_value="true",
        description="Set to 'true' to launch navigation once controllers are active.",
    )

    launch_follower = LaunchConfiguration("launch_follower")
    use_follower_arg = DeclareLaunchArgument(
        "launch_follower",
        default_value="true",
        description="Set to 'true' to start waypoint mission follower once navigator is active.",
    )

    robot_description = ParameterValue(
        Command([
            "xacro ",
            PathJoinSubstitution([
                FindPackageShare("myrobot_description"),
                "urdf", "robot", "my_robot.urdf.xacro",
            ]),
        ]),
        value_type=str,
    )

    controllers_yaml = PathJoinSubstitution([
        FindPackageShare("myrobot_bringup"),
        "config", "controllers.yaml",
    ])

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {"robot_description": robot_description},
            {"use_sim_time": use_sim_time},
        ],
        output="screen",
    )

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            {"robot_description": robot_description},
            controllers_yaml,
            {"use_sim_time": use_sim_time},
        ],
        output="screen",
    )

    # ── Sequenced Spawners ───────────────────────────────────────────────
    # 1. Spawn joint_state_broadcaster first
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "30",
        ],
        output="screen",
    )

    # 2. Spawn wheel_controller only after joint_state_broadcaster succeeds
    wheel_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "myrobot_controller",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "30",
        ],
        output="screen",
    )

    start_wheel_controller_after_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[wheel_controller_spawner],
        )
    )

    # ── Localization ─────────────────────────────────────────────────────
    localization = IncludeLaunchDescription(
        PathJoinSubstitution([
            FindPackageShare("myrobot_localization"),
            "launch", "localization.launch.py",
        ]),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )

    # ── Navigation Stack ─────────────────────────────────────────────────
    navigation = IncludeLaunchDescription(
        PathJoinSubstitution([
            FindPackageShare("myrobot_control"),
            "launch", "control.launch.py",
        ]),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "launch_follower": launch_follower,
        }.items(),
        condition=IfCondition(launch_navigation),
    )

    # Start navigation only after wheel_controller is active and publishing odom
    start_navigation_after_wheel_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=wheel_controller_spawner,
            on_exit=[navigation],
        )
    )

    return LaunchDescription([
        use_sim_time_arg,
        use_nav_arg,
        use_follower_arg,
        robot_state_publisher,
        controller_manager,
        joint_state_broadcaster_spawner,
        start_wheel_controller_after_jsb,
        localization,
        start_navigation_after_wheel_controller,
    ])