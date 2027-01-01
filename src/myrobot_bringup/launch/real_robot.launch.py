from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock.",
    )

    params_file = LaunchConfiguration("params_file")
    params_file_arg = DeclareLaunchArgument(
        "params_file",
        default_value=PathJoinSubstitution([
            FindPackageShare("myrobot_bringup"),
            "config",
            "robot.yaml",
        ]),
        description="YAML parameters for base, IMU, localization and mission nodes.",
    )

    mode = LaunchConfiguration("mode")
    mode_arg = DeclareLaunchArgument(
        "mode",
        default_value="match",
        choices=["match", "tuning"],
        description="tuning: page on port 8080, values can change. match: no page.",
    )
    tuning = PythonExpression(["'", mode, "' == 'tuning'"])
    in_match = PythonExpression(["'", mode, "' != 'tuning'"])

    project_dir = LaunchConfiguration("project_dir")
    project_dir_arg = DeclareLaunchArgument(
        "project_dir",
        default_value="",
        description="Folder of this repo, where the page saves (empty: search for it).",
    )

    launch_navigation = LaunchConfiguration("launch_navigation")
    launch_navigation_arg = DeclareLaunchArgument(
        "launch_navigation",
        default_value="true",
        description="Launch navigator_node.",
    )

    launch_camera = LaunchConfiguration("launch_camera")
    launch_camera_arg = DeclareLaunchArgument(
        "launch_camera",
        default_value="false",
        description="Launch the camera (myrobot_vision).",
    )

    camera = LaunchConfiguration("camera")
    camera_arg = DeclareLaunchArgument(
        "camera",
        default_value="",
        description="Camera name from myrobot_vision/config/cameras.yaml (empty: the active one).",
    )

    launch_mission = LaunchConfiguration("launch_mission")
    launch_mission_arg = DeclareLaunchArgument(
        "launch_mission",
        default_value="false",
        description="Launch mission_runner_node.",
    )

    mission_file = LaunchConfiguration("mission_file")
    mission_file_arg = DeclareLaunchArgument(
        "mission_file",
        default_value=PathJoinSubstitution([
            FindPackageShare("myrobot_bringup"),
            "missions",
            "test_square.yaml",
        ]),
        description="Mission started by the web page or by /mission/start.",
    )

    team = LaunchConfiguration("team")
    team_arg = DeclareLaunchArgument(
        "team",
        default_value="",
        choices=["", "yellow", "blue"],
        description="Our colour in a match (empty: choose it later with ros2 param set).",
    )
    team_missions = {
        name: LaunchConfiguration(name) for name in ("mission_yellow", "mission_blue")
    }
    team_mission_args = [
        DeclareLaunchArgument(
            name,
            default_value=PathJoinSubstitution([
                FindPackageShare("myrobot_bringup"),
                "missions",
                name.replace("mission", "match") + ".yaml",
            ]),
            description="Strategy for this colour in a match.",
        )
        for name in team_missions
    ]

    urdf_path = PathJoinSubstitution([
        FindPackageShare("myrobot_description"),
        "urdf",
        "robot",
        "my_robot.urdf.xacro",
    ])
    robot_description = ParameterValue(
        Command(["xacro ", urdf_path]), value_type=str
    )

    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("myrobot_vision"),
                "launch",
                "camera.launch.py",
            ])
        ),
        launch_arguments={"camera": camera}.items(),
        condition=IfCondition(launch_camera),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {"robot_description": robot_description},
            {"use_sim_time": use_sim_time},
        ],
        output="screen",
    )

    base_node = Node(
        package="myrobot_hardware",
        executable="base_node.py",
        name="base_node",
        parameters=[
            params_file,
            {"use_sim_time": use_sim_time},
            {"tuning": ParameterValue(tuning, value_type=bool)},
        ],
        output="screen",
    )

    imu_node = Node(
        package="myrobot_localization",
        executable="imu_node.py",
        name="imu_node",
        parameters=[params_file, {"use_sim_time": use_sim_time}],
        output="screen",
    )

    localization_node = Node(
        package="myrobot_localization",
        executable="localization_node.py",
        name="localization_node",
        parameters=[params_file, {"use_sim_time": use_sim_time}],
        output="screen",
    )

    navigator_params = PathJoinSubstitution([
        FindPackageShare("myrobot_control"),
        "config",
        "navigator.yaml",
    ])

    navigator_node = Node(
        package="myrobot_control",
        executable="navigator_node.py",
        name="navigator_node",
        parameters=[navigator_params, {"use_sim_time": use_sim_time}],
        condition=IfCondition(launch_navigation),
        output="screen",
    )

    mission_runner_node = Node(
        package="myrobot_control",
        executable="mission_runner_node.py",
        name="mission_runner_node",
        parameters=[
            params_file,
            {"use_sim_time": use_sim_time},
            {"mission_file": mission_file},
            {"cord_start": ParameterValue(in_match, value_type=bool)},
            {"team": ParameterValue(team, value_type=str)},
            team_missions,
        ],
        condition=IfCondition(PythonExpression([
            "'", mode, "' == 'tuning' or '", launch_mission, "'.lower() in ('true', '1')",
        ])),
        output="screen",
    )

    panel_node = Node(
        package="myrobot_panel",
        executable="panel_node.py",
        name="panel_node",
        parameters=[{"project_dir": ParameterValue(project_dir, value_type=str)}],
        condition=IfCondition(tuning),
        output="screen",
    )

    return LaunchDescription([
        use_sim_time_arg,
        params_file_arg,
        mode_arg,
        project_dir_arg,
        launch_navigation_arg,
        launch_camera_arg,
        camera_arg,
        launch_mission_arg,
        mission_file_arg,
        team_arg,
        *team_mission_args,
        camera_launch,
        robot_state_publisher,
        base_node,
        imu_node,
        localization_node,
        navigator_node,
        mission_runner_node,
        panel_node,
    ])
