import math
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    myrobot_description = get_package_share_directory("myrobot_description")

    model_arg = DeclareLaunchArgument(name="model", default_value=os.path.join(
        myrobot_description, "urdf", "robot", "my_robot.urdf.xacro"),
        description="Absolute path to robot urdf file"
    )

    # movable_gripper: here the sliders move the lift, wrist, arms and Grail fork as well
    robot_description = ParameterValue(
        Command(["xacro ", LaunchConfiguration("model"), " movable_gripper:=true"]),
        value_type=str)

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}]
    )

    joint_state_publisher_gui_node = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        # start with the side arms parked, like the real robot
        parameters=[{"zeros": {"left_arm_joint": math.pi, "right_arm_joint": math.pi}}]
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", os.path.join(myrobot_description, "rviz", "display.rviz")],
    )

    return LaunchDescription([
        model_arg,
        joint_state_publisher_gui_node,
        robot_state_publisher_node,
        rviz_node
    ])