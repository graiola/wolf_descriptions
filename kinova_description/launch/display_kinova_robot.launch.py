"""Display retained Kinova geometry; payload command integration is separate."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    model = LaunchConfiguration("robot_model")
    gui = LaunchConfiguration("gui")
    description = ParameterValue(Command([
        "xacro ", PathJoinSubstitution([
            FindPackageShare("kinova_description"), "urdf", [model, "_standalone.xacro"]
        ])
    ]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument("robot_model", default_value="j2n4s300"),
        DeclareLaunchArgument("gui", default_value="true"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": description}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
             condition=IfCondition(gui)),
        Node(package="joint_state_publisher", executable="joint_state_publisher",
             condition=UnlessCondition(gui)),
    ])
