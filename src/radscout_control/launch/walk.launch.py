"""Gazebo with a separate operator panel. No motion until Run is requested."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    root=Path(get_package_share_directory("radscout_control"))
    return LaunchDescription([
        DeclareLaunchArgument("panel",default_value="true"),
        SetEnvironmentVariable("ROS_DOMAIN_ID","78"),
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE","LOCALHOST"),
        SetEnvironmentVariable("GZ_PARTITION","radscout_standing"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(root/"launch/standing.launch.py")),
            launch_arguments={"gui":"true","pose_stream":"true","walk_course":"true"}.items()),
        Node(package="radscout_control",executable="walk_operator.py",output="screen"),
        Node(package="radscout_control",executable="walk_panel.py",output="screen",
            condition=IfCondition(LaunchConfiguration("panel"))),
    ])
