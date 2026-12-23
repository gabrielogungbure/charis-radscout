"""Visualise the original chassis in RViz; no Gazebo or motion control."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    share = Path(get_package_share_directory("radscout_description"))
    description = xacro.process_file(str(share / "urdf" / "radscout.urdf.xacro")).toxml()

    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="radscout_state_publisher",
            parameters=[{"robot_description": description, "use_sim_time": False}],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="radscout_rviz",
            arguments=["-d", str(share / "rviz" / "description.rviz")],
            output="screen",
        ),
    ])
