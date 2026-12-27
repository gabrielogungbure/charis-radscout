"""Static-obstacle navigation and survey using the proven compact gait."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    root=Path(get_package_share_directory("radscout_control"))
    return LaunchDescription([
        DeclareLaunchArgument("mobility",default_value="standard",choices=["standard","continuous","continuous-baseline"]),
        DeclareLaunchArgument("gui",default_value="true"),
        DeclareLaunchArgument("gui_engine",default_value="ogre2"),
        DeclareLaunchArgument("report_dir",default_value=""),
        DeclareLaunchArgument("map_panel",default_value="true"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(root/"launch/teleop.launch.py")),
            launch_arguments={**{k:LaunchConfiguration(k) for k in ("gui","gui_engine","report_dir","mobility")},
                "gait":"compact","survey":"true","qualification":"false","navigation":"true","panel":"false"}.items()),
        Node(package="radscout_control",executable="navigation_panel.py",output="screen",
             condition=IfCondition(LaunchConfiguration("map_panel")))
    ])
