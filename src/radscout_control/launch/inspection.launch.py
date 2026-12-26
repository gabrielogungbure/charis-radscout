"""Supervised simulated survey using the qualified compact gait."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    root=Path(get_package_share_directory("radscout_control"))
    return LaunchDescription([
        DeclareLaunchArgument("gui",default_value="true"),
        DeclareLaunchArgument("gui_engine",default_value="ogre2"),
        DeclareLaunchArgument("panel",default_value="true"),
        DeclareLaunchArgument("report_dir",default_value=""),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(root/"launch/teleop.launch.py")),
            launch_arguments={**{k:LaunchConfiguration(k) for k in ("gui","gui_engine","panel","report_dir")},
                              "gait":"compact","survey":"true","qualification":"false"}.items())
    ])
