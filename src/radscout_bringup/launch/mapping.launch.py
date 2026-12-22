"""Optional SLAM Toolbox mapping experiment. Start after simulation.launch.py.

Uses simulator ground-truth odometry; no claim of independent localisation
accuracy or tested autonomous navigation. Requires ros-jazzy-slam-toolbox.
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
def generate_launch_description():
    slam=Path(get_package_share_directory('slam_toolbox'))
    own=Path(get_package_share_directory('radscout_bringup'))
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(slam/'launch'/'online_async_launch.py')),
        launch_arguments={'use_sim_time':'true','slam_params_file':str(own/'config'/'slam.yaml')}.items())])
