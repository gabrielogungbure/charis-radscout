"""Open-arena body-relative RadScout teleoperation; no movement until enabled."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, RegisterEventHandler, EmitEvent
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    root=Path(get_package_share_directory("radscout_control"))
    op=Node(package="radscout_control",executable="teleop_operator.py",
            arguments=["--report-dir",LaunchConfiguration("report_dir")],output="screen",emulate_tty=True)
    return LaunchDescription([
        DeclareLaunchArgument("gui",default_value="true"),
        DeclareLaunchArgument("gui_engine",default_value="ogre2"),
        DeclareLaunchArgument("panel",default_value="true",description="Disable to use an external /cmd_vel publisher"),
        DeclareLaunchArgument("report_dir",default_value=""),
        SetEnvironmentVariable("ROS_DOMAIN_ID","78"),
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE","LOCALHOST"),
        SetEnvironmentVariable("GZ_PARTITION","radscout_standing"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(root/"launch/standing.launch.py")),
            launch_arguments={"gui":LaunchConfiguration("gui"),"gui_engine":LaunchConfiguration("gui_engine"),
                              "pose_stream":"true","teleop":"true"}.items()),
        RegisterEventHandler(OnProcessExit(target_action=op,on_exit=[EmitEvent(event=Shutdown(reason="Teleop operator exited"))])),
        op,
        Node(package="radscout_control",executable="teleop_panel.py",output="screen",condition=IfCondition(LaunchConfiguration("panel"))),
    ])
