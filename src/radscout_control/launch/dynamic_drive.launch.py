"""Interactive isolated flat-floor dynamic drive. Never moves until explicitly enabled."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, EmitEvent, OpaqueFunction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def configure_operator(context):
    report=LaunchConfiguration("report_dir").perform(context)
    op=Node(package="radscout_control",executable="dynamic_operator.py",arguments=["--report-dir",report] if report else [],output="screen",emulate_tty=True)
    return [RegisterEventHandler(OnProcessExit(target_action=op,on_exit=[EmitEvent(event=Shutdown(reason="Dynamic operator exited"))])),op]

def generate_launch_description():
    root=Path(get_package_share_directory("radscout_control"))
    panel=Node(package="radscout_control",executable="dynamic_panel.py",output="screen",condition=IfCondition(LaunchConfiguration("panel")))
    return LaunchDescription([
        DeclareLaunchArgument("gui",default_value="true"),
        DeclareLaunchArgument("gui_engine",default_value="ogre2"),
        DeclareLaunchArgument("panel",default_value="true"),
        DeclareLaunchArgument("report_dir",default_value=""),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(root/"launch/balance.launch.py")),
            launch_arguments={"gui":LaunchConfiguration("gui"),"gui_engine":LaunchConfiguration("gui_engine"),
                              "panel":"false","dynamic":"true"}.items()),
        OpaqueFunction(function=configure_operator),panel,
        RegisterEventHandler(OnProcessExit(target_action=panel,on_exit=[EmitEvent(event=Shutdown(reason="Dynamic panel closed"))])),
    ])
