"""Open-arena body-relative RadScout teleoperation; no movement until enabled."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, RegisterEventHandler, EmitEvent, OpaqueFunction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

def configure_operator(context):
    report_dir = LaunchConfiguration("report_dir").perform(context)
    op=Node(package="radscout_control",executable="teleop_operator.py",
            arguments=["--mobility",LaunchConfiguration("mobility").perform(context),"--gait",LaunchConfiguration("gait").perform(context),"--qualification",LaunchConfiguration("qualification").perform(context),"--survey",LaunchConfiguration("survey").perform(context),"--navigation",LaunchConfiguration("navigation").perform(context)]+(["--report-dir",report_dir] if report_dir else []),output="screen",emulate_tty=True)
    return [RegisterEventHandler(OnProcessExit(target_action=op,on_exit=[EmitEvent(event=Shutdown(reason="Teleop operator exited"))])), op]

def generate_launch_description():
    root=Path(get_package_share_directory("radscout_control"))
    return LaunchDescription([
        DeclareLaunchArgument("mobility",default_value="standard",choices=["standard","continuous","continuous-baseline"]),
        DeclareLaunchArgument("gait",default_value="compact",choices=["compact","crawl","adaptive"]),
        DeclareLaunchArgument("navigation",default_value="false",choices=["true","false"]),
        DeclareLaunchArgument("survey",default_value="false",choices=["true","false"]),
        DeclareLaunchArgument("qualification",default_value="false",choices=["true","false"],description="Experimental first-forward-cycle posture bias"),
        DeclareLaunchArgument("gui",default_value="true"),
        DeclareLaunchArgument("gui_engine",default_value="ogre2"),
        DeclareLaunchArgument("panel",default_value="true",description="Disable to use an external /cmd_vel publisher"),
        DeclareLaunchArgument("report_dir",default_value=""),
        SetEnvironmentVariable("ROS_DOMAIN_ID","78"),
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE","LOCALHOST"),
        SetEnvironmentVariable("GZ_PARTITION","radscout_standing"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(root/"launch/standing.launch.py")),
            launch_arguments={"gui":LaunchConfiguration("gui"),"gui_engine":LaunchConfiguration("gui_engine"),
                              "pose_stream":"true","teleop":"true","navigation":LaunchConfiguration("navigation"),"adaptive":PythonExpression(["'",LaunchConfiguration("gait"),"' == 'adaptive'"])}.items()),
        OpaqueFunction(function=configure_operator),
        Node(package="radscout_control",executable="teleop_panel.py",output="screen",condition=IfCondition(LaunchConfiguration("panel"))),
    ])
