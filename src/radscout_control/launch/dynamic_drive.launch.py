"""Interactive isolated flat-floor dynamic drive. Never moves until explicitly enabled."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, EmitEvent, OpaqueFunction, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def configure(context):
    root=Path(get_package_share_directory("radscout_control"))
    # Nested balance launch sets "panel" false: capture the outer selection
    # before inclusion (same solution as the v0.9 mission console).
    show_panel=LaunchConfiguration("panel").perform(context)=="true"
    gui=LaunchConfiguration("gui").perform(context)
    engine=LaunchConfiguration("gui_engine").perform(context)
    report=LaunchConfiguration("report_dir").perform(context)
    navigation=LaunchConfiguration("navigation").perform(context)=="true"
    survey=LaunchConfiguration("survey_route").perform(context)=="true"
    shell=LaunchConfiguration("shell").perform(context)
    if survey and not navigation:raise ValueError("Survey requires navigation")
    if navigation and show_panel:raise ValueError("Navigation requires exclusive mission supervisor, not keyboard panel")
    op=Node(package="radscout_control",executable="dynamic_operator.py",arguments=(["--report-dir",report] if report else [])+(["--navigation"] if navigation else [])+(["--survey-route"] if survey else []),output="screen",emulate_tty=True)
    world=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(root/"launch/standing.launch.py")),
        launch_arguments={"gui":gui,"gui_engine":engine,"pose_stream":"true","balance":"true",
            "dynamic":"true","shell":shell,"navigation":"true","teleop":"false","walk_course":"false","adaptive":"false"}.items()) if navigation else IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(root/"launch/balance.launch.py")),
        launch_arguments={"gui":gui,"gui_engine":engine,"panel":"false","dynamic":"true"}.items())
    actions=[world,
        RegisterEventHandler(OnProcessExit(target_action=op,on_exit=[EmitEvent(event=Shutdown(reason="Dynamic operator exited"))])),op]
    if show_panel:
        panel=Node(package="radscout_control",executable="dynamic_panel.py",output="screen")
        actions.extend([RegisterEventHandler(OnProcessExit(target_action=panel,on_exit=[EmitEvent(event=Shutdown(reason="Dynamic panel closed"))])),panel])
    return actions

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gui",default_value="true"),
        DeclareLaunchArgument("gui_engine",default_value="ogre2"),
        DeclareLaunchArgument("panel",default_value="true",choices=["true","false"]),
        DeclareLaunchArgument("report_dir",default_value=""),
        DeclareLaunchArgument("navigation",default_value="false",choices=["true","false"]),
        DeclareLaunchArgument("survey_route",default_value="false",choices=["true","false"]),
        DeclareLaunchArgument("shell",default_value="baseline",choices=["baseline","industrial"]),
        SetEnvironmentVariable("ROS_DOMAIN_ID","78"),
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE","LOCALHOST"),
        SetEnvironmentVariable("GZ_PARTITION","radscout_standing"),
        OpaqueFunction(function=configure)
    ])
