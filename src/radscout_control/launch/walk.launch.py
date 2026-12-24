"""Gazebo with a separate operator panel. No motion until Run is requested."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable,
                            OpaqueFunction, RegisterEventHandler, LogInfo, EmitEvent)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def configure_operator(context):
    report_dir = LaunchConfiguration("report_dir").perform(context)
    exit_on_complete = LaunchConfiguration("exit_on_complete").perform(context).lower()
    if exit_on_complete not in ("true", "false"):
        raise ValueError("exit_on_complete must be true or false")
    profile = LaunchConfiguration("profile").perform(context)
    if profile not in ("short","wide","long","reverse","left","right"):
        raise ValueError("profile must be short, wide, long, reverse, left or right")
    speed=LaunchConfiguration("speed").perform(context)
    if speed not in ("slow","normal","fast"):
        raise ValueError("speed must be slow, normal or fast")
    arguments = ["--profile", profile, "--speed", speed]
    if report_dir:
        arguments.extend(["--report-dir", report_dir])
    if exit_on_complete == "true":
        arguments.append("--exit-on-complete")
    operator = Node(package="radscout_control", executable="walk_operator.py",
                    arguments=arguments, output="screen", emulate_tty=True)

    def operator_exit(event, _context):
        if event.returncode:
            return [LogInfo(msg=f"ERROR: walking operator exited with code {event.returncode}."),
                    EmitEvent(event=Shutdown(reason="Walking operator failed"))]
        if exit_on_complete == "true":
            return [EmitEvent(event=Shutdown(reason="Walking acceptance completed"))]
        return [EmitEvent(event=Shutdown(reason="Walking operator exited"))]

    return [RegisterEventHandler(OnProcessExit(target_action=operator, on_exit=operator_exit)),
            operator]


def generate_launch_description():
    root = Path(get_package_share_directory("radscout_control"))
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="Show Gazebo"),
        DeclareLaunchArgument("gui_engine", default_value="ogre2", description="GUI rendering engine: ogre2 or ogre"),
        DeclareLaunchArgument("profile",default_value="long",description="Forward short/wide/long, reverse, left or right"),
        DeclareLaunchArgument("speed",default_value="normal",description="Initial speed preset: slow, normal, fast"),
        DeclareLaunchArgument("panel", default_value="true", description="Show walking panel"),
        DeclareLaunchArgument("report_dir", default_value="", description="Optional fresh evidence directory"),
        DeclareLaunchArgument("exit_on_complete", default_value="false", description="Exit after acceptance"),
        SetEnvironmentVariable("ROS_DOMAIN_ID", "78"),
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"),
        SetEnvironmentVariable("GZ_PARTITION", "radscout_standing"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(root/"launch/standing.launch.py")),
            launch_arguments={"gui":LaunchConfiguration("gui"),"gui_engine":LaunchConfiguration("gui_engine"),"pose_stream":"true","walk_course":"true","walk_profile":LaunchConfiguration("profile")}.items()),
        OpaqueFunction(function=configure_operator),
        Node(package="radscout_control", executable="walk_panel.py", output="screen",
             condition=IfCondition(LaunchConfiguration("panel"))),
    ])
