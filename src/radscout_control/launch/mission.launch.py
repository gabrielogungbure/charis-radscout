"""Supervised mission interface; explicit service requests, no motion at launch."""
from pathlib import Path
import tempfile
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, EmitEvent)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def configure(context):
    root=Path(get_package_share_directory("radscout_control"))
    # Capture outer launch options before the nested navigation/teleop
    # launches set their own (shared) "panel" configuration to false.
    show_panel=LaunchConfiguration("panel").perform(context).lower()=="true"
    mobility=LaunchConfiguration("mobility").perform(context)
    observe_only=LaunchConfiguration("automated").perform(context)
    report=LaunchConfiguration("report_dir").perform(context)
    if not report:
        parent=Path("log/radscout-mission");parent.mkdir(parents=True,exist_ok=True)
        report=tempfile.mkdtemp(prefix="run-",dir=parent)
    print(f"Mission evidence: {Path(report).resolve()}",flush=True)
    if mobility in ("dynamic","survey"):
        navigation=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(root/"launch/dynamic_drive.launch.py")),
            launch_arguments={"gui":LaunchConfiguration("gui"),"gui_engine":LaunchConfiguration("gui_engine"),
                "panel":"false","navigation":"true","survey_route":"true" if mobility=="survey" else "false",
                "shell":"industrial" if mobility=="survey" else "baseline","report_dir":report}.items())
    else:
        navigation=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(root/"launch/navigation.launch.py")),
            launch_arguments={"gui":LaunchConfiguration("gui"),"gui_engine":LaunchConfiguration("gui_engine"),
                              "map_panel":"false","report_dir":report,"mobility":mobility}.items())
    supervisor=Node(package="radscout_control",executable="mission_supervisor.py",
                    arguments=["--report-dir",report,"--mobility",mobility],output="screen",emulate_tty=True)
    actions=[navigation,
             RegisterEventHandler(OnProcessExit(target_action=supervisor,on_exit=[EmitEvent(event=Shutdown(reason="Mission supervisor exited"))])),
             supervisor]
    if show_panel:
        panel=Node(package="radscout_control",executable="mission_panel.py",
            arguments=["--observe-only",observe_only,"--mobility",mobility],output="screen",emulate_tty=True)
        actions.append(panel)
    return actions

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mobility",default_value="continuous",choices=["standard","continuous","continuous-baseline","dynamic","survey"]),
        DeclareLaunchArgument("gui",default_value="true"),
        DeclareLaunchArgument("gui_engine",default_value="ogre2"),
        DeclareLaunchArgument("panel",default_value="true",choices=["true","false"],description="Display the mission console"),
        DeclareLaunchArgument("automated",default_value="false",choices=["true","false"],
                              description="Read-only display; automated tester owns supervision lease"),
        DeclareLaunchArgument("report_dir",default_value=""),
        OpaqueFunction(function=configure)
    ])
