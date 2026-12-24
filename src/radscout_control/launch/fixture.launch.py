"""Activate simulation-only controllers in a permanently anchored test world."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import sys

from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def configure(context):
    gui = LaunchConfiguration("gui").perform(context).lower()
    if gui not in ("true", "false"):
        raise ValueError("gui must be true or false")
    desc = Path(get_package_share_directory("radscout_description"))
    control = Path(get_package_share_directory("radscout_control"))
    gazebo = Path(get_package_share_directory("radscout_gazebo"))
    generator = Path(get_package_prefix("radscout_control")) / "lib/radscout_control/build_fixture.py"
    scripts = Path(get_package_prefix("radscout_control")) / "lib/radscout_control"
    sys.path.insert(0, str(scripts))
    from session_guard import acquire
    acquire("77", "radscout_fixture")
    tmp = Path(tempfile.mkdtemp(prefix="radscout_fixture_"))
    try:
        subprocess.run([str(generator), "--description", str(desc / "urdf/radscout.urdf.xacro"),
                        "--nominal", str(desc / "config/nominal_pose.json"),
                        "--controllers", str(control / "config/fixture_controllers.yaml"),
                        "--baseline", str(gazebo / "worlds/baseline.sdf"),
                        "--output", str(tmp)], check=True, timeout=90)
        description = (tmp / "fixture.urdf").read_text()
    except BaseException:
        shutil.rmtree(tmp, ignore_errors=True)
        raise

    def cleanup(_context):
        shutil.rmtree(tmp, ignore_errors=True)
        return []

    # Unlike the unactuated v0.2 world, this world has a verified fixed anchor.
    # Physics has to advance for controller-manager updates and feedback.
    gz_args = ["gz", "sim", "-r", "-v", "3"]
    if gui == "false":
        gz_args.append("-s")
    gz_args.append(str(tmp / "fixture.sdf"))
    sim = ExecuteProcess(cmd=[str(scripts / "managed_gazebo.py"), *gz_args], output="screen", name="fixture_sim", emulate_tty=True)
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               output="screen", parameters=[{"robot_description": description, "use_sim_time": True}],
               remappings=[("joint_states", "/joint_state_broadcaster/joint_states")])
    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
                  arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"])
    ready = Node(package="radscout_control", executable="hardware_ready.py", output="screen", emulate_tty=True)
    spawner = Node(package="controller_manager", executable="spawner", output="screen",
                   arguments=["joint_state_broadcaster", "fixture_trajectory", "-c",
                              "/controller_manager", "--controller-manager-timeout", "90",
                              "--switch-timeout", "20"])

    def ready_exit(event, context):
        if context.is_shutdown:
            return []
        if event.returncode:
            return [LogInfo(msg="ERROR: simulated hardware was not ready; controllers not spawned."),
                    EmitEvent(event=Shutdown(reason="Hardware readiness failed"))]
        return [spawner]

    def spawn_exit(event, _context):
        if _context.is_shutdown:
            return []
        if event.returncode:
            return [LogInfo(msg="ERROR: fixture controller activation failed."),
                    EmitEvent(event=Shutdown(reason="Fixture controller activation failed"))]
        return [LogInfo(msg="Fixture controllers active. Body fixed; ready for explicit joint test.")]

    return [
        SetEnvironmentVariable(name="ROS_DOMAIN_ID", value="77"),
        SetEnvironmentVariable(name="ROS_AUTOMATIC_DISCOVERY_RANGE", value="LOCALHOST"),
        SetEnvironmentVariable(name="GZ_PARTITION", value="radscout_fixture"),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        RegisterEventHandler(OnProcessExit(target_action=ready, on_exit=ready_exit)),
        RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=spawn_exit)),
        RegisterEventHandler(OnProcessExit(target_action=sim,
            on_exit=[EmitEvent(event=Shutdown(reason="Fixture simulator exited"))])),
        rsp, bridge, sim, ready,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="Start graphical fixed-base fixture"),
        OpaqueFunction(function=configure),
    ])
