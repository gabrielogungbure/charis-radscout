"""Launch the minimal world paused and import the unactuated RadScout model."""
from pathlib import Path
import os
import tempfile

from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogError, LogInfo,
    OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
import xacro


def configure(context):
    description = Path(get_package_share_directory("radscout_description"))
    world = Path(get_package_share_directory("radscout_gazebo")) / "worlds" / "baseline.sdf"
    spawner = Path(get_package_prefix("radscout_gazebo")) / "lib" / "radscout_gazebo" / "spawn_paused.py"
    gui = LaunchConfiguration("gui").perform(context).lower()
    if gui not in ("true", "false"):
        raise ValueError("gui must be true or false")
    document = xacro.process_file(str(description / "urdf" / "radscout.urdf.xacro")).toxml()
    fd, urdf = tempfile.mkstemp(prefix="radscout_v02_", suffix=".urdf")
    with os.fdopen(fd, "w", encoding="utf-8") as output:
        output.write(document)

    def cleanup(_context):
        Path(urdf).unlink(missing_ok=True)
        return []

    # Intentionally omit -r: the world must start paused. No controller exists.
    gz_args = ["gz", "sim", "-v", "3"]
    if gui == "false":
        gz_args.append("-s")
    gz_args.append(str(world))
    gazebo = ExecuteProcess(cmd=gz_args, output="screen", name="radscout_gazebo")
    spawn = ExecuteProcess(
        cmd=[str(spawner), "--file", urdf], output="screen", name="radscout_paused_spawn"
    )

    def spawn_exit(event, _context):
        if event.returncode != 0:
            return [
                LogError(msg="Paused import failed; stopping the launch. Inspect the terminal output."),
                EmitEvent(event=Shutdown(reason="RadScout import failed")),
            ]
        return [LogInfo(msg="Import accepted. Keep physics paused; no actuators or controller yet.")]

    return [
        SetEnvironmentVariable(name="GZ_PARTITION", value=LaunchConfiguration("partition")),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=spawn_exit)),
        RegisterEventHandler(OnProcessExit(
            target_action=gazebo,
            on_exit=[EmitEvent(event=Shutdown(reason="Gazebo exited"))],
        )),
        gazebo, spawn,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="Launch the Gazebo GUI"),
        DeclareLaunchArgument("partition", default_value="radscout_v02",
                              description="Dedicated Gazebo transport partition"),
        OpaqueFunction(function=configure),
    ])
