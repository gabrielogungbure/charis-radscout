"""Launch the standing experiment with the body initially supported."""
from pathlib import Path
import shutil
import subprocess
import tempfile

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
    pose_stream = LaunchConfiguration("pose_stream").perform(context).lower()
    if pose_stream not in ("true", "false"):
        raise ValueError("pose_stream must be true or false")
    desc = Path(get_package_share_directory("radscout_description"))
    control = Path(get_package_share_directory("radscout_control"))
    gazebo = Path(get_package_share_directory("radscout_gazebo"))
    generator = Path(get_package_prefix("radscout_control")) / "lib/radscout_control/build_standing.py"
    tmp = Path(tempfile.mkdtemp(prefix="radscout_standing_"))
    try:
        command = [str(generator), "--description", str(desc / "urdf/radscout.urdf.xacro"),
                        "--nominal", str(desc / "config/nominal_pose.json"),
                        "--controllers", str(control / "config/fixture_controllers.yaml"),
                        "--baseline", str(gazebo / "worlds/baseline.sdf"),
                        "--output", str(tmp)]
        if pose_stream == "true":
            command.append("--pose-stream")
        subprocess.run(command, check=True, timeout=90)
        description = (tmp / "standing.urdf").read_text()
    except BaseException:
        shutil.rmtree(tmp, ignore_errors=True)
        raise

    def cleanup(_context):
        shutil.rmtree(tmp, ignore_errors=True)
        return []

    # Unlike the unactuated v0.2 world, this world initially has a detachable support.
    # The test runner controls when support is released; launch never releases it.
    gz_args = ["gz", "sim", "-r", "-v", "3"]
    if gui == "false":
        gz_args.append("-s")
    gz_args.append(str(tmp / "standing.sdf"))
    sim = ExecuteProcess(cmd=gz_args, output="screen", name="standing_sim", emulate_tty=True)
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               output="screen", parameters=[{"robot_description": description, "use_sim_time": True}],
               remappings=[("joint_states", "/joint_state_broadcaster/joint_states")])
    bridge_arguments = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]
    if pose_stream == "true":
        bridge_arguments.append("/radscout/standing/body_odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry")
    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
                  arguments=bridge_arguments)
    spawner = Node(package="controller_manager", executable="spawner", output="screen",
                   arguments=["joint_state_broadcaster", "fixture_trajectory", "-c",
                              "/controller_manager", "--controller-manager-timeout", "90",
                              "--switch-timeout", "20"])

    def spawn_exit(event, _context):
        if event.returncode:
            return [LogInfo(msg="ERROR: standing controller activation failed."),
                    EmitEvent(event=Shutdown(reason="Standing controller activation failed"))]
        return [LogInfo(msg="Standing controllers active. Body supported; run the explicit release test.")]

    return [
        SetEnvironmentVariable(name="ROS_DOMAIN_ID", value="78"),
        SetEnvironmentVariable(name="ROS_AUTOMATIC_DISCOVERY_RANGE", value="LOCALHOST"),
        SetEnvironmentVariable(name="GZ_PARTITION", value="radscout_standing"),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=spawn_exit)),
        RegisterEventHandler(OnProcessExit(target_action=sim,
            on_exit=[EmitEvent(event=Shutdown(reason="Standing simulator exited"))])),
        rsp, bridge, sim, spawner,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="Start graphical supported-standing experiment"),
        DeclareLaunchArgument("pose_stream", default_value="false", description="Publish the simulator body pose for step acceptance"),
        OpaqueFunction(function=configure),
    ])
