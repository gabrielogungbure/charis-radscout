"""Launch the standing experiment with the body initially supported."""
from pathlib import Path
import json
import xml.etree.ElementTree as ET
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
    shell = LaunchConfiguration("shell").perform(context)
    gui = LaunchConfiguration("gui").perform(context).lower()
    if gui not in ("true", "false"):
        raise ValueError("gui must be true or false")
    gui_engine = LaunchConfiguration("gui_engine").perform(context).lower()
    if gui_engine not in ("ogre2","ogre"):
        raise ValueError("gui_engine must be ogre2 or ogre")
    pose_stream = LaunchConfiguration("pose_stream").perform(context).lower()
    if pose_stream not in ("true", "false"):
        raise ValueError("pose_stream must be true or false")
    walk_course = LaunchConfiguration("walk_course").perform(context).lower()
    teleop = LaunchConfiguration("teleop").perform(context).lower()
    if teleop not in ("true","false") or (teleop=="true" and (walk_course=="true" or pose_stream!="true")):
        raise ValueError("teleop requires pose stream without a fixed course")
    balance = LaunchConfiguration("balance").perform(context).lower()
    if balance not in ("true","false") or (balance=="true" and (teleop=="true" or walk_course=="true" or pose_stream!="true")):
        raise ValueError("balance requires an isolated pose stream, without walking")
    dynamic=LaunchConfiguration("dynamic").perform(context).lower()
    if dynamic not in ("true","false") or (dynamic=="true" and balance!="true"):
        raise ValueError("Dynamic servo needs isolated balance world")
    navigation=LaunchConfiguration("navigation").perform(context).lower()
    if navigation not in ("false","true") or (navigation=="true" and teleop!="true" and dynamic!="true"):
        raise ValueError("Navigation requires compact teleoperation or dynamic drive")
    adaptive=LaunchConfiguration("adaptive").perform(context).lower()
    if adaptive not in ("true","false") or (adaptive=="true" and (teleop!="true" or balance=="true")):
        raise ValueError("Adaptive sensor mode requires teleoperation")
    walk_profile = LaunchConfiguration("walk_profile").perform(context)
    if walk_profile not in ("short","wide","long","reverse","left","right"):
        raise ValueError("walk_profile must be short, wide, long, reverse, left or right")
    if walk_course not in ("true", "false") or (walk_course=="true" and pose_stream!="true"):
        raise ValueError("walk_course requires pose_stream:=true")
    desc = Path(get_package_share_directory("radscout_description"))
    control = Path(get_package_share_directory("radscout_control"))
    gazebo = Path(get_package_share_directory("radscout_gazebo"))
    generator = Path(get_package_prefix("radscout_control")) / "lib/radscout_control/build_standing.py"
    scripts = Path(get_package_prefix("radscout_control")) / "lib/radscout_control"
    sys.path.insert(0, str(scripts))
    from session_guard import acquire
    acquire("78", "radscout_standing")
    tmp = Path(tempfile.mkdtemp(prefix="radscout_standing_"))
    try:
        command = [str(generator), "--description", str(desc / "urdf/radscout.urdf.xacro"),
                        "--nominal", str(desc / "config/nominal_pose.json"),
                        "--controllers", str(control / "config/fixture_controllers.yaml"),
                        "--baseline", str(gazebo / "worlds/baseline.sdf"),
                        "--output", str(tmp), "--shell",shell,"--gui-engine", gui_engine, "--walk-profile", walk_profile]
        if pose_stream == "true":
            command.append("--pose-stream")
        if walk_course=="true":
            command.append("--walk-course")
        if teleop=="true":
            command.append("--teleop")
        if balance=="true":
            command.append("--balance")
        if dynamic=="true":
            command.append("--dynamic")
        if navigation=="true":
            command.append("--navigation")
        if adaptive=="true":
            command.append("--adaptive")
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
    sim = ExecuteProcess(cmd=[str(scripts / "managed_gazebo.py"), *gz_args], output="screen", name="standing_sim", emulate_tty=True)
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               output="screen", parameters=[{"robot_description": description, "use_sim_time": True}],
               remappings=[("joint_states", "/joint_state_broadcaster/joint_states")])
    bridge_arguments = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]
    if pose_stream == "true":
        bridge_arguments.append("/radscout/standing/body_odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry")
    if walk_course=="true" or teleop=="true" or balance=="true":
        # Use exact generated sensor link names, not assumptions about SDF lumping.
        mapping=[
            dict(ros_topic_name="/clock",gz_topic_name="/clock",ros_type_name="rosgraph_msgs/msg/Clock",gz_type_name="gz.msgs.Clock",direction="GZ_TO_ROS"),
            dict(ros_topic_name="/radscout/standing/body_odometry",gz_topic_name="/radscout/standing/body_odometry",ros_type_name="nav_msgs/msg/Odometry",gz_type_name="gz.msgs.Odometry",direction="GZ_TO_ROS")]
        robot=ET.parse(tmp/"standing.sdf").find("world/model[@name='radscout']")
        for link in robot.findall("link"):
            for sensor in link.findall("sensor[@type='contact']"):
                name=sensor.get("name")
                leg=name[:2]
                topic=f"/world/radscout_standing/model/radscout/link/{link.get('name')}/sensor/{name}/contact"
                mapping.append(dict(ros_topic_name=f"/radscout/walk/contact/{leg}",gz_topic_name=topic,
                                    ros_type_name="ros_gz_interfaces/msg/Contacts",gz_type_name="gz.msgs.Contacts",direction="GZ_TO_ROS"))
        if len(mapping)!=6:
            raise ValueError("Expected four contact streams")
        if teleop=="true" or balance=="true":
            # Keep the native Gazebo publisher alive for the entire session.
            # The operator verifies ROS discovery, pose transition and contacts.
            mapping.append(dict(ros_topic_name="/radscout/teleop/release",
                                gz_topic_name="/radscout/standing/release",
                                ros_type_name="std_msgs/msg/Empty",gz_type_name="gz.msgs.Empty",
                                direction="ROS_TO_GZ",lazy=False,subscriber_queue=1))
        if balance=="true" or adaptive=="true":
            mapping.append(dict(ros_topic_name="/radscout/balance/imu",gz_topic_name="/radscout/balance/imu",
                                ros_type_name="sensor_msgs/msg/Imu",gz_type_name="gz.msgs.IMU",direction="GZ_TO_ROS"))
        config=tmp/"bridge.json"
        config.write_text(json.dumps(mapping))
        bridge=Node(package="ros_gz_bridge",executable="parameter_bridge",output="screen",
                    parameters=[{"config_file":str(config)}])
    else:
        bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
                      arguments=bridge_arguments)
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
            return [LogInfo(msg="ERROR: standing controller activation failed."),
                    EmitEvent(event=Shutdown(reason="Standing controller activation failed"))]
        return [LogInfo(msg="Standing controllers active. Body supported; run the explicit release test.")]

    return [
        SetEnvironmentVariable(name="ROS_DOMAIN_ID", value="78"),
        SetEnvironmentVariable(name="ROS_AUTOMATIC_DISCOVERY_RANGE", value="LOCALHOST"),
        SetEnvironmentVariable(name="GZ_PARTITION", value="radscout_standing"),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        RegisterEventHandler(OnProcessExit(target_action=ready, on_exit=ready_exit)),
        RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=spawn_exit)),
        RegisterEventHandler(OnProcessExit(target_action=sim,
            on_exit=[EmitEvent(event=Shutdown(reason="Standing simulator exited"))])),
        rsp, bridge, sim, ready,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="Start graphical supported-standing experiment"),
        DeclareLaunchArgument("gui_engine", default_value="ogre2", description="GUI rendering engine: ogre2 or ogre"),
        DeclareLaunchArgument("pose_stream", default_value="false", description="Publish the simulator body pose for step acceptance"),
        DeclareLaunchArgument("walk_profile",default_value="short",description="Course profile: short, wide, long, reverse, left or right"),
        DeclareLaunchArgument("navigation",default_value="false"),
        DeclareLaunchArgument("adaptive",default_value="false"),
        DeclareLaunchArgument("dynamic",default_value="false",choices=["true","false"]),
        DeclareLaunchArgument("balance",default_value="false",description="Isolated IMU posture-control experiment"),
        DeclareLaunchArgument("teleop",default_value="false",description="Open driving arena; no target distance"),
        DeclareLaunchArgument("walk_course",default_value="false",description="Add visual distance scale and streamed contacts"),
        DeclareLaunchArgument("shell",default_value="baseline",choices=["baseline","industrial"]),
        OpaqueFunction(function=configure),
    ])
