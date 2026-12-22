"""Launch the original mock inspection hall and physics-controlled quadruped."""
from pathlib import Path
import os
import tempfile
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, EmitEvent, LogInfo, LogError, TimerAction)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def configure(context):
    desc=Path(get_package_share_directory('radscout_description'))
    bringup=Path(get_package_share_directory('radscout_bringup'))
    world=Path(get_package_share_directory('radscout_gazebo'))/'worlds'/'inspection_hall.sdf'
    gui=LaunchConfiguration('gui').perform(context).lower() in ('true','1','yes')
    rviz=LaunchConfiguration('rviz').perform(context).lower() in ('true','1','yes')
    cam=LaunchConfiguration('camera').perform(context).lower() in ('true','1','yes')
    doc=xacro.process_file(str(desc/'urdf'/'radscout.urdf.xacro'),mappings={
        'controller_config':str(bringup/'config'/'controllers.yaml'),
        'camera_enabled':'true' if cam else 'false'})
    xml=doc.toxml()
    # Both Gazebo and robot_state_publisher get exactly the same generated model.
    fd,path=tempfile.mkstemp(prefix='radscout_',suffix='.urdf')
    with os.fdopen(fd,'w') as out:out.write(xml)
    def cleanup(event,ctx):
        try:os.unlink(path)
        except FileNotFoundError:pass
        return []
    def chain(next_action,label):
        def handle(event,ctx):
            if event.returncode!=0:
                return [LogError(msg=f'{label} exited with {event.returncode}; stopping launch. Review terminal.'),EmitEvent(event=Shutdown(reason=f'{label} failed'))]
            return [LogInfo(msg=f'{label} completed'),next_action]
        return handle

    # GUI optional. Gazebo's EGL headless rendering supports GPU-based lidar
    # where the local graphics driver provides it; camera can be disabled.
    args=f'-r -v 3 "{world}"' if gui else f'-s -r --headless-rendering -v 3 "{world}"'
    gz=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(get_package_share_directory('ros_gz_sim'))/'launch'/'gz_sim.launch.py')),launch_arguments={'gz_args':args}.items())
    rsp=Node(package='robot_state_publisher',executable='robot_state_publisher',name='robot_state_publisher',
             parameters=[{'robot_description':xml,'use_sim_time':True}],output='screen')
    bridge=Node(package='ros_gz_bridge',executable='parameter_bridge',name='radscout_bridge',
                parameters=[{'config_file':str(bringup/'config'/'bridge.yaml'),'use_sim_time':True}],output='screen')
    spawn=Node(package='ros_gz_sim',executable='create',name='spawn_radscout',
               arguments=['-world','radscout_training','-file',path,'-name','radscout','-x','0','-y','0','-z','0.385'],
               output='screen')
    js=Node(package='controller_manager',executable='spawner',name='spawn_joint_states',
            arguments=['joint_state_broadcaster','--controller-manager','/controller_manager','--controller-manager-timeout','90','--switch-timeout','30'],output='screen')
    pc=Node(package='controller_manager',executable='spawner',name='spawn_position_controller',
            arguments=['position_controller','--controller-manager','/controller_manager','--controller-manager-timeout','90','--switch-timeout','30'],output='screen')
    config=str(bringup/'config'/'parameters.yaml')
    adapter=Node(package='radscout_control',executable='state_adapter',name='radscout_state_adapter',parameters=[{'use_sim_time':True}],output='screen')
    gait=Node(package='radscout_control',executable='radscout_control_node',name='radscout_gait',parameters=[config],output='screen')
    supervisor=Node(package='radscout_safety',executable='radscout_safety_node',name='radscout_supervisor',parameters=[config],output='screen')
    sensor=Node(package='radscout_radiation',executable='radscout_radiation_node',name='radscout_radiation',parameters=[config],output='screen')
    mission=Node(package='radscout_mission',executable='radscout_mission_node',name='radscout_mission',parameters=[config],output='screen')
    after=[gait,supervisor,sensor,mission]
    if rviz:after.append(Node(package='rviz2',executable='rviz2',name='rviz2',arguments=['-d',str(bringup/'rviz'/'radscout.rviz')],parameters=[{'use_sim_time':True}],output='screen'))
    def controllers_ready(event,ctx):
        if event.returncode!=0:return [LogError(msg='Position controller failed; stopping launch.'),EmitEvent(event=Shutdown(reason='controller failed'))]
        return [LogInfo(msg='Controllers activated; launching simulation-only stack. Motion remains disabled.'),*after]
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=cleanup)),
        RegisterEventHandler(OnProcessExit(target_action=spawn,on_exit=chain(js,'Robot spawn'))),
        RegisterEventHandler(OnProcessExit(target_action=js,on_exit=chain(pc,'Joint-state broadcaster'))),
        RegisterEventHandler(OnProcessExit(target_action=pc,on_exit=controllers_ready)),
        gz,rsp,bridge,adapter,TimerAction(period=4.0,actions=[spawn]),
    ]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui',default_value='true',description='Open Gazebo GUI; false uses headless rendering'),
        DeclareLaunchArgument('rviz',default_value='false',description='Open RViz2 alongside Gazebo'),
        DeclareLaunchArgument('camera',default_value='false',description='Enable optional 320x240 camera; lidar always enabled'),
        OpaqueFunction(function=configure)
    ])
