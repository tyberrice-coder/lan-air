"""Launch the offline kinematic robot, ray-cast depth sensor and RViz."""
import atexit
import fcntl
import os
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction
from launch.conditions import IfCondition
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from tabv_rviz.model import Config


def claim_ros_domain(context, view):
    # Both the Windows shortcut and a terminal enter here. Keep the descriptor
    # in the launch process until it exits, including while ROS nodes shut down.
    domain = int(context.environment.get('ROS_DOMAIN_ID', '0'))
    path = f'/tmp/tabv-rviz-{os.getuid()}-domain-{domain}.lock'
    lock = os.open(path, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW | os.O_CLOEXEC, 0o600)
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        os.close(lock)
        raise RuntimeError(f'ROS_DOMAIN_ID={domain} 已有一套 TABV 仿真正在运行。') from None
    atexit.register(os.close, lock)
    # A browser viewer can attach later, including to a headless simulation.
    os.ftruncate(lock, 0)
    os.write(lock, view.encode('ascii'))


def close_launch(event, context):
    if not context.is_shutdown:
        return [EmitEvent(event=Shutdown(reason='TABV RViz closed'))]
    return []


def start_navigation(context, share, parameters):
    mode = LaunchConfiguration('navigation').perform(context)
    scene = LaunchConfiguration('scene').perform(context)
    if mode == 'tabv':
        executable, view = 'predictive_demo', 'predictive.rviz'
    elif mode == 'camera':
        executable, view = 'camera_demo', 'camera.rviz'
    else:
        executable, view = 'demo', 'forest.rviz' if scene == 'tabv' else 'demo.rviz'
    claim_ros_domain(context, view)
    options = {}
    if mode == 'known_map':
        options['map_file'] = ParameterValue(LaunchConfiguration('map_file'), value_type=str)
    if mode != 'known_map':
        options['local_resolution'] = ParameterValue(LaunchConfiguration('local_resolution'), value_type=float)
    if mode == 'tabv':
        for name in ('prediction_horizon', 'replan_period'):
            options[name] = ParameterValue(LaunchConfiguration(name), value_type=float)
    return [
        Node(package='tabv_rviz', executable=executable, output='screen', parameters=[parameters, options]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(share/'rviz'/view)],
             condition=IfCondition(LaunchConfiguration('rviz')), on_exit=close_launch),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('tabv_rviz'))
    robot = ET.parse(share / 'urdf' / 'robot.urdf').getroot()
    # Keep the CAD base's inertia on a child link, with an inertialess ROS root.
    ET.SubElement(robot, 'link', name='base_link')
    mount = ET.SubElement(robot, 'joint', name='cad_base_mount', type='fixed')
    ET.SubElement(mount, 'parent', link='base_link')
    ET.SubElement(mount, 'child', link='base')
    urdf = ET.tostring(robot, encoding='unicode')
    args = [
        DeclareLaunchArgument('scene', default_value='tabv',
                              choices=['tabv', 'gate_wall', 'detour', 'open']),
        DeclareLaunchArgument('map_file', default_value='',
                              description='Optional capture from the original TABV global cloud'),
        DeclareLaunchArgument('navigation', default_value='tabv', choices=['tabv', 'camera', 'known_map']),
        DeclareLaunchArgument('camera_pitch_down_deg', default_value=PythonExpression(
            ["'12.0' if '", LaunchConfiguration('navigation'), "' == 'camera' else '0.0'"]),
            description='Virtual front camera mounting angle below horizontal (degrees)'),
        DeclareLaunchArgument('local_resolution', default_value='0.10',
                              description='Depth occupancy voxel edge length in metres'),
        DeclareLaunchArgument('prediction_horizon', default_value='5.0',
                              description='Spatial prediction horizon in metres (tabv mode)'),
        DeclareLaunchArgument('replan_period', default_value='1.0',
                              description='Nominal replan interval in seconds (tabv mode)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='false',
                              description='Run the predefined route immediately instead of waiting for 2D Goal Pose'),
        DeclareLaunchArgument('playback', default_value='1.0'),
    ]
    parameters = {
        'scene': LaunchConfiguration('scene'),
        'autostart': ParameterValue(LaunchConfiguration('autostart'), value_type=bool),
        'playback': ParameterValue(LaunchConfiguration('playback'), value_type=float),
    }
    defaults = Config()
    for name in vars(defaults):
        value = str(getattr(defaults, name))
        args.append(DeclareLaunchArgument(name, default_value=value))
        parameters[name] = ParameterValue(LaunchConfiguration(name), value_type=type(getattr(defaults, name)))
    return LaunchDescription(args + [
        OpaqueFunction(function=start_navigation, args=[share, parameters]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str)}]),
        Node(package='tabv_rviz', executable='sim_depth', output='screen',
             parameters=[{'scene': LaunchConfiguration('scene'),
                          'publish_scene': ParameterValue(PythonExpression(
                              ["'", LaunchConfiguration('navigation'), "' == 'tabv'"]), value_type=bool),
                          'map_file': ParameterValue(LaunchConfiguration('map_file'), value_type=str),
                          'pitch_down_deg': ParameterValue(LaunchConfiguration('camera_pitch_down_deg'), value_type=float)}]),
    ])
