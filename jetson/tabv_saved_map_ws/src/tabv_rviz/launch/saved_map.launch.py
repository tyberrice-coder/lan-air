"""Open a handheld OcTree map and plan in the mapping session's global frame."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from tabv_rviz.saved_octomap import MAX_GRID_CELLS


def start(context):
    path = Path(LaunchConfiguration('map_file').perform(context)).expanduser().resolve()
    if not path.is_file() or path.suffix.lower() != '.bt':
        raise ValueError(f'Pass an existing OctoMap .bt file with map_file:=... ({path})')
    # Keep the display server isolated from any live OctoMap server and sensor feeds.
    view = Path(get_package_share_directory('tabv_rviz')) / 'rviz' / 'saved_map.rviz'
    floor = LaunchConfiguration('floor_z').perform(context)
    horizon = float(LaunchConfiguration('prediction_horizon').perform(context))
    max_cells = int(LaunchConfiguration('max_map_cells').perform(context))
    return [
        Node(package='octomap_server', executable='octomap_server_node', namespace='tabv_saved_map',
             output='screen', parameters=[{'frame_id': 'global', 'octomap_path': str(path)}],
             condition=IfCondition(LaunchConfiguration('publish_map')),
             on_exit=Shutdown(reason='Saved map display server stopped')),
        Node(package='tabv_rviz', executable='saved_map_planner', output='screen',
             parameters=[{'map_file': str(path), 'floor_z': ParameterValue(floor, value_type=str),
                          'prediction_horizon': horizon, 'max_map_cells': max_cells}],
             on_exit=Shutdown(reason='Saved map planner stopped')),
        Node(package='rviz2', executable='rviz2', name='saved_map_rviz', output='screen',
             arguments=['-d', str(view)], condition=IfCondition(LaunchConfiguration('rviz')),
             on_exit=Shutdown(reason='Saved map RViz closed')),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_file', description='Saved D435i OctoMap binary (.bt)'),
        DeclareLaunchArgument('floor_z', default_value='pick',
                              description='Global Z of the flat floor surface, or pick in RViz'),
        DeclareLaunchArgument('prediction_horizon', default_value='5.0'),
        DeclareLaunchArgument('max_map_cells', default_value=str(MAX_GRID_CELLS),
                              description='Maximum dense bounding-grid cell count for this machine'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('publish_map', default_value=LaunchConfiguration('rviz'),
                              description='Serve the .bt file on /tabv_saved_map for RViz'),
        OpaqueFunction(function=start),
    ])
