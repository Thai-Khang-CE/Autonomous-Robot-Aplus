"""Start synchronous SLAM Toolbox and a self-managed map saver."""
import math
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def validate_slam_params(context):
    path = Path(LaunchConfiguration('slam_params_file').perform(context))
    params = yaml.safe_load(path.read_text())
    if not isinstance(params, dict) or not isinstance(params.get('slam_toolbox'), dict):
        raise ValueError(f'{path} must contain slam_toolbox.ros__parameters')
    if not isinstance(params['slam_toolbox'].get('ros__parameters'), dict):
        raise ValueError(f'{path} must contain slam_toolbox.ros__parameters')
    mapper = params['slam_toolbox']['ros__parameters']
    filename = mapper.get('map_file_name', '')
    if filename:
        for suffix in ('.posegraph', '.data'):
            graph_file = Path(str(filename) + suffix)
            if not graph_file.is_file():
                raise FileNotFoundError(graph_file)
        pose = mapper.get('map_start_pose', [])
        if pose:
            if len(pose) != 3 or not all(math.isfinite(value) for value in pose):
                raise ValueError('map_start_pose must contain finite [x, y, yaw]')
        elif not mapper.get('map_start_at_dock', False):
            raise ValueError('Resuming a graph requires map_start_pose or map_start_at_dock')
    return []


def generate_launch_description():
    share = Path(get_package_share_directory('robot_aplus_navigation'))
    upstream = Path(get_package_share_directory('slam_toolbox')) / 'launch' / 'online_sync_launch.py'
    clock = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    autostart = ParameterValue(LaunchConfiguration('autostart'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('slam_params_file', default_value=str(share / 'config' / 'slam.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false', 'True', 'False']),
        DeclareLaunchArgument('autostart', default_value='true', choices=['true', 'false', 'True', 'False']),
        DeclareLaunchArgument('log_level', default_value='info'),
        OpaqueFunction(function=validate_slam_params),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(upstream)),
            launch_arguments={
                'slam_params_file': LaunchConfiguration('slam_params_file'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'autostart': LaunchConfiguration('autostart'),
                'use_lifecycle_manager': 'false',
            }.items(),
        ),
        Node(
            package='nav2_map_server', executable='map_saver_server', name='map_saver',
            parameters=[LaunchConfiguration('slam_params_file'),
                        {'use_sim_time': clock, 'autostart_node': autostart}],
            arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
            output='screen',
        ),
    ])
