"""Serve a static map and the ComputePathToPose action."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _is_true(value):
    return value.strip().lower() in ('true', '1')


def planning_nodes(context):
    offline = _is_true(LaunchConfiguration('offline_test').perform(context))
    localized = _is_true(LaunchConfiguration('localize').perform(context))
    auto_init = _is_true(LaunchConfiguration('auto_init_pose').perform(context))
    if offline and localized:
        raise ValueError('Offline fixture TF and AMCL are mutually exclusive')
    nodes = []
    managed = ['map_server']
    clock = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    if localized:
        nodes.append(Node(package='nav2_amcl', executable='amcl', name='amcl',
                          parameters=[LaunchConfiguration('params_file'), clock], output='screen'))
        if auto_init:
            init_pose = {
                'initial_pose_x': ParameterValue(LaunchConfiguration('initial_pose_x'), value_type=float),
                'initial_pose_y': ParameterValue(LaunchConfiguration('initial_pose_y'), value_type=float),
                'initial_pose_yaw': ParameterValue(LaunchConfiguration('initial_pose_yaw'), value_type=float),
            }
            nodes.append(Node(package='robot_aplus_navigation', executable='initialize_amcl.py',
                              parameters=[clock, init_pose], output='screen'))
        managed.append('amcl')
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                      name='lifecycle_manager_global_planning',
                      parameters=[clock, {'autostart': True,
                                          'node_names': managed + ['planner_server']}], output='screen'))
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory('robot_aplus_navigation'))
    clock = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=str(share / 'config/nav2_params.yaml')),
        DeclareLaunchArgument('map', default_value=str(share / 'maps/aplus_indoor.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument(
            'offline_test', default_value='false', choices=['true', 'false'],
            description='Supply a stationary map-to-base_link TF for map-only tests.'),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            arguments=['--frame-id', 'map', '--child-frame-id', 'base_link'],
            parameters=[clock], condition=IfCondition(LaunchConfiguration('offline_test'))),
        Node(
            package='nav2_map_server', executable='map_server', name='map_server',
            parameters=[clock, {'yaml_filename': LaunchConfiguration('map')}], output='screen'),
        Node(
            package='nav2_planner', executable='planner_server', name='planner_server',
            parameters=[LaunchConfiguration('params_file'), clock], output='screen'),
        DeclareLaunchArgument('localize', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument(
            'auto_init_pose', default_value='false', choices=['true', 'false'],
            description='Run initialize_amcl.py with initial_pose_* (for simulation startup only).'),
        DeclareLaunchArgument('initial_pose_x', default_value='0.0'),
        DeclareLaunchArgument('initial_pose_y', default_value='0.0'),
        DeclareLaunchArgument('initial_pose_yaw', default_value='0.0'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('planner', default_value='both', choices=['Dijkstra', 'AStar', 'both']),
        OpaqueFunction(function=planning_nodes),
        Node(package='robot_aplus_navigation', executable='planning_goal.py',
             parameters=[clock, {'planner': LaunchConfiguration('planner'),
                                 'offline': ParameterValue(LaunchConfiguration('offline_test'), value_type=bool)}],
             output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(share / 'rviz/planning.rviz')],
             parameters=[clock], condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
