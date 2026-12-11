"""One robot, one world; Ctrl+C stops the processes owned by this launch."""
from pathlib import Path

import yaml
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
import os
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    share = Path(get_package_share_directory('robot_aplus_simulation'))
    world = LaunchConfiguration('world').perform(context)
    if world not in ('baseline', 'aplus_indoor_world'):
        raise ValueError('world must be baseline or aplus_indoor_world')
    description = xacro.process_file(str(share / 'urdf/simulation.urdf.xacro')).toxml()
    gui = LaunchConfiguration('gui').perform(context) == 'true'
    args = ['gz', 'sim', '-r', '-v', '3']
    if gui:
        args += ['--gui-config', str(share / 'config/gui.config')]
    else:
        args += ['-s', '--headless-rendering']
    args.append(str(share / 'worlds' / (world + '.sdf')))
    plugin_path = str(Path(get_package_share_directory(
        'robot_aplus_simulation')).parents[1] / 'lib')
    env = dict(os.environ)
    env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = plugin_path + \
        os.pathsep + env.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')
    bridge_file = share / 'config/bridge.yaml'
    bridge_params = {'use_sim_time': True}
    bridge_args = []
    remaps = []
    if LaunchConfiguration('observations_only').perform(context) == 'true':
        for route in yaml.safe_load(bridge_file.read_text()):
            if route['direction'] == 'GZ_TO_ROS':
                topic = route['gz_topic_name']
                bridge_args.append(f"{topic}@{route['ros_type_name']}[{route['gz_type_name']}")
                remaps.append((topic, route['ros_topic_name']))
    else:
        bridge_params['config_file'] = str(bridge_file)
    return [
        ExecuteProcess(cmd=args, output='screen', additional_env=env),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description, 'use_sim_time': True}], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=bridge_args, remappings=remaps, parameters=[bridge_params],
             output='screen'),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-world', 'aplus', '-name', 'robot_aplus', '-topic', 'robot_description',
                        '-x', '0', '-y', '0', '-z', '0.005'], output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('observations_only', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('world', default_value='aplus_indoor_world'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=start),
    ])
