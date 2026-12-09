"""One robot, one world; Ctrl+C stops the processes owned by this launch."""
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
import os
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


BUILT_IN_WORLD_NAMES = frozenset(
    {'baseline', 'aplus_indoor_world', 'motion_safety_fixture'}
)
GENERATED_WORLD_ROOTS = frozenset(
    {'navigation_scenarios', 'navigation_scenarios_unique_v3',
     'stage_c_generated', 'stage_c_generated_unique_v3'}
)


def _is_generated_world(world: str) -> bool:
    relative = Path(world)
    return (
        len(relative.parts) == 2
        and relative.parts[0] in GENERATED_WORLD_ROOTS
        and relative.parts[1] not in ('', '.', '..')
        and not relative.suffix
    )


def validate_scan_cadence(
    qualification_scan_hz: str,
    *,
    benchmark_navigation: bool,
    is_generated_world: bool,
) -> None:
    if qualification_scan_hz == '20':
        return
    if (qualification_scan_hz != '30' or not benchmark_navigation
            or not is_generated_world):
        raise ValueError(
            'alternate scan cadence requires an isolated generated Stage C benchmark world'
        )


def resolve_world_path(package_share: Path, world: str) -> Path:
    if world in BUILT_IN_WORLD_NAMES:
        path = package_share / 'worlds' / (world + '.sdf')
    elif _is_generated_world(world):
        relative = Path(world)
        generated_root = package_share / 'worlds' / relative.parts[0]
        path = generated_root / (relative.name + '.sdf')
        if path.parent != generated_root or not path.is_file():
            raise ValueError('unsupported generated Stage C world')
    else:
        raise ValueError('unsupported world')
    if not path.is_file():
        raise ValueError('unsupported world')
    return path.resolve()


def start(context):
    share = Path(get_package_share_directory('robot_aplus_simulation'))
    world = LaunchConfiguration('world').perform(context)
    world_path = resolve_world_path(share, world)
    is_generated_world = _is_generated_world(world)
    gui = LaunchConfiguration('gui').perform(context) == 'true'
    spawn_robot = LaunchConfiguration('spawn_robot').perform(context) == 'true'
    navigation_qualification = (
        LaunchConfiguration('navigation_qualification').perform(context) == 'true'
    )
    benchmark_navigation = (
        LaunchConfiguration('benchmark_navigation').perform(context) == 'true'
    )
    is_validation_world = is_generated_world and '_validation_' in world
    if (navigation_qualification or benchmark_navigation) and (
        not is_generated_world or not spawn_robot or gui
    ):
        raise ValueError(
            'navigation modes are limited to headless generated Stage C worlds'
        )
    isolated_scan = LaunchConfiguration('isolated_scan_bridge').perform(context) == 'true'
    isolated_command = LaunchConfiguration('isolated_command_bridge').perform(context) == 'true'
    if isolated_command and (
        world != 'motion_safety_fixture'
        and not navigation_qualification and not benchmark_navigation
    ):
        raise ValueError('isolated command bridge requires a qualification world')
    if navigation_qualification and benchmark_navigation:
        raise ValueError('navigation qualification and benchmark modes are exclusive')
    if (navigation_qualification or benchmark_navigation) and not (
        isolated_scan and isolated_command
    ):
        raise ValueError('navigation modes require isolated scan and command bridges')
    qualification_scan_rate = (
        world == 'motion_safety_fixture' or navigation_qualification or benchmark_navigation
    )
    qualification_scan_hz = LaunchConfiguration('qualification_scan_hz').perform(context)
    validate_scan_cadence(
        qualification_scan_hz,
        benchmark_navigation=benchmark_navigation,
        is_generated_world=is_generated_world,
    )
    description = xacro.process_file(
        str(share / 'urdf/simulation.urdf.xacro'),
        mappings={
            'motion_qualification': 'true' if world == 'motion_safety_fixture' else 'false',
            'navigation_qualification': 'true' if navigation_qualification else 'false',
            'benchmark_navigation': 'true' if benchmark_navigation else 'false',
            'qualification_scan_rate': 'true' if qualification_scan_rate else 'false',
            'qualification_scan_hz': qualification_scan_hz,
        },
    ).toxml()
    feedback_config = (
        'bridge_policy_feedback.yaml' if isolated_command else
        'bridge_policy_isolated.yaml' if isolated_scan else 'bridge.yaml'
    )
    args = ['gz', 'sim', '-r', '-v', '3']
    if not gui:
        args += ['-s', '--headless-rendering']
    args += ['--gui-config', str(share / 'config/gui.config'),
             str(world_path)]
    plugin_path = str(Path(get_package_share_directory(
        'robot_aplus_simulation')).parents[1] / 'lib')
    env = dict(os.environ)
    env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = plugin_path +\
        os.pathsep + env.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')
    actions = [
        ExecuteProcess(cmd=args, output='screen', additional_env=env),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description, 'use_sim_time': True}], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': str(share / 'config' / feedback_config), 'use_sim_time': True}],
             output='screen'),
    ]
    if isolated_command:
        command_env = {**os.environ,
                       'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
                       'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SYSTEM_DEFAULT',
                       'FASTRTPS_DEFAULT_PROFILES_FILE': str(
                           share / 'config/supervisor_fastdds_loopback.xml')}
        for variable in ('FASTDDS_DEFAULT_PROFILES_FILE', 'FASTDDS_ENVIRONMENT_FILE',
                         'SKIP_DEFAULT_XML'):
            command_env.pop(variable, None)
        actions.append(Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            name='qualification_command_bridge', env=command_env,
            parameters=[{'config_file': str(share / 'config/bridge_policy_command.yaml')}],
            output='screen',
        ))
    if spawn_robot:
        start_x = LaunchConfiguration('start_x').perform(context)
        start_y = LaunchConfiguration('start_y').perform(context)
        start_yaw = LaunchConfiguration('start_yaw').perform(context)
        actions.append(Node(package='ros_gz_sim', executable='create',
                            arguments=['-world', 'aplus', '-name', 'robot_aplus',
                                       '-topic', 'robot_description',
                                       '-x', start_x, '-y', start_y, '-z', '0.005',
                                       '-Y', start_yaw], output='screen'))
    if isolated_scan:
        actions.append(Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            arguments=['/lidar@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                       '--ros-args', '-r', '/lidar:=/scan'],
            output='screen',
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='aplus_indoor_world'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('isolated_scan_bridge', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('isolated_command_bridge', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('navigation_qualification', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('benchmark_navigation', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('qualification_scan_hz', default_value='20', choices=['20', '30']),
        DeclareLaunchArgument('spawn_robot', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('start_x', default_value='0'),
        DeclareLaunchArgument('start_y', default_value='0'),
        DeclareLaunchArgument('start_yaw', default_value='0'),
        OpaqueFunction(function=start),
    ])
