"""One robot, one world; Ctrl+C stops the processes owned by this launch."""
from pathlib import Path

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
import os
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


BUILT_IN_WORLD_NAMES = frozenset(
    {'baseline', 'aplus_indoor_world', 'motion_safety_fixture',
     'dynamic_single_crossing', 'dynamic_parallel_crossings',
     'dynamic_perimeter_patrol', 'dynamic_bottleneck',
     'dynamic_warehouse_aisles', 'dynamic_staggered_crossings',
     'dynamic_four_quadrant_patrols', 'dynamic_offset_doorways',
     'dynamic_island_detours', 'dynamic_mixed_speed_lanes',
     'dynamic_retail_cross_aisles', 'dynamic_loading_bays'}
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


def make_simulator_environment(
    environment: dict[str, str],
    plugin_directory: Path,
    rendering_backend: str,
    adapter_name: str,
    software_render_threads: int = 0,
) -> dict[str, str]:
    """Scope an explicitly selected renderer and loader workaround to Gazebo."""
    env = dict(environment)
    if type(software_render_threads) is not int or software_render_threads not in (0, 2):
        raise ValueError('software renderer threads must be 0 (inherited) or 2 (measured candidate)')
    if software_render_threads:
        if (rendering_backend != 'auto'
                or env.get('GALLIUM_DRIVER', 'llvmpipe') != 'llvmpipe'
                or env.get('ROBOT_APLUS_D3D12_KEEPALIVE')):
            raise ValueError('software thread cap cannot be combined with a hardware renderer')
        env['LP_NUM_THREADS'] = str(software_render_threads)
    if rendering_backend == 'auto':
        return env
    if rendering_backend != 'wsl_d3d12':
        raise ValueError('unsupported rendering backend')
    if not adapter_name.strip() or any(value in adapter_name for value in ('\0', '\n', '\r')):
        raise ValueError('WSL rendering adapter name must be nonempty and single-line')
    driver = Path('/usr/lib/wsl/lib/libd3d12core.so')
    keepalive = plugin_directory / 'librender_driver_keepalive.so'
    if not driver.is_file() or not keepalive.is_file():
        raise ValueError('WSL D3D12 requires the existing driver and installed keepalive helper')
    env.pop('LIBGL_ALWAYS_SOFTWARE', None)
    env['GALLIUM_DRIVER'] = 'd3d12'
    env['MESA_D3D12_DEFAULT_ADAPTER_NAME'] = adapter_name
    env['ROBOT_APLUS_D3D12_KEEPALIVE'] = '1'
    existing = env.get('LD_PRELOAD', '').strip()
    if str(keepalive) not in existing.replace(':', ' ').split():
        env['LD_PRELOAD'] = (existing + ' ' + str(keepalive)).strip()
    return env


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
    observations_only = LaunchConfiguration('observations_only').perform(context) == 'true'
    lpc_profile = LaunchConfiguration('simulation_profile').perform(context) == 'lpc'
    if observations_only and (isolated_scan or isolated_command):
        raise ValueError('observations_only is incompatible with isolated Stage C bridges')
    if lpc_profile and (world == 'motion_safety_fixture' or navigation_qualification
                        or benchmark_navigation or isolated_scan or isolated_command):
        raise ValueError('the LPC profile is incompatible with Stage C and motion qualification')
    source_stamps_enabled = 'ROBOT_APLUS_SOURCE_DEADLINE_NS' in os.environ
    if source_stamps_enabled and not (benchmark_navigation and isolated_command):
        raise ValueError('stamped final commands require isolated benchmark-mode verification')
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
    description_file = 'lpc_simulation.urdf.xacro' if lpc_profile else 'simulation.urdf.xacro'
    description = xacro.process_file(
        str(share / 'urdf' / description_file),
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
    env = make_simulator_environment(
        dict(os.environ), Path(plugin_path),
        LaunchConfiguration('rendering_backend').perform(context),
        LaunchConfiguration('wsl_renderer_adapter').perform(context),
        int(LaunchConfiguration('software_render_threads').perform(context)),
    )
    env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = plugin_path +\
        os.pathsep + env.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')
    bridge_params = {'use_sim_time': True}
    bridge_args = []
    bridge_remappings = []
    if observations_only:
        routes = yaml.safe_load((share / 'config' / feedback_config).read_text())
        for route in routes:
            if route['direction'] == 'GZ_TO_ROS':
                topic = route['gz_topic_name']
                bridge_args.append(f"{topic}@{route['ros_type_name']}[{route['gz_type_name']}")
                bridge_remappings.append((topic, route['ros_topic_name']))
    else:
        bridge_params['config_file'] = str(share / 'config' / feedback_config)
    actions = [
        ExecuteProcess(cmd=args, output='screen', env=env),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description, 'use_sim_time': True}], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=bridge_args, remappings=bridge_remappings, parameters=[bridge_params],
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
        command_config = (
            'bridge_policy_stamped_command.yaml' if source_stamps_enabled else
            'bridge_policy_command.yaml'
        )
        actions.append(Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            name='qualification_command_bridge', env=command_env,
            parameters=[{'config_file': str(share / 'config' / command_config)}],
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
        DeclareLaunchArgument('simulation_profile', default_value='stage_c', choices=['stage_c', 'lpc']),
        DeclareLaunchArgument('observations_only', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rendering_backend', default_value='auto', choices=['auto', 'wsl_d3d12']),
        DeclareLaunchArgument('wsl_renderer_adapter', default_value='Intel'),
        DeclareLaunchArgument('software_render_threads', default_value='0', choices=['0', '2']),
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
