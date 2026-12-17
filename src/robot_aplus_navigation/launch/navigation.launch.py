"""Launch the full Nav2 stack (localization + navigation) for robot_aplus."""
from pathlib import Path
from tempfile import NamedTemporaryFile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction,
    RegisterEventHandler, SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml

_BOOL_CHOICES = ['true', 'false', 'True', 'False']


def _as_py_bool(arg_name):
    """Normalize CLI boolean strings to 'True'/'False' for nav2_bringup PythonExpression."""
    return PythonExpression(["'", LaunchConfiguration(arg_name), "'.lower() == 'true'"])


def _as_float_str(arg_name):
    """Format numeric CLI strings with a decimal point so RewrittenYaml keeps float type."""
    return PythonExpression(["f'{float(\"", LaunchConfiguration(arg_name), "\"):.6f}'"])


def _configure_controller(context, *, profiles):
    base = Path(LaunchConfiguration('params_file').perform(context))
    profile = profiles / (LaunchConfiguration('controller').perform(context) + '.yaml')
    params = yaml.safe_load(base.read_text())
    server = params['controller_server']['ros__parameters']
    server['controller_plugins'] = ['FollowPath']
    server['FollowPath'] = yaml.safe_load(profile.read_text())

    with NamedTemporaryFile(mode='w', prefix='aplus_nav_', suffix='.yaml', delete=False) as output:
        yaml.safe_dump(params, output)

    def cleanup(context):
        Path(output.name).unlink(missing_ok=True)

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        SetLaunchConfiguration('controller_params_file', output.name),
    ]


def generate_launch_description():
    navigation_share = Path(get_package_share_directory('robot_aplus_navigation'))
    nav2_share = Path(get_package_share_directory('nav2_bringup'))

    default_map = str(navigation_share / 'maps' / 'aplus_indoor.yaml')
    default_params = str(navigation_share / 'config' / 'nav2_params.yaml')
    default_rviz_config = str(nav2_share / 'rviz' / 'nav2_default_view.rviz')
    bringup_launch = str(nav2_share / 'launch' / 'bringup_launch.py')

    configured_params = RewrittenYaml(
        source_file=LaunchConfiguration('controller_params_file'),
        param_rewrites={
            'amcl.ros__parameters.set_initial_pose': _as_py_bool('set_initial_pose'),
            'amcl.ros__parameters.initial_pose.x': _as_float_str('initial_pose_x'),
            'amcl.ros__parameters.initial_pose.y': _as_float_str('initial_pose_y'),
            'amcl.ros__parameters.initial_pose.yaw': _as_float_str('initial_pose_yaw'),
            'planner_server.ros__parameters.GridBased.allow_unknown': _as_py_bool('slam'),
            'planner_server.ros__parameters.Dijkstra.allow_unknown': _as_py_bool('slam'),
            'planner_server.ros__parameters.AStar.allow_unknown': _as_py_bool('slam'),
        },
        convert_types=True,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=default_map,
            description='Full path to the static map YAML file.',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Full path to the Nav2 parameters YAML file.',
        ),
        DeclareLaunchArgument('slam_params_file',
                              default_value=str(navigation_share / 'config' / 'slam.yaml'),
                              description='SLAM Toolbox parameters YAML.'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            choices=_BOOL_CHOICES,
            description='Use simulation (/clock) time if true.',
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            choices=_BOOL_CHOICES,
            description='Automatically transition Nav2 lifecycle nodes to active.',
        ),
        DeclareLaunchArgument(
            'use_localization',
            default_value='true',
            choices=_BOOL_CHOICES,
            description='Launch localization (AMCL + map_server, or SLAM if slam:=true).',
        ),
        DeclareLaunchArgument(
            'slam',
            default_value='false',
            choices=_BOOL_CHOICES,
            description='Run SLAM instead of static map_server + AMCL.',
        ),
        DeclareLaunchArgument(
            'use_composition',
            default_value='false',
            choices=_BOOL_CHOICES,
            description='Run Nav2 nodes inside a single component container.',
        ),
        DeclareLaunchArgument(
            'log_level',
            default_value='info',
            description='ROS 2 logger level for Nav2 nodes.',
        ),
        DeclareLaunchArgument(
            'set_initial_pose',
            default_value='true',
            choices=_BOOL_CHOICES,
            description='Automatically initialize AMCL from initial_pose_* parameters.',
        ),
        DeclareLaunchArgument(
            'initial_pose_x',
            default_value='0.0',
            description='Initial robot X position in map frame (m) when set_initial_pose:=true.',
        ),
        DeclareLaunchArgument(
            'initial_pose_y',
            default_value='0.0',
            description='Initial robot Y position in map frame (m) when set_initial_pose:=true.',
        ),
        DeclareLaunchArgument(
            'initial_pose_yaw',
            default_value='0.0',
            description='Initial robot yaw in map frame (rad) when set_initial_pose:=true.',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            choices=_BOOL_CHOICES,
            description='Launch RViz2 with full Nav2 view (SetInitialPose and Nav2 Goal).',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=default_rviz_config,
            description='Full path to the RViz2 config file.',
        ),
        DeclareLaunchArgument('controller', default_value='dwb', choices=['dwb', 'mppi', 'rpp'],
                              description='Local controller loaded as FollowPath.'),
        OpaqueFunction(function=_configure_controller,
                       kwargs={'profiles': navigation_share / 'config' / 'controllers'}),
        GroupAction(
            condition=IfCondition(PythonExpression([
                _as_py_bool('slam'), ' and ', _as_py_bool('use_localization')])),
            actions=[IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(navigation_share / 'launch' / 'slam.launch.py')),
                launch_arguments={
                    'slam_params_file': LaunchConfiguration('slam_params_file'),
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'autostart': LaunchConfiguration('autostart'),
                    'log_level': LaunchConfiguration('log_level'),
                }.items(),
            )],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup_launch),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': configured_params,
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'autostart': LaunchConfiguration('autostart'),
                'use_localization': PythonExpression([
                    _as_py_bool('use_localization'), ' and not ', _as_py_bool('slam')]),
                'slam': _as_py_bool('slam'),
                'use_composition': _as_py_bool('use_composition'),
                'log_level': LaunchConfiguration('log_level'),
            }.items(),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', LaunchConfiguration('rviz_config')],
            parameters=[
                {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)},
            ],
            condition=IfCondition(LaunchConfiguration('rviz')),
            output='screen',
        ),
    ])
