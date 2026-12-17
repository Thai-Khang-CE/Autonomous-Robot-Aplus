"""Start the indoor simulation with observation bridges, AMCL and global planners."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def include(package, filename, arguments):
    source = PathJoinSubstitution([FindPackageShare(package), 'launch', filename])
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(source),
                                    launch_arguments=arguments.items())


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('planner', default_value='both', choices=['both', 'Dijkstra', 'AStar']),
        include('robot_aplus_simulation', 'simulation.launch.py',
                {'world': 'aplus_indoor_world', 'gui': 'false',
                 'simulation_profile': 'lpc', 'observations_only': 'true'}),
        include('robot_aplus_navigation', 'global_planning.launch.py',
                {'localize': 'true', 'auto_init_pose': 'true', 'offline_test': 'false',
                 'use_sim_time': 'true', 'rviz': LaunchConfiguration('rviz'),
                 'planner': LaunchConfiguration('planner')}),
    ])
