"""Start a fresh, headless Gazebo world with an instrumented robot."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('robot_aplus_simulation'))
    base = Path(os.environ['LPC_ROOT'])
    plugin_path = str(share.parents[1] / 'lib')
    # Allow the transport sender to retain a burst of floor contacts while
    # the observer drains its matching receive queue.
    env = {
        'GZ_TRANSPORT_SNDHWM': '30000',
        'GZ_SIM_SYSTEM_PLUGIN_PATH': plugin_path + os.pathsep +
        os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''),
    }
    return LaunchDescription([
        ExecuteProcess(cmd=['gz', 'sim', '-s', '-r', '--headless-rendering',
                            '--seed', os.environ['LPC_SEED'], os.environ['LPC_WORLD']],
                       additional_env=env, output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': (base / 'robot.urdf').read_text(),
                          'use_sim_time': True}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': str(share / 'config/bridge.yaml'),
                          'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-world', 'aplus', '-name', 'robot_aplus',
                        '-file', str(base / 'instrumented.sdf'),
                        '-x', os.environ['LPC_X'], '-y', os.environ['LPC_Y'], '-z', '0.005']),
    ])
