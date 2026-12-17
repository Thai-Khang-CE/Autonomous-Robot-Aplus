"""Gazebo sensor-only benchmark. No Nav2 controller or ROS-to-Gazebo bridge."""
import os
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    sim = Path(get_package_share_directory('robot_aplus_simulation'))
    nav = Path(get_package_share_directory('robot_aplus_navigation'))
    folder = Path(os.environ['GPL_INPUT'])
    model = xacro.process_file(str(sim/'urdf/lpc_simulation.urdf.xacro')).toxml()
    plugin_path = str(sim.parents[1]/'lib') + os.pathsep + os.getenv('GZ_SIM_SYSTEM_PLUGIN_PATH','')
    return LaunchDescription([
        ExecuteProcess(cmd=['gz','sim','-r','-s','--headless-rendering','-v','2',
                            str(folder/(folder.name+'.sdf'))],
                       additional_env={'GZ_SIM_SYSTEM_PLUGIN_PATH':plugin_path}),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description':model}]),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-world','aplus','-name','robot_aplus','-topic','robot_description',
                        '-x','0','-y','0','-z','0.005']),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/lidar@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                        '/model/robot_aplus/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                        '/world/aplus/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
             remappings=[('/lidar','/scan'),('/model/robot_aplus/odometry','/odom'),
                         ('/world/aplus/clock','/clock')],
             parameters=[{'override_timestamps_with_wall_time':True}]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id','map','--child-frame-id','base_footprint']),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(nav/'launch/global_planning.launch.py')),
            launch_arguments={'map':str(folder/(folder.name+'.map.yaml')),
                              'rviz':'false','offline_test':'false','use_sim_time':'false'}.items())
    ])
