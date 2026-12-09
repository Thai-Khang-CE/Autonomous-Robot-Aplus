"""Isolated actual robot_state_publisher; no velocity or hardware interfaces."""
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
 return LaunchDescription([Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[{'robot_description':'<robot name="signal_fixture"><link name="base_link"/></robot>','use_sim_time':True}],output='screen')])
