from pathlib import Path
from launch import LaunchDescription
from launch.actions import ExecuteProcess

def generate_launch_description():
 return LaunchDescription([ExecuteProcess(cmd=['/usr/bin/python3',str(Path(__file__).with_name('signal_child.py'))],output='screen')])
