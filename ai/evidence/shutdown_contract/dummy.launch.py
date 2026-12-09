from launch import LaunchDescription
from launch.actions import ExecuteProcess
from pathlib import Path
import sys

def generate_launch_description():
 return LaunchDescription([ExecuteProcess(cmd=[sys.executable,str(Path(__file__).with_name('dummy_child.py'))],output='screen')])
