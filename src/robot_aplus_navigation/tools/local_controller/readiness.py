"""Wait for fresh scan transforms before resetting AMCL."""
import os
import subprocess
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from lifecycle import startup

rclpy.init()
node = rclpy.create_node('bench_readiness')
buf = Buffer()
listener = TransformListener(buf, node)
stamps = []
node.create_subscription(LaserScan, '/scan', lambda m: stamps.append(Time.from_msg(m.header.stamp)),
                         qos_profile_sensor_data)


def wait_for_tf():
    deadline = time.monotonic()+12
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.2)
        if (len(stamps) >= 4 and buf.can_transform('map', 'lidar_link', stamps[-2])
                and buf.can_transform('odom', 'base_footprint', stamps[-2])):
            print('Ready at', stamps[-2].nanoseconds, flush=True)
            return
    raise TimeoutError('AMCL scan TF not ready')


def prepare_navigation():
    if '--initialize' in sys.argv:
        log = sys.argv[sys.argv.index('--initialize')+1]
        with open(log, 'w') as output:
            subprocess.run(
                ['ros2', 'run', 'robot_aplus_navigation', 'initialize_amcl.py',
                 '--ros-args', '-p', 'use_sim_time:=true', '-p', 'initial_pose_x:='+os.environ['LPC_X'],
                 '-p', 'initial_pose_y:='+os.environ['LPC_Y']],
                stdout=output, stderr=subprocess.STDOUT, timeout=45, check=True)
    wait_for_tf()


if '--startup' in sys.argv:
    startup(node, prepare_navigation)
wait_for_tf()
node.destroy_node()
rclpy.shutdown()
