#!/usr/bin/env python3
"""Initialize the indoor simulation from its configured spawn with finite prior uncertainty."""
import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import SetInitialPose
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty


def _stamp_key(stamp):
    return (stamp.sec, stamp.nanosec)


def main():
    rclpy.init()
    n = rclpy.create_node('initialize_sim_amcl')
    try:
        x = float(n.declare_parameter('initial_pose_x', 0.0).value)
        y = float(n.declare_parameter('initial_pose_y', 0.0).value)
        yaw = float(n.declare_parameter('initial_pose_yaw', 0.0).value)
        scans = []
        n.create_subscription(
            LaserScan,
            '/scan',
            lambda m: scans.__setitem__(slice(None), [m.header.stamp]),
            qos_profile_sensor_data,
        )

        def call(client, request):
            if not client.wait_for_service(timeout_sec=25):
                raise TimeoutError(client.srv_name)
            f = client.call_async(request)
            rclpy.spin_until_future_complete(n, f, timeout_sec=10)
            if not f.done():
                raise TimeoutError(client.srv_name)
            return f.result()

        state = n.create_client(GetState, '/amcl/get_state')
        deadline = time.monotonic() + 45
        while call(state, GetState.Request()).current_state.id != 3 or not scans:
            if time.monotonic() > deadline:
                raise TimeoutError('AMCL/scan startup')
            rclpy.spin_once(n, timeout_sec=0.15)

        p = PoseWithCovarianceStamped()
        p.header.frame_id = 'map'
        p.header.stamp = scans[-1]
        p.pose.pose.position.x = x
        p.pose.pose.position.y = y
        p.pose.pose.orientation.z = math.sin(yaw / 2.0)
        p.pose.pose.orientation.w = math.cos(yaw / 2.0)
        p.pose.covariance[0] = p.pose.covariance[7] = 0.12 ** 2
        p.pose.covariance[35] = 0.10 ** 2
        call(n.create_client(SetInitialPose, '/set_initial_pose'), SetInitialPose.Request(pose=p))

        update = n.create_client(Empty, '/request_nomotion_update')
        # Synchronize nomotion updates to fresh /scan timestamps (robust under RTF < 1).
        for _ in range(6):
            prev_stamp = _stamp_key(scans[-1])
            wait_end = time.monotonic() + 5.0
            while _stamp_key(scans[-1]) == prev_stamp and time.monotonic() < wait_end:
                rclpy.spin_once(n, timeout_sec=0.05)
            call(update, Empty.Request())
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
