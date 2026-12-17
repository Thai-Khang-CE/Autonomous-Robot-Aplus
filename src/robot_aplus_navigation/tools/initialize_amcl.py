#!/usr/bin/env python3
"""Initialize the indoor simulation from its configured spawn with finite prior uncertainty."""
import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import SetInitialPose
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty


def _stamp_key(stamp):
    return (stamp.sec, stamp.nanosec)


def _wait_for_pose(node, poses, previous, timeout=5.0):
    """Wait for a pose from a newer scan, not just an accepted service request."""
    deadline = time.monotonic() + timeout
    while not poses or poses[-1] <= previous:
        if time.monotonic() >= deadline:
            raise TimeoutError('No fresh /amcl_pose during stationary initialization')
        rclpy.spin_once(node, timeout_sec=0.05)
    return poses[-1]


def _fresh_pose(node, poses, scans, previous, request_update, timeout=5.0):
    """Recover a delayed scan without repeating SetInitialPose or accepting stale data."""
    deadline = time.monotonic() + timeout
    last_scan = _stamp_key(scans[-1])
    for attempt in range(3):
        remaining = max(0., deadline - time.monotonic())
        try:
            return _wait_for_pose(node, poses, previous,
                                  timeout=remaining if attempt == 2 else min(1.5, remaining))
        except TimeoutError:
            current = _stamp_key(scans[-1])
            if attempt == 2 or time.monotonic() >= deadline:
                raise
            if current > last_scan:
                node.get_logger().warning(
                    f'No newer /amcl_pose after {previous}, scan {current}. '
                    'Requesting a stationary update.')
                request_update()
                last_scan = current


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

        poses = []
        pose_sub = n.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            lambda m: poses.__setitem__(slice(None), [_stamp_key(m.header.stamp)]),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

        def call(client, request, *, service_timeout=25.0, timeout=10.0):
            if not client.wait_for_service(timeout_sec=service_timeout):
                raise TimeoutError(client.srv_name)
            f = client.call_async(request)
            rclpy.spin_until_future_complete(n, f, timeout_sec=timeout)
            if not f.done():
                f.cancel()
                raise TimeoutError(client.srv_name)
            return f.result()

        state = n.create_client(GetState, '/amcl/get_state')
        deadline = time.monotonic() + 45
        # Discovery can succeed before the first lifecycle reply can be delivered.
        # Retry only the read-only state query, never the pose reset.
        while time.monotonic() < deadline:
            if not rclpy.ok():
                return
            try:
                response = call(state, GetState.Request(), service_timeout=2.0, timeout=2.0)
            except TimeoutError:
                continue
            if response.current_state.id == 3 and scans and pose_sub.get_publisher_count():
                break
            rclpy.spin_once(n, timeout_sec=0.15)
        else:
            raise TimeoutError('AMCL lifecycle, /scan or /amcl_pose publisher unavailable')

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
        # Wait until AMCL processes a scan before issuing the first update.
        # Repeated requests before the next scan can collapse into one update.
        def request_update():
            call(update, Empty.Request(), service_timeout=2.0, timeout=2.0)

        latest = _fresh_pose(n, poses, scans, _stamp_key(p.header.stamp), request_update, timeout=10.0)
        for _ in range(6):
            request_update()
            latest = _fresh_pose(n, poses, scans, latest, request_update)
        n.get_logger().info('Received six stationary AMCL updates')
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
