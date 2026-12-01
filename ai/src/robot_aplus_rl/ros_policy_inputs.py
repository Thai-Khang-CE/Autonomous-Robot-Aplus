"""Read-only ROS inputs shared by the independent supervisor and policy worker."""

from collections import deque
import math
from time import monotonic

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan as ScanMessage
from tf2_ros import Buffer, TransformException, TransformListener

from robot_aplus_rl.command_supervisor import COMMAND_FRAME, SafetyFeedback
from robot_aplus_rl.offline_control import OfflineInputs, SensorStamp
from robot_aplus_rl.scan_observation import LaserScan, PlanarGoal, PlanarPose

ODOM_FRAME = "odom"
FOOTPRINT_FRAME = "base_footprint"
LIDAR_FRAME = "lidar_link"


def stamp_seconds(stamp) -> float:
    return stamp.sec + stamp.nanosec / 1_000_000_000


def _planar_yaw(rotation) -> float:
    x, y, z, w = rotation.x, rotation.y, rotation.z, rotation.w
    if abs(x) > 1e-6 or abs(y) > 1e-6 or not math.isclose(
        math.hypot(x, y, z, w), 1.0, abs_tol=1e-6
    ):
        raise ValueError("expected a normalized planar quaternion")
    return math.atan2(2 * w * z, 1 - 2 * z * z)


class RosPolicyInputs:
    def __init__(self, node: Node) -> None:
        self._scan = None
        self._odom = deque(maxlen=8)
        self._goal = None
        self._sim_time = None
        self._clock_advanced_at = None
        self._has_clock_rewound = False
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, node)
        node.create_subscription(ScanMessage, "/scan", self._on_scan, qos_profile_sensor_data)
        node.create_subscription(Odometry, "/odom", self._on_odom, qos_profile_sensor_data)
        node.create_subscription(Clock, "/clock", self._on_clock, qos_profile_sensor_data)
        node.create_subscription(PoseStamped, "/goal_pose", self._on_goal, 1)

    def _on_scan(self, message: ScanMessage) -> None:
        self._scan = message, SensorStamp(stamp_seconds(message.header.stamp), monotonic())

    def _on_odom(self, message: Odometry) -> None:
        self._odom.append((message, SensorStamp(stamp_seconds(message.header.stamp), monotonic())))

    def _on_goal(self, message: PoseStamped) -> None:
        self._goal = message

    def _on_clock(self, message: Clock) -> None:
        sim_time = stamp_seconds(message.clock)
        if self._sim_time is None or sim_time > self._sim_time:
            self._clock_advanced_at = monotonic()
        if self._sim_time is not None and sim_time < self._sim_time:
            self._has_clock_rewound = True
        self._sim_time = sim_time

    def snapshot(self) -> SafetyFeedback:
        inputs, has_tf = self._sample()
        return SafetyFeedback(
            inputs, self._sim_time, self._clock_advanced_at, has_tf, self._has_clock_rewound
        )

    def _sample(self) -> tuple[OfflineInputs | None, bool]:
        if self._scan is None or not self._odom or self._goal is None:
            return None, True
        scan, scan_stamp = self._scan
        odom, pose_stamp = self._odom[-1]
        goal = self._goal
        if (
            scan.header.frame_id != LIDAR_FRAME or odom.header.frame_id != ODOM_FRAME
            or odom.child_frame_id != FOOTPRINT_FRAME or goal.header.frame_id != ODOM_FRAME
            or min(scan_stamp.sim_time, pose_stamp.sim_time) <= 0.0
        ):
            return None, False
        try:
            mount = self._tf.lookup_transform(
                COMMAND_FRAME, LIDAR_FRAME, Time.from_msg(scan.header.stamp)
            ).transform
            if not (
                abs(mount.translation.x) <= 1e-6 and abs(mount.translation.y) <= 1e-6
                and abs(_planar_yaw(mount.rotation)) <= 1e-6
            ):
                return None, False
        except (TransformException, ValueError):
            return None, False
        # Odom can arrive before its matching dynamic TF. Use the newest paired
        # sample without blocking or substituting a transform from another time.
        for odom, pose_stamp in reversed(self._odom):
            if (odom.header.frame_id != ODOM_FRAME or odom.child_frame_id != FOOTPRINT_FRAME
                    or pose_stamp.sim_time <= 0.0):
                continue
            try:
                self._tf.lookup_transform(ODOM_FRAME, COMMAND_FRAME, Time.from_msg(odom.header.stamp))
                yaw = _planar_yaw(odom.pose.pose.orientation)
                break
            except (TransformException, ValueError):
                continue
        else:
            return None, False
        pose_xy = odom.pose.pose.position
        goal_xy = goal.pose.position
        return OfflineInputs(
            LaserScan(
                scan.header.frame_id, scan.ranges, scan.angle_min, scan.angle_increment,
                scan.range_min, scan.range_max, scan.angle_max,
            ),
            scan_stamp,
            PlanarPose(ODOM_FRAME, pose_xy.x, pose_xy.y, yaw),
            pose_stamp,
            PlanarGoal(ODOM_FRAME, goal_xy.x, goal_xy.y),
        ), True
