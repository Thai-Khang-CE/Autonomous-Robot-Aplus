"""Read-only ROS inputs shared by the independent supervisor and policy worker."""

from collections import deque
from threading import Lock, Thread
import math
import subprocess
import sys
from time import monotonic

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan as ScanMessage
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from robot_aplus_rl.command_supervisor import COMMAND_FRAME, SafetyFeedback
from robot_aplus_rl.offline_control import OfflineInputs, SensorStamp
from robot_aplus_rl.scan_observation import LaserScan, PlanarGoal, PlanarPose

ODOM_FRAME = "odom"
FOOTPRINT_FRAME = "base_footprint"
LIDAR_FRAME = "lidar_link"
WATCHDOG_STATUS = "/model/robot_aplus/command_watchdog/status"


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
    def __init__(self, node: Node, *, monitor_gazebo_clock: bool = False,
                 goal_topic: str = "/goal_pose") -> None:
        self._node = node
        self._gazebo = None
        self._gazebo_clock_lock = Lock()
        self._gazebo_last_sim_time = None
        self._gazebo_clock_received_at = None
        self._gazebo_epoch_events = 0
        self._gazebo_epoch_applied = 0
        self._gazebo_clock_publishers = None
        self._gazebo_topology_checked_at = None
        self._gazebo_topology_process = None
        self._gazebo_topology_thread = None
        self._scan = None
        self._odom = deque(maxlen=8)
        self._goal = None
        self._sim_time = None
        self._clock_advanced_at = None
        self._clock_recovery_pending = True
        self._stable_clock_ticks = 0
        self._epoch_started_at = monotonic()
        self._clock_epoch = 0
        self._reset_status_seen = False
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, node)
        node.create_subscription(ScanMessage, "/scan", self._on_scan, qos_profile_sensor_data)
        node.create_subscription(Odometry, "/odom", self._on_odom, qos_profile_sensor_data)
        node.create_subscription(Clock, "/clock", self._on_clock, qos_profile_sensor_data)
        node.create_subscription(String, WATCHDOG_STATUS, self._on_downstream_status, 10)
        if not goal_topic.startswith("/"):
            raise ValueError("goal topic must be absolute")
        node.create_subscription(PoseStamped, goal_topic, self._on_goal, 1)
        if monitor_gazebo_clock:
            from gz.msgs10.clock_pb2 import Clock as GazeboClock
            from gz.transport13 import Node as GazeboNode

            self._gazebo = GazeboNode()
            if not self._gazebo.subscribe(
                GazeboClock, "/world/aplus/clock", self._on_gazebo_clock
            ):
                raise RuntimeError("Gazebo world clock subscription failed")
            # Gazebo topic_info can block for seconds. Isolate its Python
            # binding so it cannot hold the supervisor process's GIL.
            self._gazebo_topology_process = subprocess.Popen(
                [sys.executable, "-u", "-m", "robot_aplus_rl.gz_clock_topology_monitor"],
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1,
            )
            self._gazebo_topology_thread = Thread(target=self._read_gazebo_topology, daemon=True)
            self._gazebo_topology_thread.start()

    def close(self) -> None:
        if self._gazebo is not None:
            if self._gazebo_topology_process is not None:
                self._gazebo_topology_process.terminate()
                try:
                    self._gazebo_topology_process.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    self._gazebo_topology_process.kill()
                    self._gazebo_topology_process.wait(timeout=2.0)
            if self._gazebo_topology_thread is not None:
                self._gazebo_topology_thread.join(timeout=2.0)
            self._gazebo.unsubscribe("/world/aplus/clock")

    def _read_gazebo_topology(self) -> None:
        assert self._gazebo_topology_process is not None
        assert self._gazebo_topology_process.stdout is not None
        for line in self._gazebo_topology_process.stdout:
            try:
                stamp, count = line.split()
                checked_at, publishers = float(stamp), int(count)
                if publishers < 0 or checked_at > monotonic():
                    continue
            except (ValueError, OverflowError):
                continue
            with self._gazebo_clock_lock:
                self._gazebo_clock_publishers = publishers
                self._gazebo_topology_checked_at = checked_at

    def _on_gazebo_clock(self, message) -> None:
        stamp = message.sim
        now = monotonic()
        valid = stamp.sec >= 0 and 0 <= stamp.nsec < 1_000_000_000
        value = stamp.sec + stamp.nsec / 1_000_000_000 if valid else None
        with self._gazebo_clock_lock:
            if value is None or (
                self._gazebo_last_sim_time is not None
                and value < self._gazebo_last_sim_time
            ):
                self._gazebo_epoch_events += 1
            self._gazebo_last_sim_time = value
            self._gazebo_clock_received_at = now

    def _apply_gazebo_clock_events(self) -> bool:
        if self._gazebo is None:
            return True
        with self._gazebo_clock_lock:
            events = self._gazebo_epoch_events
            received_at = self._gazebo_clock_received_at
        if events != self._gazebo_epoch_applied:
            self._gazebo_epoch_applied = events
            self._invalidate_epoch()
        # A missing or stalled world clock cannot authorize a new arm.
        return received_at is not None and 0.0 <= monotonic() - received_at <= 0.3

    def _on_scan(self, message: ScanMessage) -> None:
        self._scan = message, SensorStamp(stamp_seconds(message.header.stamp), monotonic())

    def _on_odom(self, message: Odometry) -> None:
        self._odom.append((message, SensorStamp(stamp_seconds(message.header.stamp), monotonic())))

    def _on_goal(self, message: PoseStamped) -> None:
        self._goal = message

    def _invalidate_epoch(self) -> None:
        self._epoch_started_at = monotonic()
        self._clock_epoch += 1
        self._clock_recovery_pending = True
        self._stable_clock_ticks = 0
        self._sim_time = None
        self._clock_advanced_at = None
        self._scan = None
        self._odom.clear()
        self._goal = None
        self._tf.clear()

    def _on_downstream_status(self, message: String) -> None:
        is_reset = message.data.split(" ", 1)[0] == "reset"
        if is_reset and not self._reset_status_seen:
            # The ROS clock subscriber can miss the zero sample while a reset
            # blocks callbacks; the simulator-side latch remains observable.
            if not (self._clock_recovery_pending and self._clock_epoch > 0):
                self._invalidate_epoch()
        self._reset_status_seen = is_reset

    def _on_clock(self, message: Clock) -> None:
        stamp = message.clock
        if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
            self._invalidate_epoch()
            self._sim_time = None
            self._clock_advanced_at = None
            return
        sim_time = stamp_seconds(stamp)
        if self._sim_time is not None and sim_time < self._sim_time:
            self._invalidate_epoch()
        if self._sim_time is None or sim_time > self._sim_time:
            self._clock_advanced_at = monotonic()
            if self._clock_recovery_pending:
                self._stable_clock_ticks += 1
                if self._stable_clock_ticks >= 3:
                    self._clock_recovery_pending = False
        self._sim_time = sim_time

    def snapshot(self) -> SafetyFeedback:
        started_at = monotonic()
        has_fresh_gazebo_clock = self._apply_gazebo_clock_events()
        gazebo_clock_at = monotonic()
        inputs, has_tf = self._sample()
        sample_at = monotonic()
        ros_publishers = self._node.count_publishers("/clock")
        ros_graph_at = monotonic()
        if self._gazebo is None:
            clock_publishers = ros_publishers
        else:
            with self._gazebo_clock_lock:
                gazebo_publishers = self._gazebo_clock_publishers
                checked_at = self._gazebo_topology_checked_at
            has_fresh_topology = (
                checked_at is not None and 0.0 <= monotonic() - checked_at <= 0.4
            )
            clock_publishers = (
                1 if has_fresh_topology and ros_publishers == gazebo_publishers == 1 else 0
            )
        finished_at = monotonic()
        if finished_at - started_at > 0.10:
            self._node.get_logger().warning(
                f"input_snapshot_health wall={finished_at:.9f} "
                f"gazebo_clock_ms={(gazebo_clock_at - started_at) * 1000:.3f} "
                f"sample_tf_ms={(sample_at - gazebo_clock_at) * 1000:.3f} "
                f"ros_graph_ms={(ros_graph_at - sample_at) * 1000:.3f} "
                f"gazebo_graph_ms={(finished_at - ros_graph_at) * 1000:.3f}"
            )
        return SafetyFeedback(
            inputs, self._sim_time, self._clock_advanced_at, has_tf,
            self._clock_recovery_pending or self._reset_status_seen or not has_fresh_gazebo_clock,
            self._clock_epoch,
            clock_publishers, self._epoch_started_at,
            ros_clock_publisher_count=ros_publishers,
            gazebo_clock_publisher_count=(
                gazebo_publishers if self._gazebo is not None else None
            ),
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
        # A stamped odometry message can reach DDS before its /clock tick.
        # Keep its original reception time and wait for the authoritative clock.
        for odom, pose_stamp in reversed(self._odom):
            if self._sim_time is None or pose_stamp.sim_time > self._sim_time:
                continue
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
