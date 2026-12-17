"""Read-only ROS inputs shared by the independent supervisor and policy worker."""

from collections import deque
from pathlib import Path
from threading import Lock, Thread
import math
import subprocess
import sys
from time import monotonic, monotonic_ns, thread_time_ns

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan as ScanMessage
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener

from robot_aplus_rl.command_trace import trace_event
from robot_aplus_rl.gz_topology_probe_trace import (
    GazeboTopologyParentReadTrace, current_thread_schedstat,
)
from robot_aplus_rl.gz_clock_status import (
    MAX_CLOCK_STATUS_AGE_NS, parse_clock_status_line,
)
from robot_aplus_rl.command_supervisor import COMMAND_FRAME, SafetyFeedback
from robot_aplus_rl.offline_control import OfflineInputs, SensorStamp
from robot_aplus_rl.scan_observation import LaserScan, PlanarGoal, PlanarPose
from robot_aplus_rl.map_localization import (
    LocalizationContract, LocalizationCorrection, MapOdomEstimate,
    goal_in_odometry_frame, localization_covariance_is_valid, message_publisher_gid,
    localization_correction_is_discontinuous, localization_rejection_reason,
)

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
        self._monitor_gazebo_clock = monitor_gazebo_clock
        self._gazebo_clock_lock = Lock()
        self._gazebo_last_sim_time_ns = None
        self._gazebo_clock_received_ns = None
        self._gazebo_clock_emitted_ns = None
        self._gazebo_clock_sequence = 0
        self._gazebo_clock_epoch = 0
        self._gazebo_clock_epoch_transition = None
        self._gazebo_clock_valid = False
        self._gazebo_clock_boot_id = None
        self._gazebo_clock_monitor_fault = None
        self._gazebo_clock_fault_applied = False
        self._gazebo_epoch_applied = 0
        self._gazebo_clock_publishers = None
        self._gazebo_topology_checked_at = None
        self._gazebo_topology_process = None
        self._gazebo_topology_thread = None
        self._gazebo_clock_monitor_process = None
        self._gazebo_clock_monitor_thread = None
        self._gazebo_clock_monitor_closing = False
        self._scan = None
        self._odom = deque(maxlen=8)
        self._goal = None
        self._goal_received_at = None
        self._sim_time = None
        self._sim_time_ns = None
        self._epoch_started_sim_ns = None
        self._clock_advanced_at = None
        self._clock_recovery_pending = True
        self._stable_clock_ticks = 0
        self._epoch_started_at = monotonic()
        self._clock_epoch = 0
        self._reset_status_seen = False
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, node)
        self._localization_assisted = node.declare_parameter("amcl_goal_assistance_enabled", False).value is True
        self._localization_contract = LocalizationContract()
        self._localization_transforms = deque(maxlen=16)
        self._localization_poses = deque(maxlen=16)
        self._localization_correction_cache = None
        self._localization_gid = None
        self._localization_pose_gid = None
        self._localization_tf_source_gids = set()
        self._localization_pose_source_gids = set()
        self._localization_gid_stable_since = None
        self._localization_restart_required = False
        self._last_localization_monitor_fault = None
        self._localization_invalid_source = False
        self._localization_invalid_pose = False
        self._last_localization_diagnostic = None
        self._localization_reason = "disabled" if not self._localization_assisted else "localization_missing"
        self._localization_measurement_status = None
        self._localization_probe = None
        self._localization_endpoint_snapshots = {}
        self._localization_subscription_status = None
        if self._localization_assisted:
            self._amcl_transform_tolerance_s = node.declare_parameter(
                "amcl_transform_tolerance_s", 1.0
            ).value
            if (type(self._amcl_transform_tolerance_s) is not float
                    or not math.isfinite(self._amcl_transform_tolerance_s)
                    or not 0.0 < self._amcl_transform_tolerance_s <= 1.0):
                raise ValueError("AMCL TF postdate tolerance must match a validated configuration in (0, 1] s")
            self._start_localization_probe()
        node.create_subscription(ScanMessage, "/scan", self._on_scan, qos_profile_sensor_data)
        node.create_subscription(Odometry, "/odom", self._on_odom, qos_profile_sensor_data)
        node.create_subscription(Clock, "/clock", self._on_clock, qos_profile_sensor_data)
        node.create_subscription(String, WATCHDOG_STATUS, self._on_downstream_status, 10)
        if not goal_topic.startswith("/"):
            raise ValueError("goal topic must be absolute")
        node.create_subscription(PoseStamped, goal_topic, self._on_goal, 1)
        if monitor_gazebo_clock:
            try:
                self._gazebo_clock_boot_id = Path(
                    "/proc/sys/kernel/random/boot_id"
                ).read_text(encoding="ascii").strip()
            except OSError as error:
                self._gazebo_clock_monitor_fault = f"boot_id_unavailable:{error}"
            if self._gazebo_clock_boot_id:
                # Isolate the Gazebo Python callback from the ROS supervisor GIL.
                self._gazebo_clock_monitor_process = subprocess.Popen(
                    [sys.executable, "-u", "-m", "robot_aplus_rl.gz_clock_status_monitor"],
                    stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1,
                )
                self._gazebo_clock_monitor_thread = Thread(
                    target=self._read_gazebo_clock_status, daemon=True
                )
                self._gazebo_clock_monitor_thread.start()
            # Gazebo topic_info can block for seconds; keep it in its existing
            # isolated probe because topology alone never authorizes an arm.
            self._gazebo_topology_process = subprocess.Popen(
                [sys.executable, "-u", "-m", "robot_aplus_rl.gz_clock_topology_monitor"],
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1,
            )
            self._gazebo_topology_thread = Thread(target=self._read_gazebo_topology, daemon=True)
            self._gazebo_topology_thread.start()

    def close(self) -> None:
        with self._gazebo_clock_lock:
            self._gazebo_clock_monitor_closing = True
        if self._localization_probe is not None:
            self._localization_probe.close()
        for process in (
            self._gazebo_clock_monitor_process,
            self._gazebo_topology_process,
        ):
            if process is None:
                continue
            process.terminate()
            try:
                process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=2.0)
        for thread in (
            self._gazebo_clock_monitor_thread,
            self._gazebo_topology_thread,
        ):
            if thread is not None:
                thread.join(timeout=2.0)

    def _set_gazebo_clock_monitor_fault(self, reason: str) -> None:
        with self._gazebo_clock_lock:
            if self._gazebo_clock_monitor_fault is not None:
                return
            self._gazebo_clock_monitor_fault = reason
            status = {
                "sequence": self._gazebo_clock_sequence,
                "epoch": self._gazebo_clock_epoch,
                "valid": self._gazebo_clock_valid,
                "sim_time_ns": self._gazebo_last_sim_time_ns,
                "epoch_transition": self._gazebo_clock_epoch_transition,
            }
        process = self._gazebo_clock_monitor_process
        trace_event(
            "gazebo_clock_monitor_fault_latched",
            fault=reason,
            monitor_pid=process.pid if process is not None else None,
            monitor_boot_id=self._gazebo_clock_boot_id,
            native_status=status,
            worker_clock_epoch=self._clock_epoch,
            worker_ros_sim_time_ns=self._sim_time_ns,
            watchdog_reset_status_seen=self._reset_status_seen,
        )

    def _record_gazebo_clock_status(self, row: dict) -> None:
        with self._gazebo_clock_lock:
            if row["sequence"] <= self._gazebo_clock_sequence:
                raise ValueError("Gazebo clock monitor sequence did not advance")
            if row["epoch"] < self._gazebo_clock_epoch:
                raise ValueError("Gazebo clock monitor epoch moved backwards")
            previous = {
                "sequence": self._gazebo_clock_sequence,
                "epoch": self._gazebo_clock_epoch,
                "valid": self._gazebo_clock_valid,
                "sim_time_ns": self._gazebo_last_sim_time_ns,
            }
            first_status = self._gazebo_clock_sequence == 0
            epoch_transition = row.get("epoch_transition")
            changed = (
                first_status or row["epoch"] != self._gazebo_clock_epoch
                or row["valid"] != self._gazebo_clock_valid
            )
            self._gazebo_clock_sequence = row["sequence"]
            self._gazebo_clock_epoch = row["epoch"]
            self._gazebo_clock_epoch_transition = epoch_transition
            self._gazebo_clock_received_ns = row["received_monotonic_ns"]
            self._gazebo_clock_emitted_ns = row["emitted_monotonic_ns"]
            self._gazebo_clock_valid = row["valid"]
            self._gazebo_last_sim_time_ns = row["sim_time_ns"]
            current = {
                "sequence": row["sequence"],
                "epoch": row["epoch"],
                "valid": row["valid"],
                "sim_time_ns": row["sim_time_ns"],
                "received_monotonic_ns": row["received_monotonic_ns"],
                "emitted_monotonic_ns": row["emitted_monotonic_ns"],
                "epoch_transition": epoch_transition,
                "boot_id": row.get("boot_id"),
                "pid": row.get("pid"),
            }
        if changed:
            trace_event(
                "gazebo_clock_status_transition_observed",
                transition_kind=("initial_status" if first_status else
                                 "epoch_change" if row["epoch"] != previous["epoch"] else
                                 "validity_change"),
                previous_native_status=previous,
                current_native_status=current,
                worker_clock_epoch=self._clock_epoch,
                worker_ros_sim_time_ns=self._sim_time_ns,
                watchdog_reset_status_seen=self._reset_status_seen,
            )

    def _read_gazebo_clock_status(self) -> None:
        process = self._gazebo_clock_monitor_process
        if process is None or process.stdout is None:
            self._set_gazebo_clock_monitor_fault("clock_monitor_output_unavailable")
            return
        previous_sequence = 0
        previous_epoch = 0
        stale_count = 0
        first_stale = None
        maximum_stale_age_ns = 0
        for line in process.stdout:
            try:
                now_ns = monotonic_ns()
                row = parse_clock_status_line(
                    line,
                    expected_boot_id=self._gazebo_clock_boot_id,
                    expected_pid=process.pid,
                    previous_sequence=previous_sequence,
                    previous_epoch=previous_epoch,
                    now_ns=now_ns,
                    require_fresh=False,
                )
                previous_sequence = row["sequence"]
                previous_epoch = row["epoch"]
                source_age_ns = now_ns - row["received_monotonic_ns"]
                if source_age_ns > MAX_CLOCK_STATUS_AGE_NS:
                    if stale_count == 0:
                        first_stale = row
                        trace_event(
                            "gazebo_clock_stale_status_backlog_detected",
                            source_age_ms=source_age_ns / 1_000_000.0,
                            native_sequence=row["sequence"],
                            native_epoch=row["epoch"],
                            native_valid=row["valid"],
                            native_sim_time_ns=row["sim_time_ns"],
                            native_epoch_transition=row.get("epoch_transition"),
                            monitor_pid=process.pid,
                            worker_clock_epoch=self._clock_epoch,
                            worker_ros_sim_time_ns=self._sim_time_ns,
                        )
                    stale_count += 1
                    maximum_stale_age_ns = max(maximum_stale_age_ns, source_age_ns)
                    continue
                if stale_count:
                    trace_event(
                        "gazebo_clock_stale_status_backlog_recovered",
                        skipped_count=stale_count,
                        first_stale_sequence=(first_stale or {}).get("sequence"),
                        first_stale_epoch=(first_stale or {}).get("epoch"),
                        maximum_source_age_ms=maximum_stale_age_ns / 1_000_000.0,
                        recovered_sequence=row["sequence"],
                        recovered_epoch=row["epoch"],
                        recovered_source_age_ms=source_age_ns / 1_000_000.0,
                        recovered_epoch_transition=row.get("epoch_transition"),
                        monitor_pid=process.pid,
                        worker_clock_epoch=self._clock_epoch,
                        worker_ros_sim_time_ns=self._sim_time_ns,
                    )
                    stale_count = 0
                    first_stale = None
                    maximum_stale_age_ns = 0
                self._record_gazebo_clock_status(row)
            except (ValueError, TypeError, KeyError) as error:
                self._set_gazebo_clock_monitor_fault(
                    f"clock_monitor_status_invalid:{type(error).__name__}:{error}"
                )
                return
        with self._gazebo_clock_lock:
            closing = self._gazebo_clock_monitor_closing
        if not closing:
            self._set_gazebo_clock_monitor_fault("clock_monitor_stream_ended")

    def _read_gazebo_topology(self) -> None:
        assert self._gazebo_topology_process is not None
        assert self._gazebo_topology_process.stdout is not None
        trace = GazeboTopologyParentReadTrace.from_environment()
        probe_sequence = 0
        try:
            while True:
                probe_sequence += 1
                tracing = trace.enabled
                read_started_ns = monotonic_ns() if tracing else None
                read_started_cpu_ns = thread_time_ns() if tracing else None
                schedstat_before = current_thread_schedstat() if tracing else None
                line = self._gazebo_topology_process.stdout.readline()
                line_received_ns = monotonic_ns() if tracing else None
                line_received_cpu_ns = thread_time_ns() if tracing else None
                schedstat_after = current_thread_schedstat() if tracing else None
                if line == "":
                    if tracing:
                        trace.record(
                            probe_sequence=probe_sequence,
                            read_started_monotonic_ns=read_started_ns,
                            line_received_monotonic_ns=line_received_ns,
                            read_started_thread_cpu_ns=read_started_cpu_ns,
                            line_received_thread_cpu_ns=line_received_cpu_ns,
                            schedstat_before=schedstat_before,
                            schedstat_after=schedstat_after,
                            parse_outcome="eof",
                        )
                    break
                checked_at = None
                publishers = None
                state_applied_ns = None
                parse_outcome = "malformed"
                try:
                    stamp, count = line.split()
                    checked_at, publishers = float(stamp), int(count)
                    if publishers < 0 or checked_at > monotonic():
                        parse_outcome = "rejected_negative_count_or_future_stamp"
                    else:
                        with self._gazebo_clock_lock:
                            self._gazebo_clock_publishers = publishers
                            self._gazebo_topology_checked_at = checked_at
                        state_applied_ns = monotonic_ns() if tracing else None
                        parse_outcome = "accepted"
                except (ValueError, OverflowError):
                    pass
                if tracing:
                    trace.record(
                        probe_sequence=probe_sequence,
                        read_started_monotonic_ns=read_started_ns,
                        line_received_monotonic_ns=line_received_ns,
                        read_started_thread_cpu_ns=read_started_cpu_ns,
                        line_received_thread_cpu_ns=line_received_cpu_ns,
                        schedstat_before=schedstat_before,
                        schedstat_after=schedstat_after,
                        parse_outcome=parse_outcome,
                        child_checked_at_monotonic_s=checked_at,
                        publisher_count=publishers,
                        state_applied_monotonic_ns=state_applied_ns,
                    )
        finally:
            trace.close()

    def _apply_gazebo_clock_events(self) -> bool:
        if not self._monitor_gazebo_clock:
            return True
        process = self._gazebo_clock_monitor_process
        if process is None:
            self._set_gazebo_clock_monitor_fault("clock_monitor_process_missing")
        elif process.poll() is not None:
            self._set_gazebo_clock_monitor_fault("clock_monitor_process_exited")
        with self._gazebo_clock_lock:
            epoch = self._gazebo_clock_epoch
            sequence = self._gazebo_clock_sequence
            sim_time_ns = self._gazebo_last_sim_time_ns
            epoch_transition = self._gazebo_clock_epoch_transition
            received_ns = self._gazebo_clock_received_ns
            emitted_ns = self._gazebo_clock_emitted_ns
            is_valid = self._gazebo_clock_valid
            fault = self._gazebo_clock_monitor_fault
            invalidate_fault = fault is not None and not self._gazebo_clock_fault_applied
            if invalidate_fault:
                self._gazebo_clock_fault_applied = True
        # Sample after taking the snapshot. Sampling before acquiring the lock
        # can compare a newly published child status against an earlier parent
        # time and falsely classify that valid status as a future timestamp.
        now_ns = monotonic_ns()
        process = self._gazebo_clock_monitor_process
        native_details = {
            "native_clock_sequence": sequence,
            "native_clock_epoch": epoch,
            "native_clock_valid": is_valid,
            "native_clock_sim_time_ns": sim_time_ns,
            "native_clock_received_monotonic_ns": received_ns,
            "native_clock_emitted_monotonic_ns": emitted_ns,
            "native_clock_epoch_transition": epoch_transition,
            "native_clock_monitor_pid": process.pid if process is not None else None,
            "native_clock_monitor_fault": fault,
        }
        if epoch > self._gazebo_epoch_applied:
            self._gazebo_epoch_applied = epoch
            self._invalidate_epoch("native_gazebo_clock_epoch", **native_details)
        if invalidate_fault:
            self._invalidate_epoch("native_gazebo_clock_monitor_fault", **native_details)
        if fault is not None or not is_valid or received_ns is None or emitted_ns is None:
            return False
        if not (0 < received_ns <= emitted_ns <= now_ns):
            self._set_gazebo_clock_monitor_fault("clock_monitor_timestamp_invalid")
            return False
        # Parent and child are on the same boot and CLOCK_MONOTONIC domain.
        return now_ns - received_ns <= MAX_CLOCK_STATUS_AGE_NS

    def _on_scan(self, message: ScanMessage) -> None:
        self._scan = message, SensorStamp(stamp_seconds(message.header.stamp), monotonic())

    def _on_odom(self, message: Odometry) -> None:
        self._odom.append((message, SensorStamp(stamp_seconds(message.header.stamp), monotonic())))

    def _on_goal(self, message: PoseStamped) -> None:
        self._goal = message
        self._goal_received_at = monotonic()

    def input_delivery_readiness(self) -> dict:
        """Report worker-observed input callbacks for disarmed bootstrap only."""
        scan = self._scan
        odometry = self._odom[-1] if self._odom else None
        goal = self._goal
        try:
            goal_source_sim_time_s = stamp_seconds(goal.header.stamp) if goal is not None else None
        except (AttributeError, TypeError, ValueError, OverflowError):
            goal_source_sim_time_s = None
        return {
            "scan_received_monotonic_s": scan[1].received_at if scan is not None else None,
            "scan_source_sim_time_s": scan[1].sim_time if scan is not None else None,
            "odometry_received_monotonic_s": (
                odometry[1].received_at if odometry is not None else None
            ),
            "odometry_source_sim_time_s": (
                odometry[1].sim_time if odometry is not None else None
            ),
            "goal_received_monotonic_s": self._goal_received_at,
            "goal_source_sim_time_s": goal_source_sim_time_s,
            "goal_frame_id": goal.header.frame_id if goal is not None else None,
            "diagnostic_only_not_arm_authorization": True,
        }

    def _start_localization_probe(self) -> None:
        from pathlib import Path
        from ament_index_python.packages import get_package_prefix
        from robot_aplus_rl.localization_monitor import LocalizationInputMonitor
        executable = (Path(get_package_prefix("robot_aplus_simulation")) /
                      "lib/robot_aplus_simulation/localization_input_monitor")
        self._localization_probe = LocalizationInputMonitor(executable)

    def _apply_localization_probe_events(self) -> None:
        if not self._localization_assisted:
            return
        from robot_aplus_rl.localization_monitor import LocalizationMonitorFault
        try:
            if self._localization_probe is None:
                raise LocalizationMonitorFault("localization monitor is missing")
            for event in self._localization_probe.events():
                info = {"publisher_gid": event.get("publisher_gid"),
                        "received_monotonic_s": event["monotonic_ns"] / 1e9}
                if event["event"] == "monitor_heartbeat":
                    self._localization_subscription_status = event
                elif event["event"] == "map_odom_transform":
                    message = TFMessage()
                    for value in event["transforms"]:
                        transform = TransformStamped()
                        transform.header.frame_id = value["frame_id"]
                        transform.child_frame_id = value["child_frame_id"]
                        transform.header.stamp.sec = value["stamp_sec"]
                        transform.header.stamp.nanosec = value["stamp_nanosec"]
                        for key, number in zip(("x", "y", "z"), value["translation"], strict=True):
                            setattr(transform.transform.translation, key, float(number))
                        for key, number in zip(("x", "y", "z", "w"), value["rotation"], strict=True):
                            setattr(transform.transform.rotation, key, float(number))
                        message.transforms.append(transform)
                    self._on_localization_tf(message, info)
                elif event["event"] == "amcl_pose":
                    message = PoseWithCovarianceStamped()
                    message.header.frame_id = event["frame_id"]
                    message.header.stamp.sec = event["stamp_sec"]
                    message.header.stamp.nanosec = event["stamp_nanosec"]
                    for key, number in zip(("x", "y", "z"), event["position"], strict=True):
                        setattr(message.pose.pose.position, key, float(number))
                    for key, number in zip(("x", "y", "z", "w"), event["rotation"], strict=True):
                        setattr(message.pose.pose.orientation, key, float(number))
                    message.pose.covariance = [float(value) for value in event["covariance"]]
                    self._on_localization_pose(message, info)
        except (LocalizationMonitorFault, ValueError, TypeError, KeyError) as error:
            fault_key = (self._clock_epoch, type(error).__name__, str(error))
            has_prior_restart_requirement = self._localization_restart_required
            self._localization_restart_required = True
            self._localization_reason = "localization_monitor_fault:" + str(error)
            if getattr(self, "_last_localization_monitor_fault", None) != fault_key:
                # Preserve the originating fault before _localized_goal reports
                # the sticky session boundary. Diagnostics cannot authorize recovery.
                trace_event(
                    "localization_monitor_fault_latched",
                    error=str(error), exception_type=type(error).__name__,
                    epoch=self._clock_epoch, evaluated_at=monotonic(),
                    monitor_pid=getattr(getattr(self._localization_probe, "process", None), "pid", None),
                    last_monitor_status=getattr(self, "_localization_subscription_status", None),
                    has_prior_restart_requirement=has_prior_restart_requirement,
                )
                self._last_localization_monitor_fault = fault_key

    def localization_subscription_readiness(self) -> dict:
        """Disarmed initialization diagnostic, never a substitute for live pose/TF checks."""
        status = self._localization_subscription_status
        endpoints = self._node.get_publishers_info_by_topic("/amcl_pose")
        authorized = [item for item in endpoints if item.node_name == "amcl"
                      and item.node_namespace == "/"
                      and item.topic_type == "geometry_msgs/msg/PoseWithCovarianceStamped"]
        is_matched = bool(
            status is not None and status["monotonic_ns"] / 1e9 >= self._epoch_started_at
            and 0.0 <= monotonic() - status["monotonic_ns"] / 1e9 <= .300
            and status.get("pose_matched_publishers") == 1
            and status.get("tf_matched_publishers", 0) >= 1
            and len(endpoints) == len(authorized) == 1
            and any(bytes(authorized[0].endpoint_gid))
        )
        return {"has_matched_subscriptions": is_matched,
                "observed_pose_publisher_gid": bytes(authorized[0].endpoint_gid).hex()
                if len(authorized) == 1 else None,
                "monitor_heartbeat": status,
                "diagnostic_only_not_arm_authorization": True}

    def localization_measurement_readiness(self) -> dict | None:
        """Return source metadata for the localization sample used by the latest snapshot."""
        if not self._localization_assisted:
            return None
        return dict(self._localization_measurement_status or {
            "valid": False, "epoch": self._clock_epoch, "reason": self._localization_reason,
        })

    def _localization_source_endpoints(self, topic: str, gid: str, message_type: str):
        all_endpoints = self._node.get_publishers_info_by_topic(topic)
        rows = tuple((item.node_name, item.node_namespace, item.topic_type,
                      bytes(item.endpoint_gid).hex()) for item in all_endpoints)
        key = (gid, rows)
        if self._localization_endpoint_snapshots.get(topic) != key:
            self._localization_endpoint_snapshots[topic] = key
            trace_event("localization_source_snapshot", topic=topic, received_gid=gid,
                        endpoints=[dict(node=name, namespace=namespace, type=kind, gid=endpoint_gid)
                                   for name, namespace, kind, endpoint_gid in rows])
        return [item for item in all_endpoints
                if item.node_name == "amcl" and item.node_namespace == "/"
                and item.topic_type == message_type]

    def _on_localization_tf(self, message: TFMessage, info) -> None:
        transforms = [item for item in message.transforms
                      if item.header.frame_id == "map" and item.child_frame_id == ODOM_FRAME]
        if not transforms:
            return
        gid = message_publisher_gid(info)
        if gid is None:
            self._localization_invalid_source = True
            return
        self._localization_tf_source_gids.add(gid)
        if len(self._localization_tf_source_gids) != 1:
            self._localization_restart_required = True
            return
        endpoints = self._localization_source_endpoints("/tf", gid, "tf2_msgs/msg/TFMessage")
        if len(transforms) != 1 or len(endpoints) != 1 or bytes(endpoints[0].endpoint_gid).hex() != gid:
            self._localization_invalid_source = True
            return
        now = info.get("received_monotonic_s", monotonic())
        if self._localization_gid is None:
            self._localization_gid, self._localization_gid_stable_since = gid, now
        elif self._localization_gid != gid:
            self._localization_restart_required = True
            return
        transform = transforms[0]
        try:
            pose = transform.transform
            if abs(pose.translation.z) > 1e-6:
                raise ValueError("map-to-odom must be planar")
            estimate = MapOdomEstimate(
                pose.translation.x, pose.translation.y, _planar_yaw(pose.rotation),
                stamp_seconds(transform.header.stamp) - self._amcl_transform_tolerance_s,
                now, self._clock_epoch, gid,
            )
            if not all(math.isfinite(v) for v in (
                estimate.x_m, estimate.y_m, estimate.yaw_rad, estimate.scan_sim_s,
            )) or estimate.scan_sim_s < 0.0:
                raise ValueError("invalid underlying AMCL measurement stamp or transform")
        except (ValueError, OverflowError):
            self._localization_invalid_source = True
            return
        previous = self._localization_transforms[-1] if self._localization_transforms else None
        if previous is not None and estimate.scan_sim_s < previous.scan_sim_s:
            # AMCL can drain LaserScan messages that were queued before its
            # initial-pose/update boundary. A delayed transform with an older
            # source stamp is stale input, not evidence that the simulator
            # entered a new clock epoch. Drop it without replacing the last
            # accepted estimate; the normal current-sim-time age check still
            # prevents that estimate from authorizing control indefinitely.
            trace_event(
                "localization_out_of_order_transform_dropped",
                source_scan_sim_time_s=estimate.scan_sim_s,
                latest_accepted_scan_sim_time_s=previous.scan_sim_s,
                publisher_gid=gid,
                clock_epoch=self._clock_epoch,
            )
            return
        if previous is not None and localization_correction_is_discontinuous(
            previous, estimate, self._localization_contract
        ):
            self._localization_restart_required = True
            trace_event(
                "localization_correction_discontinuity_requires_new_session",
                source_scan_sim_time_s=estimate.scan_sim_s,
                previous_scan_sim_time_s=previous.scan_sim_s,
                publisher_gid=gid,
                clock_epoch=self._clock_epoch,
            )
            return
        self._localization_invalid_source = False
        self._localization_transforms.append(estimate)

    def _on_localization_pose(self, message: PoseWithCovarianceStamped, info) -> None:
        gid = message_publisher_gid(info)
        if gid is None:
            self._localization_invalid_pose = True
            return
        self._localization_pose_source_gids.add(gid)
        if len(self._localization_pose_source_gids) != 1:
            self._localization_restart_required = True
            return
        endpoints = self._localization_source_endpoints(
            "/amcl_pose", gid, "geometry_msgs/msg/PoseWithCovarianceStamped")
        if len(endpoints) != 1 or bytes(endpoints[0].endpoint_gid).hex() != gid:
            self._localization_invalid_pose = True
            return
        if self._localization_pose_gid is None:
            self._localization_pose_gid = gid
        elif self._localization_pose_gid != gid:
            self._localization_restart_required = True
            return
        try:
            if message.header.frame_id != "map" or not localization_covariance_is_valid(
                message.pose.covariance, self._localization_contract
            ):
                raise ValueError("invalid AMCL covariance or pose frame")
            _planar_yaw(message.pose.pose.orientation)
            if not all(math.isfinite(v) for v in (
                message.pose.pose.position.x, message.pose.pose.position.y,
                message.pose.pose.position.z,
            )) or abs(message.pose.pose.position.z) > 1e-6:
                raise ValueError("nonfinite AMCL pose")
        except (ValueError, OverflowError) as error:
            trace_event("localization_pose_rejected", reason=str(error), received_gid=gid)
            self._localization_invalid_pose = True
            return
        stamp = stamp_seconds(message.header.stamp)
        if self._localization_poses and stamp < stamp_seconds(self._localization_poses[-1][0].header.stamp):
            self._localization_restart_required = True
            return
        self._localization_invalid_pose = False
        self._localization_poses.append((
            message, info.get("received_monotonic_s", monotonic()), self._clock_epoch,
        ))

    def _localized_goal(self, goal, *, odom, pose_stamp, yaw: float, scan_stamp):
        if self._localization_restart_required:
            self._localization_reason = "localization_boundary_requires_new_session"
            self._record_localization_diagnostic(
                self._localization_reason, "session_boundary",
                has_map_transform=bool(self._localization_transforms),
                has_amcl_pose=bool(self._localization_poses),
            )
            return None
        if self._localization_invalid_source or self._localization_invalid_pose:
            self._localization_reason = "localization_invalid_source_or_pose"
            self._record_localization_diagnostic(
                self._localization_reason, "source_validation",
                invalid_source=self._localization_invalid_source,
                invalid_pose=self._localization_invalid_pose,
            )
            return None
        if self._sim_time is None or self._localization_gid_stable_since is None:
            self._localization_reason = "localization_missing"
            self._record_localization_diagnostic(
                self._localization_reason, "clock_or_transform_source_missing",
                has_sim_time=self._sim_time is not None,
                has_verified_map_tf_gid=self._localization_gid is not None,
                map_transform_count=len(self._localization_transforms),
                amcl_pose_count=len(self._localization_poses),
            )
            return None
        now = monotonic()
        if now - self._localization_gid_stable_since < 0.1:
            self._localization_reason = "localization_discovery_unstable"
            self._record_localization_diagnostic(
                self._localization_reason, "map_tf_identity_not_stable",
                gid_stable_age_s=now - self._localization_gid_stable_since,
            )
            return None
        estimate = next((item for item in reversed(self._localization_transforms)
                         if item.scan_sim_s <= self._sim_time), None)
        if estimate is None:
            self._localization_reason = "localization_missing"
            self._record_localization_diagnostic(
                self._localization_reason, "no_map_transform_in_current_sim_time",
                current_sim_time_s=self._sim_time,
                latest_map_transform_scan_time_s=(
                    self._localization_transforms[-1].scan_sim_s
                    if self._localization_transforms else None
                ),
            )
            return None
        estimate_age_s = self._sim_time - estimate.scan_sim_s
        if not 0.0 <= estimate_age_s <= self._localization_contract.maximum_measurement_age_sim_s:
            self._localization_reason = "localization_measurement_stale_or_future"
            self._record_localization_diagnostic(
                self._localization_reason, "map_transform_measurement_age",
                current_sim_time_s=self._sim_time,
                estimate_scan_time_s=estimate.scan_sim_s,
                estimate_age_s=estimate_age_s,
                maximum_age_s=self._localization_contract.maximum_measurement_age_sim_s,
            )
            return None
        correction = None
        eligible_pose_stamps = []
        lookup_errors = []
        skipped_pose_count = 0
        correction_missing_detail = None
        correction_missing_fields = {}
        for message, received_at, epoch in reversed(self._localization_poses):
            if (stamp_seconds(message.header.stamp) > self._sim_time
                    or (estimate is not None and
                        stamp_seconds(message.header.stamp) > estimate.scan_sim_s + 1e-9)):
                skipped_pose_count += 1
                continue
            pose_scan_s = stamp_seconds(message.header.stamp)
            eligible_pose_stamps.append(pose_scan_s)
            key = (stamp_seconds(message.header.stamp), received_at, epoch)
            cache = self._localization_correction_cache
            if cache is not None and cache[0] == key:
                correction = cache[1]
                break
            try:
                reference = self._tf.lookup_transform(
                    ODOM_FRAME, COMMAND_FRAME, Time.from_msg(message.header.stamp)
                ).transform
                correction = LocalizationCorrection(
                    stamp_seconds(message.header.stamp), received_at, epoch,
                    reference.translation.x, reference.translation.y,
                    _planar_yaw(reference.rotation), tuple(message.pose.covariance),
                )
            except (TransformException, ValueError) as error:
                # A new AMCL pose may precede its odometry TF. Retain a prior
                # validated correction only while its motion/epoch limits hold.
                lookup_errors.append(f"{type(error).__name__}: {str(error)[:180]}")
                continue
            self._localization_correction_cache = key, correction
            break
        if correction is None:
            if lookup_errors:
                correction_missing_detail = "odometry_tf_lookup_failed"
            elif eligible_pose_stamps:
                correction_missing_detail = "correction_unavailable"
            elif self._localization_poses:
                correction_missing_detail = "no_amcl_pose_at_or_before_map_transform"
            else:
                correction_missing_detail = "amcl_pose_not_observed"
            correction_missing_fields = {
                "amcl_pose_stamps_s": [
                    stamp_seconds(item[0].header.stamp) for item in self._localization_poses
                ],
                "eligible_pose_stamps_s": eligible_pose_stamps,
                "skipped_pose_count": skipped_pose_count,
                "lookup_errors": lookup_errors[-3:],
            }
        reason = localization_rejection_reason(
            estimate, correction, now_wall_s=now, current_sim_s=self._sim_time,
            epoch=self._clock_epoch, epoch_started_wall_s=self._epoch_started_at,
            expected_publisher_gid=self._localization_gid,
            odom_x_m=odom.pose.pose.position.x, odom_y_m=odom.pose.pose.position.y,
            odom_yaw_rad=yaw, odom_sim_s=pose_stamp.sim_time,
            scan_sim_s=scan_stamp.sim_time, contract=self._localization_contract,
        )
        self._localization_reason = reason or "valid"
        self._record_localization_diagnostic(
            self._localization_reason,
            correction_missing_detail or ("accepted" if reason is None else "contract_rejection"),
            current_sim_time_s=self._sim_time,
            map_transform_scan_time_s=estimate.scan_sim_s,
            map_transform_receipt_age_s=max(0.0, now - estimate.received_wall_s),
            correction_scan_time_s=correction.scan_sim_s if correction else None,
            correction_receipt_age_s=(max(0.0, now - correction.received_wall_s)
                                      if correction else None),
            correction_lookup_errors=lookup_errors[-3:],
            **correction_missing_fields,
        )
        if reason is not None:
            self._localization_measurement_status = {
                "valid": False,
                "epoch": self._clock_epoch,
                "reason": reason,
                "detail": correction_missing_detail or "localization_contract_rejection",
                "lookup_errors": lookup_errors[-3:],
                "current_sim_ns": self._sim_time_ns,
            }
            return None
        self._localization_measurement_status = {
            "valid": True,
            "reason": "valid",
            "epoch": self._clock_epoch,
            "epoch_started_sim_ns": self._epoch_started_sim_ns,
            "current_sim_ns": self._sim_time_ns,
            "map_transform_scan_sim_ns": round(estimate.scan_sim_s * 1_000_000_000),
            "map_transform_received_monotonic_ns": round(estimate.received_wall_s * 1_000_000_000),
            "amcl_pose_source_sim_ns": round(correction.scan_sim_s * 1_000_000_000),
            "amcl_pose_received_monotonic_ns": round(correction.received_wall_s * 1_000_000_000),
            "scan_source_sim_ns": round(scan_stamp.sim_time * 1_000_000_000),
            "map_transform_publisher_gid": self._localization_gid,
            "amcl_pose_publisher_gid": self._localization_pose_gid,
        }
        return goal_in_odometry_frame(goal.pose.position.x, goal.pose.position.y, estimate)

    def _record_localization_diagnostic(self, reason: str, detail: str, **fields) -> None:
        """Emit only state changes; the async trace must never block control callbacks."""
        signature = (reason, detail, tuple(sorted((key, repr(value)) for key, value in fields.items()
                                                  if key in {"lookup_errors", "invalid_source",
                                                             "invalid_pose", "has_sim_time",
                                                             "has_verified_map_tf_gid"})))
        if signature == self._last_localization_diagnostic:
            return
        self._last_localization_diagnostic = signature
        trace_event(
            "localization_prearm_diagnostic", reason=reason, detail=detail,
            sim_time=self._sim_time, epoch=self._clock_epoch,
            map_tf_gid=self._localization_gid,
            amcl_pose_gid=self._localization_pose_gid,
            **fields,
        )

    def _invalidate_epoch(self, source: str, **source_fields) -> None:
        previous_epoch = self._clock_epoch
        trace_event(
            "policy_input_epoch_invalidated",
            reason=source,
            source=source,
            previous_worker_epoch=previous_epoch,
            next_worker_epoch=previous_epoch + 1,
            previous_ros_sim_time_ns=self._sim_time_ns,
            watchdog_reset_status_seen=self._reset_status_seen,
            **source_fields,
        )
        self._epoch_started_at = monotonic()
        self._clock_epoch += 1
        self._clock_recovery_pending = True
        self._stable_clock_ticks = 0
        self._sim_time = None
        self._sim_time_ns = None
        self._epoch_started_sim_ns = None
        self._localization_measurement_status = None
        self._clock_advanced_at = None
        self._scan = None
        self._odom.clear()
        self._goal = None
        self._tf.clear()
        if getattr(self, "_localization_assisted", False):
            self._localization_transforms.clear()
            self._localization_poses.clear()
            self._localization_correction_cache = None
            self._localization_restart_required = True
            self._localization_reason = "localization_epoch_requires_new_session"

    def _on_downstream_status(self, message: String) -> None:
        is_reset = message.data.split(" ", 1)[0] == "reset"
        if is_reset and not self._reset_status_seen:
            # The ROS clock subscriber can miss the zero sample while a reset
            # blocks callbacks; the simulator-side latch remains observable.
            if not (self._clock_recovery_pending and self._clock_epoch > 0):
                self._invalidate_epoch(
                    "downstream_watchdog_reset_status",
                    status_prefix=message.data[:256],
                    previous_reset_status=self._reset_status_seen,
                )
            else:
                trace_event(
                    "policy_input_reset_status_suppressed",
                    status_prefix=message.data[:256],
                    worker_clock_epoch=self._clock_epoch,
                    previous_ros_sim_time_ns=self._sim_time_ns,
                )
        self._reset_status_seen = is_reset

    def _on_clock(self, message: Clock) -> None:
        stamp = message.clock
        if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
            self._invalidate_epoch(
                "ros_clock_invalid_stamp",
                incoming_sec=stamp.sec,
                incoming_nanosec=stamp.nanosec,
            )
            self._sim_time = None
            self._sim_time_ns = None
            self._epoch_started_sim_ns = None
            self._clock_advanced_at = None
            return
        sim_time = stamp_seconds(stamp)
        if self._sim_time is not None and sim_time < self._sim_time:
            self._invalidate_epoch(
                "ros_clock_backward_sample",
                incoming_ros_sim_time_ns=(stamp.sec * 1_000_000_000 + stamp.nanosec),
            )
        sim_time_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if self._sim_time is None:
            self._epoch_started_sim_ns = sim_time_ns
        if self._sim_time is None or sim_time > self._sim_time:
            self._clock_advanced_at = monotonic()
            if self._clock_recovery_pending:
                self._stable_clock_ticks += 1
                if self._stable_clock_ticks >= 3:
                    self._clock_recovery_pending = False
        self._sim_time = sim_time
        self._sim_time_ns = sim_time_ns

    def snapshot(self) -> SafetyFeedback:
        started_at = monotonic()
        has_fresh_gazebo_clock = self._apply_gazebo_clock_events()
        gazebo_clock_at = monotonic()
        self._apply_localization_probe_events()
        inputs, has_tf = self._sample()
        sample_at = monotonic()
        ros_publishers = self._node.count_publishers("/clock")
        ros_graph_at = monotonic()
        if not self._monitor_gazebo_clock:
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
            # Snapshot runs on the control path; diagnostics use the async trace
            # rather than the ROS logging API that stalled a measured tick.
            trace_event(
                "input_snapshot_health", evaluated_at=finished_at,
                gazebo_clock_ms=(gazebo_clock_at - started_at) * 1000.0,
                sample_tf_ms=(sample_at - gazebo_clock_at) * 1000.0,
                ros_graph_ms=(ros_graph_at - sample_at) * 1000.0,
                gazebo_graph_ms=(finished_at - ros_graph_at) * 1000.0,
                epoch=self._clock_epoch,
            )
        return SafetyFeedback(
            inputs, self._sim_time, self._clock_advanced_at, has_tf,
            self._clock_recovery_pending or self._reset_status_seen or not has_fresh_gazebo_clock,
            self._clock_epoch,
            clock_publishers, self._epoch_started_at,
            ros_clock_publisher_count=ros_publishers,
            gazebo_clock_publisher_count=(
                gazebo_publishers if self._monitor_gazebo_clock else None
            ),
            is_localization_required=self._localization_assisted,
            has_valid_localization=(
                not self._localization_assisted
                or (has_tf and inputs is not None and self._localization_reason == "valid")
            ),
            localization_reason=(self._localization_reason if self._localization_assisted else None),
            sim_time_ns=self._sim_time_ns,
        )

    def _sample(self) -> tuple[OfflineInputs | None, bool]:
        if self._scan is None or not self._odom or self._goal is None:
            return None, True
        scan, scan_stamp = self._scan
        odom, pose_stamp = self._odom[-1]
        goal = self._goal
        if (
            scan.header.frame_id != LIDAR_FRAME or odom.header.frame_id != ODOM_FRAME
            or odom.child_frame_id != FOOTPRINT_FRAME or goal.header.frame_id != ("map" if getattr(self, "_localization_assisted", False) else ODOM_FRAME)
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
        goal_x, goal_y = goal_xy.x, goal_xy.y
        if getattr(self, "_localization_assisted", False):
            localized_goal = self._localized_goal(
                goal, odom=odom, pose_stamp=pose_stamp, yaw=yaw, scan_stamp=scan_stamp,
            )
            if localized_goal is None:
                return None, False
            goal_x, goal_y = localized_goal
        return OfflineInputs(
            LaserScan(
                scan.header.frame_id, scan.ranges, scan.angle_min, scan.angle_increment,
                scan.range_min, scan.range_max, scan.angle_max,
            ),
            scan_stamp,
            PlanarPose(ODOM_FRAME, pose_xy.x, pose_xy.y, yaw),
            pose_stamp,
            PlanarGoal(ODOM_FRAME, goal_x, goal_y),
        ), True
