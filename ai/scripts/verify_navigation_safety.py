#!/usr/bin/env python3
"""Verify the Stage C validation-world ROS supervisor arm path using zeros only."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace
import signal
import subprocess
import sys
import time
import threading
import xml.etree.ElementTree as ET

import rclpy
from action_msgs.msg import GoalStatusArray
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist, TwistStamped
from gz.msgs10.boolean_pb2 import Boolean as GazeboBoolean
from gz.msgs10.contacts_pb2 import Contacts as GazeboContacts
from gz.msgs10.laserscan_pb2 import LaserScan as GazeboLaserScan
from gz.msgs10.stringmsg_pb2 import StringMsg as GazeboString
from gz.transport13 import Node as GazeboNode
from lifecycle_msgs.msg import State as LifecycleState
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.clock import Clock as RosClock, ClockType
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger
from tf2_msgs.msg import TFMessage
import yaml

from robot_aplus_rl.command_owner_identity import (
    is_authorized_endpoint,
    is_current_process,
    process_identity,
    publisher_gid,
)
from robot_aplus_rl.bounded_motion import (
    bounded_motion_window_is_valid,
    controlled_policy_pilot_is_valid,
    motion_envelope_qualification_is_valid,
    scheduled_pulse_coordination_delay_s,
    navigation_pilot_window_is_valid,
    downstream_zero_latches_by_deadline,
)
from robot_aplus_rl.navigation_readiness import (
    can_wait_for_startup_scan_refresh,
    can_wait_for_disarmed_startup_refresh,
    nav2_goal_may_be_published,
    parse_watchdog_status,
    transform_stamp_is_valid,
    watchdog_status_is_ready,
)
from robot_aplus_rl.nav2_command_adapter import (
    nav2_clock_wait_decision, nav2_command_rejection_reason,
)
from robot_aplus_rl.policy_trace import (find_applied_nonzero_candidate, read_complete_policy_trace)
from robot_aplus_rl.independent_abort import refresh_heartbeat, write_json_atomic
from robot_aplus_rl.control_handoff_trace import measure_handoff
from robot_aplus_rl.evidence_receipt_writer import EvidenceReceiptWriter
from robot_aplus_rl.runtime_source_identity import capture_runtime_source_identity
from robot_aplus_rl.navigation_benchmark_plan import (
    BenchmarkPlanError, get_plan_entry, load_benchmark_plan, validate_plan_current,
    validate_runtime_nav2_params,
)
from robot_aplus_rl.localization_feedback_contract import (
    localization_error_limits,
    validate_amcl_motion_update_thresholds,
)
from robot_aplus_rl.localization_feedback_refresh import (
    localization_refresh_retry_is_allowed,
    supervisor_localization_is_fresh_after_request,
)
from robot_aplus_rl.arm_handshake import publish_arm_token
from robot_aplus_rl.ros_command_supervisor import (
    COMMAND_DRAIN_NS, SCHEDULED_STOP_PARAMETER, SCHEDULED_SIM_STOP_PARAMETER,
)
from robot_aplus_rl.watchdog_readiness_probe import probe_watchdog_readiness
from navigation_failure_evidence import require_completed_watchdog_trace, write_failure_observation_artifacts
from robot_aplus_rl.navigation_episode import (
    PointGoalEpisodeMonitor, benchmark_arm_sim_time_s_from_event,
    benchmark_timeout_wall_s_from_event, count_nonzero_candidate_rows, unexpected_robot_contact,
    watchdog_episode_timeout_is_valid, benchmark_command_cutoff_sim_ns,
)
from verify_policy_navigation import (
    ARM,
    COMMAND_BRIDGE_NAME,
    ESTOP,
    STOP_EVENT,
    SUPERVISOR_DDS_PROFILE,
    TOPIC,
    GUARDED,
    FIXTURE_SHUTDOWN,
    STOP_TIME,
    process_identity_snapshot,
    capture_loaded_watchdog,
    stop_fixture_server,
    supervisor_command,
    verify_loopback_transport,
    verify_stopping,
)
from verify_simulation_readiness import (
    _process_group_members, _same_process_is_running, _stop_process_group,
)


MAX_AGE_S = 0.300
OBSERVE_S = 1.0
ABORT_HEARTBEAT_LEASE_NS = 250_000_000
SCHEDULE_STOP_SERVICE = "/model/robot_aplus/command_watchdog/schedule_stop"
DEFAULT_EXPERIMENT_PROTOCOL_PATH = (
    Path(__file__).resolve().parents[2] / "ai/configs/navigation_benchmark/experiment_protocol.yaml"
)


def _wait_for_executor(executor_thread: threading.Thread) -> None:
    time.sleep(0.02)
    if not executor_thread.is_alive():
        raise RuntimeError("ROS readiness executor stopped unexpectedly")


def _wait_for_lifecycle_nodes(
    observer: "ReadinessObserver",
    executor_thread: threading.Thread,
    launch: subprocess.Popen,
    node_names: tuple[str, ...],
    timeout_s: float,
    trace_path: Path,
) -> dict[str, str]:
    deadline = time.monotonic() + timeout_s
    states = dict.fromkeys(node_names, "service undiscovered")
    clients = {name: observer.create_client(GetState, f"{name}/get_state") for name in node_names}
    pending = {}
    next_query = dict.fromkeys(node_names, 0.0)
    with trace_path.open("a", encoding="utf-8") as trace_file:
        def record(name, started_ns, state, **details):
            trace_file.write(json.dumps({
                "event": "lifecycle_get_state", "node": name, "clock": "CLOCK_MONOTONIC",
                "started_monotonic_ns": started_ns, "completed_monotonic_ns": time.monotonic_ns(),
                "boot_id": observer.boot_id, "caller_pid": os.getpid(), "state": state, **details,
            }, sort_keys=True) + "\n")
            trace_file.flush()

        while time.monotonic() < deadline:
            if launch.poll() is not None:
                raise RuntimeError(f"Nav2 bringup exited while waiting for lifecycle state ({launch.returncode})")
            _wait_for_executor(executor_thread)
            now = time.monotonic()
            for name, client in clients.items():
                if states[name] == "active":
                    continue
                if name in pending:
                    future, started_ns = pending[name]
                    if not future.done():
                        continue
                    response = future.result()
                    state = response.current_state
                    states[name] = ("active" if state.id == LifecycleState.PRIMARY_STATE_ACTIVE
                                    else f"{state.label} [{state.id}]")
                    record(name, started_ns, states[name], state_id=state.id, state_label=state.label)
                    del pending[name]
                    next_query[name] = now + 0.2
                elif now >= next_query[name] and client.service_is_ready():
                    started_ns = time.monotonic_ns()
                    pending[name] = (client.call_async(GetState.Request()), started_ns)
            if all(value == "active" for value in states.values()):
                return states
        for name, (_, started_ns) in pending.items():
            states[name] = "service response deadline"
            record(name, started_ns, states[name])
    return states


class ReadinessObserver(Node):
    def __init__(self, boot_id: str, *, publish_candidates: bool = True,
                 nav2_mode: bool = False, nav2_goal_map: tuple[float, float] | None = None,
                 amcl_transform_tolerance_s: float = 0.0,
                 track_localization: bool = False,
                 max_command_linear_mps: float = 0.05,
                 max_command_angular_radps: float = 0.1,
                 localized_policy_goal_map: tuple[float, float] | None = None) -> None:
        super().__init__(
            "stage_c_navigation_prearm_observer",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.boot_id = boot_id
        self.clock_received = None
        self.clock_sim = None
        self.clock_previous = None
        self.clock_count = 0
        self.clock_rewinds = 0
        self.clock_epoch_started_sim_ns = 0
        self.clock_rows = []
        self.scan_received = None
        self.scan_sim = None
        self.scan_sim_ns = None
        self.scan_count = 0
        self.scan_invalid = 0
        self.scan_rows = []
        self.scan_messages = []
        self.odom_received = None
        self.odom_sim = None
        self.odom_count = 0
        self.odom_rows = []
        self.odom_pose = None
        self.odom_velocity = None
        self.tf_received = None
        self.tf_count = 0
        self.tf_rows = []
        self.tf_pair_rows = []
        self.tf_latest_by_pair = {}
        self.tf_sim = None
        self.tf_pairs = set()
        self.map_odom_received_wall = None
        self.map_odom_transform = None
        self.map_odom_rows = []
        self.localization_pose_rows = []
        self.watchdog_epoch = None
        self.epoch_started_wall = None
        self.watchdog_received = None
        self.watchdog = None
        self.watchdog_raw = None
        self.watchdog_rows = []
        self.nav2_command_rows = []
        self.nav2_command_sequence = 0
        self.clock_sim_ns = None
        self.nav2_pending_command = None
        self.nav2_command_path_failed = False
        self.nav2_action_status_rows = []
        self.nav2_mode = nav2_mode
        self.localized_policy_goal_map = localized_policy_goal_map
        self.nav2_goal_map = nav2_goal_map
        self.amcl_transform_tolerance_s = amcl_transform_tolerance_s
        self.require_map_odom_tf = False
        self.nav2_goal_authorized = False
        self.nav2_goal_authorized_wall = None
        self.nav2_goal_published = False
        self.nav2_supervisor_armed = False
        self.nav2_downstream_armed = False
        self.nav2_post_arm_inputs_fresh = False
        self.max_command_linear_mps = max_command_linear_mps
        self.max_command_angular_radps = max_command_angular_radps
        self.readiness_rows = []
        self.contact_message_counts = {}
        self.contact_rows = []
        self.contact_lock = threading.Lock()
        self.final_rows = []
        self.candidate_rows = []
        self.goal_rows = []
        self.safety_goal_rows = []
        self.initial_pose_publisher = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 1
        )
        self.goals = self.create_publisher(PoseStamped, "/goal_pose", 1)
        self.safety_goals = self.create_publisher(
            PoseStamped, "/policy_safety/goal_pose", 1
        )
        self.candidates = (
            self.create_publisher(TwistStamped, "/cmd_vel_policy", 1)
            if publish_candidates else None
        )
        self.stop_requests = self.create_publisher(String, "/policy_safety/stop_request", 10)
        self.create_subscription(Clock, "/clock", self._on_clock, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(TFMessage, "/tf", self._on_tf, 10)
        if track_localization:
            self.create_subscription(
                PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl_pose, 10
            )
        self.create_subscription(
            String, "/model/robot_aplus/command_watchdog/status", self._on_watchdog, 10
        )
        self.create_subscription(Twist, "/cmd_vel", self._on_final, 30)
        self.create_subscription(TwistStamped, "/cmd_vel_policy", self._on_candidate, 30)
        if nav2_mode:
            self.create_subscription(
                TwistStamped, "/cmd_vel_nav_candidate", self._on_nav2_command, 10
            )
            self.create_subscription(
                GoalStatusArray, "/navigate_to_pose/_action/status",
                self._on_nav2_action_status, 10,
            )
            self.create_timer(0.01, self._resolve_pending_nav2_command,
                              clock=RosClock(clock_type=ClockType.STEADY_TIME))

    def _on_clock(self, message: Clock) -> None:
        now = time.monotonic()
        sim = message.clock.sec + message.clock.nanosec / 1e9
        if self.clock_previous is not None and sim < self.clock_previous:
            self.clock_rewinds += 1
            self.clock_epoch_started_sim_ns = (
                message.clock.sec * 1_000_000_000 + message.clock.nanosec
            )
        self.clock_previous = sim
        self.clock_sim = sim
        self.clock_sim_ns = message.clock.sec * 1_000_000_000 + message.clock.nanosec
        self.clock_received = now
        self.clock_count += 1
        self.clock_rows.append((now, sim))
        if self.nav2_pending_command is not None:
            self._resolve_pending_nav2_command()

    def _on_scan(self, message: LaserScan) -> None:
        self.scan_received = time.monotonic()
        self.scan_sim_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        self.scan_sim = self.scan_sim_ns / 1e9
        self.scan_count += 1
        self.scan_rows.append((self.scan_received, self.scan_sim, len(message.ranges)))
        self.scan_messages.append((self.scan_received, self.scan_sim, message))
        self.scan_invalid = sum(
            not math.isfinite(value) and value != math.inf for value in message.ranges
        )

    def _on_odom(self, message: Odometry) -> None:
        self.odom_received = time.monotonic()
        self.odom_sim = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        self.odom_count += 1
        p = message.pose.pose.position
        q = message.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom_rows.append((
            self.odom_received, self.odom_sim, p.x, p.y, yaw,
            message.twist.twist.linear.x, message.twist.twist.angular.z,
        ))
        self.odom_pose = (p.x, p.y, yaw)
        self.odom_velocity = (
            message.twist.twist.linear.x,
            message.twist.twist.angular.z,
        )

    def _on_amcl_pose(self, message: PoseWithCovarianceStamped) -> None:
        pose = message.pose.pose
        q = pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        source_sim_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        source_sim_s = source_sim_ns / 1e9
        self.localization_pose_rows.append({
            "received_wall_s": time.monotonic(),
            "source_sim_ns": source_sim_ns,
            "source_sim_s": source_sim_s,
            "epoch": self.clock_rewinds,
            "x_m": pose.position.x,
            "y_m": pose.position.y,
            "yaw_rad": yaw,
        })

    def _on_tf(self, message: TFMessage) -> None:
        self.tf_received = time.monotonic()
        self.tf_count += 1
        stamps = [item.header.stamp.sec + item.header.stamp.nanosec / 1e9
                  for item in message.transforms]
        self.tf_sim = max(stamps, default=None)
        self.tf_rows.append((self.tf_received, self.tf_sim))
        for item in message.transforms:
            pair = (item.header.frame_id, item.child_frame_id)
            stamp_s = item.header.stamp.sec + item.header.stamp.nanosec / 1e9
            self.tf_pairs.add(pair)
            self.tf_latest_by_pair[pair] = (self.tf_received, stamp_s)
            self.tf_pair_rows.append((
                self.tf_received, pair[0], pair[1], stamp_s, self.clock_sim,
                self.clock_sim - stamp_s if self.clock_sim is not None else None,
            ))
        if any(item.header.frame_id == "map" and item.child_frame_id == "odom"
               for item in message.transforms):
            self.map_odom_received_wall = self.tf_received
        for item in message.transforms:
            if item.header.frame_id == "map" and item.child_frame_id == "odom":
                transform = item.transform
                q = transform.rotation
                yaw = math.atan2(
                    2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z),
                )
                stamp_s = item.header.stamp.sec + item.header.stamp.nanosec / 1e9
                self.map_odom_transform = (
                    transform.translation.x, transform.translation.y, yaw, stamp_s
                )
                self.map_odom_rows.append((
                    self.tf_received, stamp_s, transform.translation.x,
                    transform.translation.y, yaw,
                ))

    def _on_contact(self, topic: str, message: GazeboContacts) -> None:
        wall = time.monotonic()
        pairs = [(item.collision1.name, item.collision2.name) for item in message.contact]
        with self.contact_lock:
            self.contact_message_counts[topic] = self.contact_message_counts.get(topic, 0) + 1
            self.contact_rows.extend(
                (wall, topic, index, name_a, name_b,
                 unexpected_robot_contact(name_a, name_b))
                for index, (name_a, name_b) in enumerate(pairs)
            )

    def _on_watchdog(self, message: String) -> None:
        now = time.monotonic()
        status = parse_watchdog_status(message.data)
        self.watchdog_received = now
        self.watchdog = status
        self.watchdog_raw = message.data
        if status is not None:
            if self.watchdog_epoch is None:
                self.watchdog_epoch = status.epoch
                self.epoch_started_wall = status.source_wall_s
                self.clock_epoch_started_sim_ns = int(
                    status.simulation_time_s * 1_000_000_000
                )
            elif status.epoch != self.watchdog_epoch:
                self.watchdog_epoch = status.epoch
                self.epoch_started_wall = status.source_wall_s
                self.clock_epoch_started_sim_ns = int(
                    status.simulation_time_s * 1_000_000_000
                )
        self.watchdog_rows.append((now, message.data))

    def _on_final(self, message: Twist) -> None:
        self.final_rows.append((time.monotonic(), message.linear.x, message.angular.z))

    def _on_candidate(self, message: TwistStamped) -> None:
        created_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        self.candidate_rows.append((
            time.monotonic(), created_ns / 1e9,
            message.twist.linear.x, message.twist.angular.z, created_ns,
        ))

    def publish_goal(self, x: float, y: float, *, frame_id: str = "odom") -> None:
        if self.nav2_mode:
            if not self.nav2_goal_authorized:
                self.publish_safety_goal(x, y)
                return
            if self.nav2_goal_published:
                return
            if self.nav2_goal_map is None:
                raise RuntimeError("Nav2 world-frame goal was not configured")
            x, y = self.nav2_goal_map
            frame_id = "map"
        elif self.localized_policy_goal_map is not None:
            x, y = self.localized_policy_goal_map
            frame_id = "map"
        message = PoseStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = frame_id
        message.pose.position.x = x
        message.pose.position.y = y
        message.pose.orientation.w = 1.0
        self.goals.publish(message)
        self.goal_rows.append((time.monotonic(), message.header.stamp.sec +
                               message.header.stamp.nanosec / 1e9,
                               frame_id, message.pose.position.x, message.pose.position.y))
        if self.nav2_mode:
            self.nav2_goal_published = True

    def publish_safety_goal(self, x: float, y: float) -> None:
        message = PoseStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "odom"
        message.pose.position.x = x
        message.pose.position.y = y
        message.pose.orientation.w = 1.0
        self.safety_goals.publish(message)
        self.safety_goal_rows.append((
            time.monotonic(),
            message.header.stamp.sec + message.header.stamp.nanosec / 1e9,
            x, y,
        ))

    def publish_initial_pose(self, x: float, y: float, yaw: float) -> None:
        message = PoseWithCovarianceStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "map"
        message.pose.pose.position.x = x
        message.pose.pose.position.y = y
        message.pose.pose.orientation.z = math.sin(yaw / 2.0)
        message.pose.pose.orientation.w = math.cos(yaw / 2.0)
        message.pose.covariance[0] = 0.01
        message.pose.covariance[7] = 0.01
        message.pose.covariance[35] = 0.01
        self.initial_pose_publisher.publish(message)

    def publish_zero_candidate(self, linear_x: float = 0.0, angular_z: float = 0.0) -> None:
        self.publish_candidate(linear_x, angular_z)

    def publish_candidate(self, linear_x: float, angular_z: float) -> None:
        stamp_ns = time.monotonic_ns()
        message = TwistStamped()
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
        message.header.frame_id = "base_link"
        message.twist.linear.x = linear_x
        message.twist.angular.z = angular_z
        if self.candidates is not None:
            self.candidates.publish(message)

    def _nav2_rejection(self, message: TwistStamped, source_sim_ns: int, now_wall: float):
        linear = message.twist.linear
        angular = message.twist.angular
        if not nav2_goal_may_be_published(
            supervisor_armed=self.nav2_supervisor_armed,
            downstream_armed=self.nav2_downstream_armed,
            fresh_post_arm_inputs=self.nav2_post_arm_inputs_fresh,
        ):
            return "safety_authorization_incomplete"
        if not self.nav2_goal_published and (linear.x or angular.z):
            return "nonzero_command_without_authorized_goal"
        return nav2_command_rejection_reason(
            linear_x=linear.x, linear_y=linear.y, linear_z=linear.z,
            angular_x=angular.x, angular_y=angular.y, angular_z=angular.z,
            frame_id=message.header.frame_id, source_sim_ns=source_sim_ns,
            current_sim_ns=self.clock_sim_ns, epoch_started_sim_ns=self.clock_epoch_started_sim_ns,
            clock_received_wall_s=self.clock_received, now_wall_s=now_wall,
            max_linear_mps=self.max_command_linear_mps, max_angular_radps=self.max_command_angular_radps,
            future_tolerance_s=0.0,
        )

    def _record_nav2_command(self, message, sequence, source_sim_ns, decision, reason=""):
        self.nav2_command_rows.append((
            time.monotonic(), sequence, source_sim_ns, self.clock_sim, message.twist.linear.x,
            message.twist.angular.z, decision, reason,
        ))

    def _finish_nav2_command(self, message, sequence, source_sim_ns, rejection):
        self._record_nav2_command(
            message, sequence, source_sim_ns, "rejected" if rejection else "accepted", rejection or "",
        )
        if rejection is not None:
            self.nav2_command_path_failed = True
            self.nav2_pending_command = None
            self.stop_requests.publish(String(data=f"stagec-nav2-invalid-{os.getpid()}-{sequence}"))
        else:
            self.publish_candidate(message.twist.linear.x, message.twist.angular.z)

    def _on_nav2_command(self, message: TwistStamped) -> None:
        if self.nav2_command_path_failed:
            return
        self._resolve_pending_nav2_command()
        if self.nav2_command_path_failed:
            return
        self.nav2_command_sequence += 1
        sequence = self.nav2_command_sequence
        now_wall = time.monotonic()
        source = message.header.stamp
        source_sim_ns = source.sec * 1_000_000_000 + source.nanosec
        if self.nav2_pending_command is not None:
            self._finish_nav2_command(message, sequence, source_sim_ns, "clock_pending_command_overlap")
            return
        rejection = self._nav2_rejection(message, source_sim_ns, now_wall)
        if (rejection == "source_stamp_in_future" and self.nav2_goal_published
                and self.clock_received is not None and 0.0 <= now_wall - self.clock_received <= MAX_AGE_S
                and nav2_clock_wait_decision(
                    source_sim_ns=source_sim_ns, observed_sim_ns=self.clock_sim_ns,
                    source_epoch=self.clock_rewinds, observed_epoch=self.clock_rewinds,
                    received_wall_s=now_wall, now_wall_s=now_wall,
                ) == "wait"):
            self.nav2_pending_command = (message, sequence, source_sim_ns, self.clock_rewinds,
                                         self.clock_epoch_started_sim_ns, self.watchdog_epoch, now_wall)
            self._record_nav2_command(message, sequence, source_sim_ns, "deferred", rejection)
            return
        self._finish_nav2_command(message, sequence, source_sim_ns, rejection)

    def _resolve_pending_nav2_command(self) -> None:
        if self.nav2_pending_command is None:
            return
        message, sequence, source, rewinds, epoch_start, watchdog_epoch, receipt = self.nav2_pending_command
        now_wall = time.monotonic()
        decision = nav2_clock_wait_decision(
            source_sim_ns=source, observed_sim_ns=self.clock_sim_ns,
            source_epoch=rewinds, observed_epoch=self.clock_rewinds,
            received_wall_s=receipt, now_wall_s=now_wall,
        )
        if (epoch_start, watchdog_epoch) != (self.clock_epoch_started_sim_ns, self.watchdog_epoch):
            decision = "reject"
        if decision == "wait":
            return
        self.nav2_pending_command = None
        rejection = ("clock_did_not_confirm_command" if decision == "reject"
                     else self._nav2_rejection(message, source, now_wall))
        self._finish_nav2_command(message, sequence, source, rejection)

    def _on_nav2_action_status(self, message: GoalStatusArray) -> None:
        self.nav2_action_status_rows.append((
            time.monotonic(),
            tuple((bytes(item.goal_info.goal_id.uuid).hex(), item.status)
                  for item in message.status_list),
        ))

    def freshness_failures(self, *, allow_leased: bool = False) -> list[str]:
        # Copy callback-owned immutable values before sampling time. Reading
        # a newly received timestamp after `now` can otherwise look like an
        # invalid future message and be mislabelled as stale. This never extends
        # the 300 ms budget: time elapsed while copying counts against age.
        state = SimpleNamespace(**{name: getattr(self, name) for name in (
            'amcl_transform_tolerance_s',
            'boot_id',
            'clock_count',
            'clock_received',
            'clock_rewinds',
            'clock_sim',
            'epoch_started_wall',
            'odom_count',
            'odom_pose',
            'odom_received',
            'odom_sim',
            'require_map_odom_tf',
            'scan_count',
            'scan_invalid',
            'scan_received',
            'scan_sim',
            'tf_count',
            'tf_latest_by_pair',
            'tf_received',
            'watchdog',
            'watchdog_epoch',
            'watchdog_received',
        )})
        state.tf_latest_by_pair = state.tf_latest_by_pair.copy()
        now = time.monotonic()
        failures = []
        for name, received in (
            ("clock", state.clock_received), ("scan", state.scan_received),
            ("odom", state.odom_received), ("tf", state.tf_received),
            ("watchdog", state.watchdog_received),
        ):
            if received is None or not 0.0 <= now - received <= MAX_AGE_S:
                failures.append(name + "_stale")
        if state.clock_count < 2 or state.clock_rewinds or state.clock_sim is None:
            failures.append("clock_invalid")
        if (state.scan_count < 2 or state.scan_invalid or state.scan_sim is None
                or state.clock_sim is None or abs(state.clock_sim - state.scan_sim) > MAX_AGE_S):
            failures.append("scan_invalid_or_unsynchronized")
        if (state.odom_count < 2 or state.odom_pose is None or state.odom_sim is None
                or state.clock_sim is None or abs(state.clock_sim - state.odom_sim) > MAX_AGE_S):
            failures.append("odometry_invalid_or_unsynchronized")
        base_tf = state.tf_latest_by_pair.get(("odom", "base_footprint"))
        if (state.tf_count < 2 or base_tf is None
                or not 0.0 <= now - base_tf[0] <= MAX_AGE_S
                or not transform_stamp_is_valid(
                    base_tf[1], state.clock_sim, max_age_s=MAX_AGE_S,
                    max_future_s=MAX_AGE_S,
                )):
            failures.append("tf_invalid_or_unsynchronized")
        if state.require_map_odom_tf:
            map_odom_tf = state.tf_latest_by_pair.get(("map", "odom"))
            if (map_odom_tf is None
                    or not 0.0 <= now - map_odom_tf[0] <= MAX_AGE_S
                    or not transform_stamp_is_valid(
                        map_odom_tf[1], state.clock_sim, max_age_s=MAX_AGE_S,
                        max_future_s=state.amcl_transform_tolerance_s + 0.000001,
                    )):
                failures.append("map_odom_tf_invalid_or_unsynchronized")
        if state.watchdog is None:
            failures.append("watchdog_status_invalid")
        elif allow_leased:
            source_age = now - state.watchdog.source_wall_s
            if (state.watchdog.boot_id != state.boot_id
                    or state.watchdog.epoch != state.watchdog_epoch
                    or state.watchdog.source_wall_s < (state.epoch_started_wall or now)):
                failures.append("watchdog_wrong_clock_domain_or_epoch")
            elif not -0.000002 <= source_age <= MAX_AGE_S:
                failures.append("watchdog_source_stale")
        elif not watchdog_status_is_ready(
            state.watchdog, now_wall_s=now, expected_boot_id=state.boot_id,
            expected_epoch=state.watchdog_epoch,
            epoch_started_wall_s=state.epoch_started_wall or now,
            max_age_s=MAX_AGE_S,
        ):
            failures.append("watchdog_not_fresh_or_safe")
        allowed_states = {"awaiting_command", "zero_only"}
        if allow_leased:
            allowed_states.add("leased")
        if state.watchdog is not None and state.watchdog.state not in allowed_states:
            failures.append("watchdog_unsafe_state:" + state.watchdog.state)
        if (state.watchdog is not None and state.clock_sim is not None
                and abs(state.clock_sim - state.watchdog.simulation_time_s) > MAX_AGE_S):
            failures.append("watchdog_sim_time_out_of_sync")
        if state.watchdog is not None and not state.watchdog.wheel_targets_zero:
            failures.append("wheel_target_nonzero")
        self.last_freshness_evaluation = {
            "evaluation_monotonic_s": now,
            "receipt_ages_s": {name: None if received is None else now - received
                for name, received in (
                    ("clock", state.clock_received), ("scan", state.scan_received),
                    ("odom", state.odom_received), ("tf", state.tf_received),
                    ("watchdog", state.watchdog_received),
                )},
            "watchdog_source_age_s": (
                None if state.watchdog is None else now - state.watchdog.source_wall_s
            ),
            "watchdog_epoch": state.watchdog_epoch,
            "failures": list(failures),
        }
        return failures

    def record_readiness(self, phase: str, now: float, failures: list[str]) -> None:
        status = self.watchdog
        source_wall = status.source_wall_s if status is not None else None
        status_sim = status.simulation_time_s if status is not None else None
        self.readiness_rows.append((
            now, phase, self.clock_sim, self.scan_sim, self.odom_sim, self.tf_sim,
            source_wall, status_sim,
            (now - source_wall) * 1000.0 if source_wall is not None else None,
            self.clock_sim - status_sim
            if self.clock_sim is not None and status_sim is not None else None,
            "|".join(failures),
        ))


def _gazebo_endpoint_snapshot(node: GazeboNode, topic: str) -> dict:
    publishers, subscribers = node.topic_info(topic)
    return {
        "topic": topic,
        "monotonic_ns": time.monotonic_ns(),
        "publishers": [{"control": item.ctrl, "type": item.msg_type_name} for item in publishers],
        "subscribers": [{"control": item.ctrl, "type": item.msg_type_name} for item in subscribers],
    }


def _request_gazebo_service(
    service: str,
    message_type: str,
    request_body: str,
    expected_data,
    *,
    env: dict[str, str],
    timeout_ms: int,
    boot_id: str,
    trace_path: Path,
    executor_thread: threading.Thread,
    refresh_heartbeat,
) -> tuple[bool, dict | None]:
    event_id = f"gz-service-{os.getpid()}-{time.monotonic_ns()}"
    command = [
        "gz", "service", "-s", service,
        "--reqtype", message_type, "--reptype", message_type,
        "--timeout", str(timeout_ms), "--req", request_body,
    ]
    started_ns = time.monotonic_ns()
    process = subprocess.Popen(
        command, env=env, text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
        start_new_session=True,
    )
    poll_count = 0
    deadline = time.monotonic() + timeout_ms / 1000.0 + 0.75
    try:
        while process.poll() is None:
            refresh_heartbeat()
            _wait_for_executor(executor_thread)
            poll_count += 1
            if time.monotonic() >= deadline:
                raise TimeoutError(f"Gazebo service call exceeded {timeout_ms} ms: {service}")
        stdout, stderr = process.communicate()
        try:
            response = yaml.safe_load(stdout or "")
        except yaml.YAMLError:
            response = None
        succeeded = (
            process.returncode == 0 and isinstance(response, dict)
            and response.get("data") == expected_data
        )
        row = {
            "event": "gazebo_service_completed",
            "event_id": event_id,
            "clock": "CLOCK_MONOTONIC",
            "boot_id": boot_id,
            "started_monotonic_ns": started_ns,
            "completed_monotonic_ns": time.monotonic_ns(),
            "caller_pid": os.getpid(),
            "service_pid": process.pid,
            "service": service,
            "message_type": message_type,
            "request": request_body,
            "timeout_ms": timeout_ms,
            "poll_count": poll_count,
            "returncode": process.returncode,
            "response": response,
            "stdout": stdout,
            "stderr": stderr,
            "success": succeeded,
        }
        with trace_path.open("a", encoding="utf-8") as trace_file:
            trace_file.write(json.dumps(row, sort_keys=True) + "\n")
            trace_file.flush()
        return succeeded, response if isinstance(response, dict) else None
    except BaseException as exc:
        if process.poll() is None:
            try:
                _stop_process_group(
                    process, trace_path.with_name(f"{trace_path.stem}_{event_id}.cleanup.json")
                )
            except Exception:
                pass
        with trace_path.open("a", encoding="utf-8") as trace_file:
            trace_file.write(json.dumps({
                "event": "gazebo_service_failed",
                "event_id": event_id,
                "clock": "CLOCK_MONOTONIC",
                "boot_id": boot_id,
                "started_monotonic_ns": started_ns,
                "completed_monotonic_ns": time.monotonic_ns(),
                "caller_pid": os.getpid(),
                "service_pid": process.pid,
                "service": service,
                "message_type": message_type,
                "request": request_body,
                "timeout_ms": timeout_ms,
                "poll_count": poll_count,
                "returncode": process.poll(),
                "error": repr(exc),
            }, sort_keys=True) + "\n")
            trace_file.flush()
        raise


def _endpoint_rows(node: Node, topic: str) -> list[dict]:
    return [{
        "node": item.node_name, "namespace": item.node_namespace,
        "type": item.topic_type, "gid": bytes(item.endpoint_gid).hex(),
        "qos": {
            "reliability": str(item.qos_profile.reliability),
            "durability": str(item.qos_profile.durability),
            "history": str(item.qos_profile.history),
            "depth": item.qos_profile.depth,
        },
    } for item in node.get_publishers_info_by_topic(topic)]


def _write_csv(path: Path, header: tuple[str, ...], rows: list[tuple]) -> None:
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        writer.writerows(rows)


def _contact_topics(world_path: Path) -> tuple[str, ...]:
    root = ET.parse(world_path).getroot()
    topics = {
        (element.text or "").strip()
        for element in root.findall(".//sensor[@type='contact']/contact/topic")
        if (element.text or "").strip()
    }
    if not topics or any(not topic.startswith("/") for topic in topics):
        raise RuntimeError("world must declare absolute Gazebo contact sensor topics")
    return tuple(sorted(topics))


def _read_benchmark_arm_event(
    trace_path: Path,
    *,
    expected_boot_id: str,
    expected_epoch: int,
    expected_process_id: int,
    refresh_heartbeat,
    timeout_wall_s: float = 1.0,
) -> dict:
    deadline = time.monotonic() + timeout_wall_s
    while time.monotonic() < deadline:
        if trace_path.exists():
            content = trace_path.read_text(encoding="utf-8")
            lines = content.splitlines()
            if content and not content.endswith("\n"):
                lines = lines[:-1]
            events = [json.loads(line) for line in lines if line]
            armed = [row for row in events if row.get("event") == "armed"]
            if len(armed) > 1:
                raise RuntimeError("watchdog trace contains duplicate arm events")
            if armed:
                benchmark_arm_sim_time_s_from_event(
                    armed[0], expected_boot_id=expected_boot_id,
                    expected_epoch=expected_epoch,
                    expected_process_id=expected_process_id,
                )
                return armed[0]
        refresh_heartbeat()
        time.sleep(0.01)
    raise TimeoutError("watchdog's explicit arm event was not durably observable")


def _read_benchmark_arm_sim_time(*args, **kwargs) -> float:
    event = _read_benchmark_arm_event(*args, **kwargs)
    return event["sim_ns"] / 1_000_000_000.0


def _qualify_localization_loss(observer, executor_thread, supervisor, localizer_launch, *,
                               trace_path, output, boot_id, goal_odom, refresh_heartbeat):
    """Fault-containment fixture: no policy, zero candidates and no recovery arm call.

    Only the intentionally missing map->odom dependency is exempt from the test
    observer's positive-health assertion. The actual supervisor remains unchanged
    and must revoke both core authorization and its ROS arm session.
    """
    if localizer_launch is None or localizer_launch.poll() is not None:
        raise RuntimeError("owned localizer launch is not alive")
    candidates = [row for row in _process_group_members(localizer_launch.pid)
                  if row["state"] not in ("T", "Z")
                  and any(Path(arg).name == "component_container_isolated"
                          for arg in row["command_line"])
                  and "__node:=stage_c_nav2_container" in row["command_line"]]
    if len(candidates) != 1:
        raise RuntimeError("cannot identify the unique owned AMCL component container")
    identity = candidates[0]
    identity["boot_id"] = boot_id
    if not _same_process_is_running(identity):
        raise RuntimeError("localizer process identity changed before fault injection")
    rows = []
    start_ns = time.monotonic_ns()
    result = {"result": "FAIL", "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
              "trigger_monotonic_ns": start_ns, "trigger": "owned AMCL container SIGSTOP",
              "localizer_identity": identity, "maximum_disarm_wall_s": 0.85,
              "automatic_arm_requested": False, "included_in_benchmark": False}
    receipt = output / "localization_loss_qualification.json"

    def zero_and_check():
        refresh_heartbeat()
        _wait_for_executor(executor_thread)
        if supervisor.poll() is not None or not _same_process_is_running(identity):
            raise RuntimeError("supervisor or owned localizer died during fault containment")
        observer.publish_goal(*goal_odom)
        observer.publish_zero_candidate()
        failures = [item for item in observer.freshness_failures(allow_leased=True)
                    if item != "map_odom_tf_invalid_or_unsynchronized"]
        if failures:
            raise RuntimeError("unrelated safety failure during localization injection: " + ",".join(failures))
        if observer.watchdog is None or observer.watchdog.state != "leased":
            raise RuntimeError("downstream zero-only lease lost during localization injection")
        if any(v != 0.0 or w != 0.0 for _, v, w in observer.final_rows):
            raise RuntimeError("nonzero final command in localization zero-only fault fixture")

    with trace_path.open(encoding="utf-8") as stream:
        # Drain initial complete records so re-arm detection covers this exact fault.
        for line in stream:
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError as exc:
                raise RuntimeError("supervisor trace incomplete before localization injection") from exc
        os.kill(identity["pid"], signal.SIGSTOP)
        try:
            deadline = start_ns / 1e9 + 0.85
            fault = None
            while time.monotonic() < deadline:
                zero_and_check()
                for line in stream:
                    row = json.loads(line)
                    rows.append(row)
                    if (row.get("event") == "supervisor_decision"
                            and row.get("monotonic_ns", 0) >= start_ns
                            and row.get("reason") == "localization_fault"
                            and row.get("has_arm_authorization") is False
                            and row.get("has_active_arm_session") is False):
                        fault = row
                if fault is not None:
                    break
                time.sleep(0.005)
            if fault is None:
                raise RuntimeError("actual supervisor did not revoke authorization after AMCL loss within 0.85 s")
            result["disarm_event"] = fault
            result["disarm_latency_wall_s"] = (fault["monotonic_ns"] - start_ns) / 1e9
        finally:
            # Resume only the owned original process so normal cleanup can proceed.
            if _same_process_is_running(identity):
                os.kill(identity["pid"], signal.SIGCONT)
                result["resume_monotonic_ns"] = time.monotonic_ns()
            receipt.write_text(json.dumps(result, indent=2), encoding="utf-8")
        recovery_deadline = time.monotonic() + 5.0
        first_fresh_ns = None
        while time.monotonic() < recovery_deadline:
            zero_and_check()
            for line in stream:
                row = json.loads(line)
                rows.append(row)
                if row.get("monotonic_ns", 0) < result["resume_monotonic_ns"]:
                    continue
                if row.get("event") == "arm_transition" and row.get("accepted") is True:
                    raise RuntimeError("unexpected automatic re-arm after localization recovery")
                if row.get("event") == "supervisor_decision":
                    if (row.get("has_arm_authorization") is not False
                            or row.get("has_active_arm_session") is not False):
                        raise RuntimeError("control authorization survived localization loss")
                    if row.get("has_valid_localization") is True and row.get("reason") == "disarmed":
                        first_fresh_ns = first_fresh_ns or row["monotonic_ns"]
                        if row["monotonic_ns"] - first_fresh_ns >= 350_000_000:
                            if observer.freshness_failures(allow_leased=True):
                                raise RuntimeError("localization recovery lacks current synchronized inputs")
                            result.update(result="PASS", fresh_disarmed_event=row,
                                          first_fresh_disarmed_monotonic_ns=first_fresh_ns)
                            receipt.write_text(json.dumps(result, indent=2), encoding="utf-8")
                            return result
            time.sleep(0.005)
        raise RuntimeError("fresh localization did not recover to a persistently disarmed state")


def _append_localization_refresh_event(path: Path, event: dict) -> None:
    with path.open("a", encoding="utf-8") as stream:
        stream.write(json.dumps(event, sort_keys=True) + "\n")
        stream.flush()


def _request_fresh_amcl_measurement(
    observer: ReadinessObserver,
    executor_thread: threading.Thread,
    client,
    readiness_client,
    *,
    trace_path: Path,
    boot_id: str,
    request_id: int,
    keepalive,
    is_disarmed,
    timeout_s: float = 1.5,
) -> dict:
    """Request a no-motion AMCL update and verify it through the actual supervisor."""
    if not is_disarmed():
        raise RuntimeError("AMCL no-motion refresh is forbidden after either owner arms")
    watchdog = observer.watchdog
    if (
        watchdog is None
        or watchdog.state != "zero_only"
        or not watchdog.wheel_targets_zero
        or watchdog.epoch != observer.clock_rewinds
    ):
        raise RuntimeError("AMCL refresh requires the current disarmed zero-target watchdog epoch")
    failures = [
        failure for failure in observer.freshness_failures()
        if failure != "map_odom_tf_invalid_or_unsynchronized"
    ]
    if failures:
        raise RuntimeError(
            "AMCL refresh requires fresh synchronized clock/sensors/watchdog: "
            + ",".join(failures)
        )
    if (
        observer.clock_sim is None
        or observer.scan_sim is None
        or abs(observer.clock_sim - observer.scan_sim) > MAX_AGE_S
    ):
        raise RuntimeError("AMCL refresh lacks a fresh current-epoch scan")
    if not client.service_is_ready():
        raise RuntimeError("AMCL no-motion update service became unavailable")
    if type(timeout_s) not in (int, float) or not math.isfinite(timeout_s) or timeout_s <= 0:
        raise ValueError("AMCL measurement wait must be positive and finite")

    active_epoch = watchdog.epoch
    request_wall_ns = time.monotonic_ns()
    request_wall_s = request_wall_ns / 1_000_000_000
    request_sim_s = observer.clock_sim
    request_sim_ns = observer.clock_sim_ns
    if request_sim_ns is None:
        raise RuntimeError("AMCL refresh requires an integer ROS simulation timestamp")
    epoch_started_sim_ns = observer.clock_epoch_started_sim_ns
    pose_count_before = len(observer.localization_pose_rows)
    observer_previous_source_sim_ns = (
        observer.localization_pose_rows[-1]["source_sim_ns"]
        if observer.localization_pose_rows else None
    )
    request_record = {
        "event": "request",
        "clock": "CLOCK_MONOTONIC",
        "boot_id": boot_id,
        "pid": os.getpid(),
        "request_id": request_id,
        "monotonic_ns": request_wall_ns,
        "simulation_time_s": request_sim_s,
        "epoch": active_epoch,
        "watchdog_state": watchdog.state,
        "wheel_targets_zero": watchdog.wheel_targets_zero,
        "supervisor_armed": False,
        "downstream_armed": False,
        "observer_pose_count_before": pose_count_before,
        "observer_previous_pose_source_sim_ns": observer_previous_source_sim_ns,
        "service": "/request_nomotion_update",
        "authorization_source": "/policy_safety/arm_readiness",
    }
    _append_localization_refresh_event(trace_path, request_record)
    update_future = client.call_async(Empty.Request())
    readiness_future = None
    next_readiness_poll = request_wall_s
    deadline = request_wall_s + timeout_s
    acknowledged = False
    latest_readiness = None
    latest_readiness_received_ns = None

    while time.monotonic() < deadline:
        keepalive()
        if not is_disarmed():
            raise RuntimeError("an owner armed during AMCL refresh; refusing localization authorization")
        current_watchdog = observer.watchdog
        if (
            current_watchdog is None
            or current_watchdog.state != "zero_only"
            or not current_watchdog.wheel_targets_zero
            or current_watchdog.epoch != active_epoch
            or observer.clock_rewinds != active_epoch
        ):
            raise RuntimeError("watchdog or clock epoch changed while awaiting AMCL measurement")
        current_failures = [
            failure for failure in observer.freshness_failures()
            if failure != "map_odom_tf_invalid_or_unsynchronized"
        ]
        if current_failures:
            raise RuntimeError(
                "readiness degraded while awaiting AMCL measurement: "
                + ",".join(current_failures)
            )

        now_wall_s = time.monotonic()
        now_wall_ns = time.monotonic_ns()
        if not acknowledged and update_future.done():
            response = update_future.result()
            if response is None:
                raise RuntimeError("AMCL no-motion service returned no response")
            acknowledged = True
            _append_localization_refresh_event(trace_path, {
                "event": "service_ack",
                "clock": "CLOCK_MONOTONIC",
                "boot_id": boot_id,
                "pid": os.getpid(),
                "request_id": request_id,
                "monotonic_ns": now_wall_ns,
                "simulation_time_s": observer.clock_sim,
                "epoch": active_epoch,
                "ack_is_not_localization_authorization": True,
            })

        if readiness_future is not None and readiness_future.done():
            readiness_response = readiness_future.result()
            if readiness_response is None:
                raise RuntimeError("supervisor arm-readiness service returned no response")
            try:
                status = json.loads(readiness_response.message)
            except (TypeError, json.JSONDecodeError) as error:
                raise RuntimeError("supervisor arm-readiness response was malformed") from error
            latest_readiness_received_ns = time.monotonic_ns()
            latest_readiness = {
                "success": readiness_response.success is True,
                "status": status,
                "received_monotonic_ns": latest_readiness_received_ns,
            }
            _append_localization_refresh_event(trace_path, {
                "event": "supervisor_readiness_observed",
                "clock": "CLOCK_MONOTONIC",
                "boot_id": boot_id,
                "pid": os.getpid(),
                "request_id": request_id,
                "monotonic_ns": latest_readiness_received_ns,
                "epoch": status.get("epoch"),
                "readiness_success": readiness_response.success is True,
                "localization_reason": status.get("localization_reason"),
                "has_valid_localization": status.get("has_valid_localization"),
                "localization_measurement": status.get("localization_measurement"),
                "observer_pose_count": len(observer.localization_pose_rows),
                "observer_pose_count_after_request": len(observer.localization_pose_rows[pose_count_before:]),
                "supervisor_armed": False,
                "downstream_armed": False,
            })
            readiness_future = None
            next_readiness_poll = now_wall_s + 0.05

            if acknowledged and supervisor_localization_is_fresh_after_request(
                request_wall_ns=request_wall_ns,
                request_sim_ns=request_sim_ns,
                active_epoch=active_epoch,
                now_wall_ns=latest_readiness_received_ns,
                status=status,
                maximum_age_sim_ns=300_000_000,
                maximum_wall_age_ns=300_000_000,
                maximum_scan_skew_sim_ns=150_000_000,
            ):
                measurement = dict(status["localization_measurement"])
                measurement["source_sim_ns"] = measurement["amcl_pose_source_sim_ns"]
                measurement["source_sim_s"] = measurement["amcl_pose_source_sim_ns"] / 1e9
                map_measurement_age = (
                    measurement["current_sim_ns"] - measurement["map_transform_scan_sim_ns"]
                ) / 1e9
                correction_age = (
                    measurement["current_sim_ns"] - measurement["amcl_pose_source_sim_ns"]
                ) / 1e9
                _append_localization_refresh_event(trace_path, {
                    "event": "fresh_measurement_verified_by_supervisor",
                    "clock": "CLOCK_MONOTONIC",
                    "boot_id": boot_id,
                    "pid": os.getpid(),
                    "request_id": request_id,
                    "monotonic_ns": latest_readiness_received_ns,
                    "simulation_time_s": measurement["current_sim_ns"] / 1e9,
                    "epoch": active_epoch,
                    "measurement": measurement,
                    "source_age_sim_s": map_measurement_age,
                    "amcl_pose_correction_age_sim_s": correction_age,
                    "service_ack_is_not_authorization": True,
                    "verification_source": "actual_supervisor_arm_readiness",
                    "observer_pose_count_after_request": len(observer.localization_pose_rows[pose_count_before:]),
                    "supervisor_armed": False,
                    "downstream_armed": False,
                })
                return {
                    "success": True,
                    "service_acknowledged": acknowledged,
                    "request_id": request_id,
                    "request_sim_s": request_sim_s,
                    "request_sim_ns": request_sim_ns,
                    "measurement": measurement,
                    "source_age_sim_s": map_measurement_age,
                    "amcl_pose_correction_age_sim_s": correction_age,
                    "supervisor_readiness": latest_readiness,
                }

        if (
            acknowledged
            and readiness_future is None
            and now_wall_s >= next_readiness_poll
            and readiness_client.service_is_ready()
        ):
            readiness_future = readiness_client.call_async(Trigger.Request())

        observer.publish_zero_candidate()
        _wait_for_executor(executor_thread)

    observer_samples = observer.localization_pose_rows[pose_count_before:]
    _append_localization_refresh_event(trace_path, {
        "event": "measurement_timeout",
        "clock": "CLOCK_MONOTONIC",
        "boot_id": boot_id,
        "pid": os.getpid(),
        "request_id": request_id,
        "monotonic_ns": time.monotonic_ns(),
        "simulation_time_s": observer.clock_sim,
        "epoch": active_epoch,
        "service_acknowledged": acknowledged,
        "observer_pose_count_after": len(observer_samples),
        "observer_pose_samples_after_request": observer_samples[-10:],
        "last_supervisor_readiness": latest_readiness,
        "supervisor_armed": False,
        "downstream_armed": False,
    })
    return {
        "success": False,
        "service_acknowledged": acknowledged,
        "request_id": request_id,
        "request_sim_s": request_sim_s,
        "request_sim_ns": request_sim_ns,
        "measurement": None,
        "reason": "supervisor did not confirm a fresh post-request AMCL measurement within the bound",
        "last_supervisor_readiness": latest_readiness,
        "observer_pose_samples_after": observer_samples[-10:],
    }


def run(manifest_path: Path, scenario_id: str, output: Path, *,
        pulse_duration_s: float = 0.0, pulse_linear_mps: float = 0.0,
        pulse_angular_radps: float = 0.0, algorithm: str | None = None,
        checkpoint: Path | None = None, expected_sha256: str | None = None,
        navigation_method: str | None = None,
        nav2_params_file: Path = Path("ai/configs/navigation_benchmark/nav2_params.yaml"),
        nav2_composed: bool = False,
        retain_nav2_behavior_plugins: bool = False,
        qualification_scan_hz: int = 20,
        policy_max_linear_mps: float = 0.02,
        policy_max_angular_radps: float = 0.04,
        benchmark_navigation: bool = False, navigation_episode: bool = False,
        exercise_external_abort_guard: bool = False,
        episode_timeout_sim_s: float = 120.0, scheduled_stop: bool = False,
        policy_pilot_window_s: float = 0.0,
        qualify_motion_envelope: bool = False,
        navigation_pilot_window_s: float = 0.0,
        amcl_goal_assistance_enabled: bool = False,
        localization_loss_qualification: bool = False,
        prearm_only: bool = False,
        localization_refresh_probe: bool = False,
        terminal_drain_zero_only: bool = False,
        benchmark_plan_path: Path | None = None,
        benchmark_entry_id: str | None = None) -> dict:
    if type(prearm_only) is not bool:
        raise ValueError("pre-arm-only mode must be a boolean")
    if type(localization_refresh_probe) is not bool or (
        localization_refresh_probe and not (
            prearm_only and benchmark_navigation and amcl_goal_assistance_enabled
            and algorithm is None and navigation_method is None
        )
    ):
        raise ValueError(
            "localization refresh probe requires disarmed zero-only AMCL pre-arm mode"
        )
    if type(navigation_pilot_window_s) not in (int, float) or not math.isfinite(navigation_pilot_window_s):
        raise ValueError("navigation pilot window must be finite")
    is_navigation_pilot = navigation_pilot_window_s != 0.0
    if type(terminal_drain_zero_only) is not bool or (
        terminal_drain_zero_only and not (
            benchmark_navigation and navigation_episode and navigation_method == "nav2"
            and algorithm is None and pulse_duration_s == 0.0
            and not is_navigation_pilot and benchmark_plan_path is None
        )
    ):
        raise ValueError("terminal-drain zero qualification requires an unplanned zero-only Nav2 episode")
    if is_navigation_pilot and not navigation_pilot_window_is_valid(
        navigation_pilot_window_s, is_benchmark_navigation=benchmark_navigation,
        is_navigation_episode=navigation_episode,
        method_count=int(algorithm is not None) + int(navigation_method is not None),
        max_linear_mps=policy_max_linear_mps, max_angular_radps=policy_max_angular_radps,
    ):
        raise ValueError("navigation pilot requires one method, episode mode, a 2.5 < window <= 60 s "
                         "wall limit and qualified caps <= 0.07 m/s, 0.15 rad/s")
    if qualify_motion_envelope:
        if not motion_envelope_qualification_is_valid(
            pulse_duration_s, linear_mps=pulse_linear_mps, angular_radps=pulse_angular_radps,
            is_benchmark_navigation=benchmark_navigation,
            has_external_abort_guard=exercise_external_abort_guard,
            has_scheduled_stop=scheduled_stop,
            is_policy_controlled=algorithm is not None,
            is_navigation_episode=navigation_episode,
            has_navigation_method=navigation_method is not None,
        ) or policy_pilot_window_s != 0.0:
            raise ValueError("motion-envelope qualification requires an explicit bounded synthetic pulse, "
                             "dual scheduled stop, independent guard and no policy/episode")
        if (pulse_linear_mps > policy_max_linear_mps
                or abs(pulse_angular_radps) > policy_max_angular_radps):
            raise ValueError("qualification pulse exceeds configured supervisor limits")
    if (type(policy_pilot_window_s) not in (int, float)
            or not math.isfinite(policy_pilot_window_s)):
        raise ValueError("policy pilot window must be a finite number")
    is_policy_pilot = policy_pilot_window_s != 0.0
    if is_policy_pilot:
        if not controlled_policy_pilot_is_valid(
            policy_pilot_window_s,
            is_policy_controlled=algorithm is not None,
            is_benchmark_navigation=benchmark_navigation,
            is_navigation_episode=navigation_episode,
            has_external_abort_guard=exercise_external_abort_guard,
            pulse_duration_s=pulse_duration_s,
            max_linear_mps=policy_max_linear_mps,
            max_angular_radps=policy_max_angular_radps,
        ):
            raise ValueError(
                "explicit policy pilot needs 0.8 < window <= 2.5 s, the independent abort guard, "
                "benchmark watchdog mode, no episode/smoke window and caps <= 0.02 m/s, 0.04 rad/s"
            )
        pulse_duration_s = policy_pilot_window_s
    if (
        (not is_policy_pilot and not qualify_motion_envelope and not bounded_motion_window_is_valid(
            pulse_duration_s, policy_controlled=algorithm is not None
        ))
        or not math.isfinite(pulse_linear_mps)
        or not 0.0 <= pulse_linear_mps <= (0.07 if qualify_motion_envelope else 0.02)
        or not math.isfinite(pulse_angular_radps)
        or abs(pulse_angular_radps) > (0.15 if qualify_motion_envelope else 0.04)
        or (pulse_duration_s == 0.0 and (pulse_linear_mps != 0.0 or pulse_angular_radps != 0.0))
        or (
            pulse_duration_s > 0.0
            and pulse_linear_mps == 0.0
            and pulse_angular_radps == 0.0
            and algorithm is None
        )
    ):
        raise ValueError(
            "policy window limited to 0.8 s, synthetic pulse to 0.5 s, 0.02 m/s, "
            "and 0.04 rad/s; zero-only is default"
        )
    if scheduled_stop and (algorithm is not None or navigation_method is not None
                           or navigation_episode or not benchmark_navigation
                           or not exercise_external_abort_guard):
        raise ValueError("scheduled stop requires an isolated zero or synthetic pulse with abort guard")
    if qualification_scan_hz not in (20, 30) or (
        qualification_scan_hz != 20 and not benchmark_navigation
    ):
        raise ValueError("alternate scan cadence requires Stage C validation")
    policy_mode = algorithm is not None
    bounded_policy_stop = policy_mode and pulse_duration_s > 0.0
    nav2_mode = navigation_method == "nav2"
    if type(amcl_goal_assistance_enabled) is not bool or (
        amcl_goal_assistance_enabled and (not benchmark_navigation or nav2_mode)
    ):
        raise ValueError("AMCL goal assistance is an explicit policy/zero-only benchmark-mode option")
    uses_localization = nav2_mode or amcl_goal_assistance_enabled
    if prearm_only and (
        not benchmark_navigation or pulse_duration_s != 0.0 or navigation_episode
        or is_policy_pilot or is_navigation_pilot or scheduled_stop
        or qualify_motion_envelope or nav2_mode
    ):
        raise ValueError(
            "pre-arm-only mode requires benchmark readiness, no motion window, no episode, "
            "no scheduled stop and no Nav2 navigation method"
        )
    if type(localization_loss_qualification) is not bool or (
        localization_loss_qualification and not (
            amcl_goal_assistance_enabled and nav2_composed and benchmark_navigation
            and exercise_external_abort_guard and algorithm is None
            and navigation_method is None and not navigation_episode
            and pulse_duration_s == 0.0 and not scheduled_stop
        )
    ):
        raise ValueError("localization-loss qualification requires the explicit composed AMCL zero-only fixture")
    if retain_nav2_behavior_plugins and not nav2_composed:
        raise ValueError("retaining behavior plugins requires composed Nav2 bringup")
    if nav2_composed and not uses_localization:
        raise ValueError("composed bringup requires Nav2")
    if navigation_method not in {None, "nav2"}:
        raise ValueError("navigation method must be omitted or nav2")
    if nav2_mode and policy_mode:
        raise ValueError("Nav2 and PPO/SAC cannot be active in the same episode")
    if navigation_episode and exercise_external_abort_guard:
        raise ValueError("navigation episode and explicit abort-guard mode are exclusive")
    if exercise_external_abort_guard and (navigation_episode or not benchmark_navigation):
        raise ValueError(
            "explicit abort-guard mode requires benchmark mode and no policy-navigation episode"
        )
    if pulse_duration_s > 0.0 and not exercise_external_abort_guard:
        raise ValueError("bounded motion requires the independent heartbeat abort monitor")
    if navigation_episode and (
        not (policy_mode or nav2_mode) or not benchmark_navigation
        or pulse_duration_s != 0.0
        or not math.isfinite(episode_timeout_sim_s) or episode_timeout_sim_s != 120.0
    ):
        raise ValueError(
            "navigation episodes require one method, benchmark mode and the frozen 120 s timeout"
        )
    maximum_policy_linear = 0.25 if benchmark_navigation else 0.03
    maximum_policy_angular = 0.7 if benchmark_navigation else 0.08
    if (not math.isfinite(policy_max_linear_mps)
            or not 0.0 < policy_max_linear_mps <= maximum_policy_linear
            or not math.isfinite(policy_max_angular_radps)
            or not 0.0 < policy_max_angular_radps <= maximum_policy_angular):
        raise ValueError(
            "policy caps exceed the active watchdog mode's DiffDrive safety envelope"
        )
    if policy_mode:
        if (algorithm not in {"ppo", "sac"} or checkpoint is None or expected_sha256 is None
                or (pulse_duration_s <= 0.0 and not navigation_episode and not prearm_only)
                or pulse_linear_mps != 0.0
                or pulse_angular_radps != 0.0):
            raise ValueError(
                "PPO/SAC requires a checkpoint and either a bounded active window, "
                "navigation episode or disarmed pre-arm-only mode"
            )
        if hashlib.sha256(checkpoint.read_bytes()).hexdigest() != expected_sha256:
            raise ValueError("policy checkpoint SHA-256 differs from the verified identity")
    elif checkpoint is not None or expected_sha256 is not None:
        raise ValueError("checkpoint options require an explicit PPO/SAC algorithm")
    output = output.resolve()
    benchmark_plan = None
    benchmark_entry = None
    benchmark_plan_sha256 = None
    if (benchmark_plan_path is None) != (benchmark_entry_id is None):
        raise ValueError("held-out execution requires both a frozen benchmark plan and entry ID")
    if benchmark_plan_path is not None:
        benchmark_plan_path = benchmark_plan_path.resolve()
        benchmark_plan = load_benchmark_plan(benchmark_plan_path)
        workspace_root = Path(__file__).resolve().parents[2]
        validate_plan_current(benchmark_plan, workspace_root)
        benchmark_entry = get_plan_entry(benchmark_plan, benchmark_entry_id)
        benchmark_plan_sha256 = benchmark_plan["plan_sha256"]
        method = (algorithm or navigation_method or "").lower()
        if (benchmark_entry.get("split") != "held_out_test"
                or benchmark_entry.get("scenario_id") != scenario_id
                or benchmark_entry.get("method") != method
                or not benchmark_navigation or not navigation_episode
                or policy_max_linear_mps != 0.07 or policy_max_angular_radps != 0.15
                or qualification_scan_hz != 30 or episode_timeout_sim_s != 120.0
                or pulse_duration_s != 0.0 or pulse_linear_mps != 0.0
                or pulse_angular_radps != 0.0 or policy_pilot_window_s != 0.0
                or navigation_pilot_window_s != 0.0 or qualify_motion_envelope
                or scheduled_stop or prearm_only or localization_loss_qualification
                or localization_refresh_probe
                or (algorithm in {"ppo", "sac"} and not amcl_goal_assistance_enabled)
                or (navigation_method == "nav2" and algorithm is not None)):
            raise ValueError("run parameters do not match the frozen held-out entry")
        if manifest_path.resolve() != Path(benchmark_plan["config_paths"]["scenario_manifest"]).resolve():
            raise ValueError("held-out run manifest differs from the frozen plan")
        validate_runtime_nav2_params(nav2_params_file,benchmark_plan)
        if algorithm is not None:
            checkpoint_identity = benchmark_plan["checkpoints"].get(algorithm)
            if (checkpoint_identity is None or checkpoint is None
                    or checkpoint.resolve() != Path(checkpoint_identity["path"]).resolve()
                    or expected_sha256 != checkpoint_identity["sha256"]):
                raise ValueError("held-out policy checkpoint differs from the plan")
    source_identity = capture_runtime_source_identity(Path(__file__).resolve().parents[2])
    if benchmark_plan is not None:
        frozen_identity = benchmark_plan["source_identity"]
        identity_keys = ("git_head", "working_tree_source_sha256", "dirty_patch_sha256",
                         "source_status_sha256", "tracked_patch_sha256")
        if any(source_identity.get(key) != frozen_identity.get(key) for key in identity_keys):
            raise ValueError("runtime source identity changed since held-out plan creation")
    output.mkdir(parents=True, exist_ok=False)
    write_json_atomic(output / "source_identity.json", source_identity)
    experiment_protocol = yaml.safe_load(DEFAULT_EXPERIMENT_PROTOCOL_PATH.read_bytes())
    try:
        goal_coordinate_frame = experiment_protocol["episode"]["goal_frame"]
        runtime_contract_reference = experiment_protocol["benchmark"]["runtime_contract"]
    except (KeyError, TypeError) as exc:
        raise ValueError("experiment protocol lacks its goal frame or runtime contract") from exc
    if goal_coordinate_frame != "world":
        raise ValueError(
            "the frozen scenario manifest and Gazebo ground-truth pose use world coordinates; "
            "a different goal frame requires an explicit tested transform"
        )
    runtime_contract_path = (
        Path(__file__).resolve().parents[2] / runtime_contract_reference
    ).resolve()
    try:
        runtime_contract = yaml.safe_load(runtime_contract_path.read_bytes())
    except OSError as exc:
        raise ValueError("the Stage C runtime contract cannot be read") from exc
    localization_limits = localization_error_limits(experiment_protocol, runtime_contract)
    manifest = yaml.safe_load(manifest_path.read_bytes())
    matches = [row for row in manifest["scenarios"] if row["scenario_id"] == scenario_id]
    required_split = "held_out_test" if benchmark_entry is not None else "validation"
    if len(matches) != 1 or matches[0]["split"] != required_split:
        raise ValueError(f"exactly one {required_split} scenario is required")
    if benchmark_entry is not None:
        from robot_aplus_rl.navigation_benchmark_plan import digest
        if (benchmark_entry.get("world_sha256") != matches[0].get("world_sha256")
                or benchmark_entry.get("scenario_sha256") != digest(matches[0])):
            raise ValueError("held-out scenario contents differ from the frozen plan")
    scenario = matches[0]
    yaw = scenario["start_pose"]["yaw"]
    dx_world = scenario["goal_pose"]["x"] - scenario["start_pose"]["x"]
    dy_world = scenario["goal_pose"]["y"] - scenario["start_pose"]["y"]
    goal_odom = (
        math.cos(yaw) * dx_world + math.sin(yaw) * dy_world,
        -math.sin(yaw) * dx_world + math.cos(yaw) * dy_world,
    )
    share = Path(get_package_share_directory("robot_aplus_simulation"))
    world_rel = Path(scenario["world_file"])
    world_path = (share / world_rel).resolve()
    if not world_path.is_file() or hashlib.sha256(world_path.read_bytes()).hexdigest() != scenario["world_sha256"]:
        raise ValueError("installed validation world differs from the frozen manifest")
    nav2_params_path = Path(nav2_params_file).resolve()
    amcl_transform_tolerance_s = 0.0
    nav2_goal_tolerance_m = None
    if uses_localization:
        if not nav2_params_path.is_file():
            raise FileNotFoundError("Stage C Nav2 parameters are missing")
        nav2_config = yaml.safe_load(nav2_params_path.read_bytes())
        try:
            amcl_transform_tolerance_s = float(
                nav2_config["amcl"]["ros__parameters"]["transform_tolerance"]
            )
            nav2_goal_tolerance_m = float(
                nav2_config["controller_server"]["ros__parameters"]["general_goal_checker"]["xy_goal_tolerance"]
            )
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError("Nav2 AMCL transform_tolerance is missing or invalid") from exc
        validate_amcl_motion_update_thresholds(nav2_config, runtime_contract)
        if not math.isfinite(amcl_transform_tolerance_s) or amcl_transform_tolerance_s < 0.0:
            raise ValueError("Nav2 AMCL transform_tolerance must be finite and non-negative")
        if not 0.24 <= nav2_goal_tolerance_m <= 0.25:
            raise ValueError("Nav2 goal tolerance must be in the validated pilot interval")
    boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(100 + os.getpid() % 100)
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    env["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    env["GZ_PARTITION"] = f"robot_aplus_stage_c_prearm_{os.getpid()}"
    env["ROBOT_APLUS_GZ_TRACE_PATH"] = str(output / "watchdog.jsonl")
    env["ROBOT_APLUS_LIFECYCLE_TRACE_PATH"] = str(output / "watchdog_lifecycle.jsonl")
    for name in (
        "ROS_STATIC_PEERS", "FASTRTPS_DEFAULT_PROFILES_FILE",
        "FASTDDS_DEFAULT_PROFILES_FILE", "FASTDDS_ENVIRONMENT_FILE", "SKIP_DEFAULT_XML",
    ):
        env.pop(name, None)
    command = [
        "ros2", "launch", "robot_aplus_simulation", "simulation.launch.py",
        f"world:={world_rel.with_suffix('').as_posix().removeprefix('worlds/')}",
        "gui:=false", "spawn_robot:=true",
        f"navigation_qualification:={str(not benchmark_navigation).lower()}",
        f"benchmark_navigation:={str(benchmark_navigation).lower()}",
        f"qualification_scan_hz:={qualification_scan_hz}",
        "isolated_scan_bridge:=true", "isolated_command_bridge:=true",
        f"start_x:={scenario['start_pose']['x']}",
        f"start_y:={scenario['start_pose']['y']}",
        f"start_yaw:={scenario['start_pose']['yaw']}",
    ]
    launch_log = None
    launch = None
    server_identity = None
    nav2_launch_log = None
    nav2_launch = None
    nav2_exit_status_path = output / "nav2_container_exit.json"
    supervisor = None
    supervisor_log = None
    external_abort = None
    external_abort_log = None
    external_abort_started_wall = None
    external_abort_identity = None
    external_abort_process_expected = None
    external_abort_heartbeat = None
    external_abort_trigger = None
    external_abort_ready = None
    external_abort_sequence = 0
    external_abort_last_heartbeat_ns = None
    contact_topics: tuple[str, ...] = ()
    contact_endpoint_rows: list[dict] = []
    gazebo_scan_rows: list[tuple] = []
    gazebo_lidar_endpoint_rows: list[dict] = []
    episode_samples: list[tuple] = []
    episode_update = None
    episode_outcome = None
    episode_start_sim_s = None
    worker = None
    worker_log = None
    worker_identity = None
    worker_identity_path = None
    worker_trace_path = None
    worker_process_expected = None
    arm_client_process = None
    arm_client_log = None
    arm_client_trace_path = None
    arm_client_trigger_path = None
    arm_client_process_expected = None
    worker_preload_started_wall = None
    worker_ready_wall = None
    world_launch_started_wall = None
    policy_prearm_inference = None
    supervisor_arm_succeeded = False
    gazebo_arm_succeeded = False
    scheduled_stop_ns = None
    terminal_command_drain = None
    policy_command_deadline_ns = None
    navigation_pilot_deadline_ns = None
    navigation_stop_client = None
    terminal_confirmation_client = None
    policy_deadline_started_ns = None
    policy_deadline_ack_ns = None
    supervisor_arm_ack_ns = None
    pulse_started_wall = None
    stop_trigger_wall = None
    failure_wall = None
    failure_event_id = None
    observer = None
    executor = None
    executor_thread = None
    result = {"result": "FAIL", "scenario_id": scenario_id, "boot_id": boot_id,
              "source_identity": source_identity,
              "controlled_policy_pilot_window_wall_s": policy_pilot_window_s}
    handoff_timings = []
    receipt_writer = EvidenceReceiptWriter()

    def handoff(name, operation, *arguments, **keywords):
        return measure_handoff(handoff_timings, name, operation, *arguments, **keywords)

    def refresh_external_abort_heartbeat() -> None:
        nonlocal external_abort_sequence, external_abort_last_heartbeat_ns
        if (navigation_episode or exercise_external_abort_guard) and external_abort_heartbeat is not None:
            if external_abort_trigger is not None and external_abort_trigger.exists():
                return
            abort_deadline_ns = policy_command_deadline_ns or navigation_pilot_deadline_ns
            if abort_deadline_ns is not None and time.monotonic_ns() >= abort_deadline_ns:
                write_json_atomic(external_abort_trigger, {
                    "event_id": (f"stagec-navigation-pilot_window_elapsed-{os.getpid()}"
                                 if is_navigation_pilot else f"stagec-bounded-stop-{os.getpid()}"),
                    "reason": ("navigation_pilot_wall_deadline" if is_navigation_pilot
                               else "policy_command_deadline"),
                    "clock": "CLOCK_MONOTONIC",
                    "monotonic_ns": time.monotonic_ns(),
                    "boot_id": boot_id,
                    "pid": os.getpid(),
                })
                return
            external_abort_sequence += 1
            external_abort_last_heartbeat_ns = handoff("heartbeat_refresh", refresh_heartbeat,
                external_abort_heartbeat, {
                    "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
                    "sequence": external_abort_sequence, "main_pid": os.getpid(),
                },
                external_abort_last_heartbeat_ns, lease_ns=ABORT_HEARTBEAT_LEASE_NS,
            )
            if (external_abort is not None and external_abort.poll() is not None
                    and (external_abort_trigger is None or not external_abort_trigger.exists())):
                raise RuntimeError(
                    f"independent abort monitor exited before an explicit stop trigger: {external_abort.returncode}"
                )
            if (external_abort is not None and external_abort_process_expected is not None
                    and not is_current_process(external_abort.pid, external_abort_process_expected)
                    and (external_abort_trigger is None or not external_abort_trigger.exists())):
                raise RuntimeError("independent abort monitor process identity changed")

    try:
        for name in ("ROS_DOMAIN_ID", "ROS_AUTOMATIC_DISCOVERY_RANGE", "RMW_IMPLEMENTATION",
                     "GZ_PARTITION"):
            os.environ[name] = env[name]
        os.environ.pop("ROS_STATIC_PEERS", None)
        rclpy.init()
        observer = ReadinessObserver(
            boot_id, publish_candidates=not policy_mode, nav2_mode=nav2_mode,
            nav2_goal_map=(float(scenario["goal_pose"]["x"]),
                           float(scenario["goal_pose"]["y"])) if nav2_mode else None,
            amcl_transform_tolerance_s=amcl_transform_tolerance_s,
            track_localization=uses_localization,
            max_command_linear_mps=policy_max_linear_mps,
            max_command_angular_radps=policy_max_angular_radps,
            localized_policy_goal_map=(float(scenario["goal_pose"]["x"]),
                                       float(scenario["goal_pose"]["y"]))
                if amcl_goal_assistance_enabled else None,
        )
        executor = SingleThreadedExecutor()
        executor.add_node(observer)
        executor_thread = threading.Thread(
            target=executor.spin, name="stage-c-readiness-executor", daemon=True
        )
        executor_thread.start()
        if policy_mode:
            # Load the checkpoint before Gazebo starts. The measured PPO load
            # consumed 6.66 CPU seconds and overlapped a 367 ms sensor/clock gap
            # when loading was performed against a running world. The worker
            # can only publish private zero candidates until the supervisor arms.
            worker_identity_path = output / "worker_identity.json"
            worker_trace_path = output / "worker.jsonl"
            if worker_identity_path.exists() or worker_trace_path.exists():
                raise FileExistsError("refusing to overwrite policy worker identity or trace")
            worker_env = env.copy()
            worker_env["ROBOT_APLUS_WORKER_IDENTITY"] = str(worker_identity_path)
            worker_env["ROBOT_APLUS_TRACE_PATH"] = str(worker_trace_path)
            worker_log = (output / "worker.log").open("w", encoding="utf-8")
            worker_preload_started_wall = time.monotonic()
            worker = subprocess.Popen(
                [sys.executable, "-m", "robot_aplus_rl.ros_policy_worker",
                 "--algorithm", algorithm, "--checkpoint", str(checkpoint),
                 "--expected-sha256", expected_sha256,
                 "--ros-args", "-p",
                 f"qualification_max_linear_mps:={policy_max_linear_mps}",
                 "-p", f"qualification_max_angular_radps:={policy_max_angular_radps}",
                 "-p", f"benchmark_navigation_enabled:={str(benchmark_navigation).lower()}",
                 "-p", "laser_inf_is_no_return:=true",
                 "-p", f"amcl_goal_assistance_enabled:={str(amcl_goal_assistance_enabled).lower()}",
                 "-p", f"amcl_transform_tolerance_s:={amcl_transform_tolerance_s if uses_localization else 1.0}"],
                stdout=worker_log, stderr=subprocess.STDOUT, env=worker_env,
                start_new_session=True,
            )
            worker_process_expected = process_identity(worker.pid)
            preload_deadline = time.monotonic() + 40.0
            while time.monotonic() < preload_deadline and not worker_identity_path.exists():
                if worker.poll() is not None:
                    raise RuntimeError(f"policy worker exited during pre-load ({worker.returncode})")
                time.sleep(0.02)
            if not worker_identity_path.exists():
                raise TimeoutError("policy worker checkpoint load did not complete before simulation start")
            worker_identity = json.loads(worker_identity_path.read_text(encoding="utf-8"))
            worker_ready_wall = time.monotonic()
            if (
                worker_identity.get("pid") != worker.pid
                or worker_identity.get("boot") != boot_id
                or not worker_identity.get("gid")
                or not is_current_process(worker.pid, worker_process_expected)
            ):
                raise RuntimeError("preloaded worker process identity did not verify")
            prelaunch_candidates = tuple(observer.candidate_rows)
            if any(v != 0.0 or w != 0.0 for _, _, v, w, _ in prelaunch_candidates):
                raise RuntimeError("preloaded worker emitted a nonzero candidate before simulation")
        launch_log = (output / "launch.log").open("w", encoding="utf-8")
        world_launch_started_wall = time.monotonic()
        launch = subprocess.Popen(command, stdout=launch_log, stderr=subprocess.STDOUT,
                                  env=env, start_new_session=True)
        gz = GazeboNode()

        def record_gazebo_scan(message: GazeboLaserScan) -> None:
            received_wall = time.monotonic()
            stamp = message.header.stamp
            simulation_time_s = stamp.sec + stamp.nsec / 1e9
            gazebo_scan_rows.append((
                received_wall, simulation_time_s, message.frame, len(message.ranges),
            ))

        if not gz.subscribe(GazeboLaserScan, "/lidar", record_gazebo_scan):
            raise RuntimeError("could not subscribe to the Gazebo-native /lidar source")
        if benchmark_navigation:
            contact_topics = _contact_topics(world_path)
            for topic in contact_topics:
                gz.subscribe(GazeboContacts, topic,
                             lambda message, contact_topic=topic:
                             observer._on_contact(contact_topic, message))
            if not set(contact_topics).issubset(set(gz.subscribed_topics())):
                raise RuntimeError("Gazebo contact subscription creation was incomplete")
        start_deadline = time.monotonic() + 35.0
        last_goal = 0.0
        while time.monotonic() < start_deadline:
            if launch.poll() is not None:
                raise RuntimeError(f"simulation exited before readiness ({launch.returncode})")
            _wait_for_executor(executor_thread)
            now = time.monotonic()
            if now - last_goal >= 0.10:
                observer.publish_goal(*goal_odom)
                last_goal = now
            if (observer.clock_count >= 2 and observer.scan_count >= 2 and
                    observer.odom_count >= 2 and observer.tf_count >= 2 and
                    observer.watchdog is not None):
                failures = observer.freshness_failures()
                observer.record_readiness("startup_wait", now, failures)
                if not failures:
                    break
        else:
            raise TimeoutError("clock/sensor/TF/watchdog readiness did not appear")
        clock_world_publishers = len(gz.topic_info("/world/aplus/clock")[0])
        clock_ros_publishers = len(gz.topic_info("/clock")[0])
        if clock_world_publishers != 1 or clock_ros_publishers != 1:
            raise RuntimeError("expected exactly one authoritative Gazebo and ROS clock publisher")
        startup_watchdog_status = observer.watchdog
        startup_watchdog_process = process_identity(startup_watchdog_status.process_id)
        stable_window_s = 2.0
        stable_deadline = time.monotonic() + 35.0
        stable_until = time.monotonic() + stable_window_s
        while time.monotonic() < stable_deadline:
            if launch.poll() is not None:
                raise RuntimeError("simulation exited during readiness stability window")
            _wait_for_executor(executor_thread)
            now = time.monotonic()
            if now - last_goal >= 0.10:
                observer.publish_goal(*goal_odom)
                last_goal = now
            failures = observer.freshness_failures()
            observer.record_readiness("stability_window", now, failures)
            if can_wait_for_disarmed_startup_refresh(
                failures, status=observer.watchdog,
                expected_boot_id=boot_id, expected_epoch=startup_watchdog_status.epoch,
                expected_process_id=startup_watchdog_status.process_id,
                epoch_started_wall_s=observer.epoch_started_wall,
                now_wall_s=now, is_supervisor_created=supervisor is not None,
                final_publisher_count=observer.count_publishers("/cmd_vel"),
                clock_publisher_count=observer.count_publishers("/clock"),
                clock_rewinds=observer.clock_rewinds,
                invalid_scan_count=observer.scan_invalid,
                is_watchdog_process_current=is_current_process(
                    startup_watchdog_status.process_id, startup_watchdog_process),
            ):
                # No final publisher or arm exists. Every gap is recorded and the
                # full strict freshness window must restart before creating one.
                stable_until = now + stable_window_s
                observer.record_readiness("stability_window_restarted", now, failures)
                continue
            if failures:
                raise RuntimeError("readiness failed closed: " + ",".join(failures))
            if now >= stable_until:
                break
        else:
            raise TimeoutError(
                "clock/sensor/TF/watchdog did not sustain an uninterrupted fresh "
                "stability window"
            )
        plugin_directory = Path(get_package_prefix("robot_aplus_simulation")) / "lib"
        loaded = capture_loaded_watchdog(
            output, output / "watchdog_lifecycle.jsonl",
            hashlib.sha256((plugin_directory / "libcommand_watchdog.so").read_bytes()).hexdigest(),
        )
        server_identity = loaded["process_identity"]
        if (server_identity["pid"] != observer.watchdog.process_id
                or server_identity["pgid"] != launch.pid or server_identity["sid"] != launch.pid):
            raise RuntimeError("Gazebo server identity is outside this qualification launch")
        shutdown_maps = [line for line in Path(
            f"/proc/{server_identity['pid']}/maps").read_text().splitlines()
            if line.split(maxsplit=5)[-1].endswith("libfixture_shutdown.so")]
        shutdown_paths = {line.split(maxsplit=5)[-1] for line in shutdown_maps}
        expected_shutdown_hash = hashlib.sha256(
            (plugin_directory / "libfixture_shutdown.so").read_bytes()).hexdigest()
        if (len(shutdown_paths) != 1 or hashlib.sha256(
                Path(next(iter(shutdown_paths))).read_bytes()).hexdigest() != expected_shutdown_hash
                or len(gz.service_info(FIXTURE_SHUTDOWN)) != 1):
            raise RuntimeError("unique owned cooperative shutdown service/library not verified")
        probe_watchdog_readiness(
            Path(get_package_prefix("robot_aplus_simulation")) /
            "lib/robot_aplus_simulation/watchdog_readiness_probe",
            output / "cooperative_shutdown.readiness.json", env=env, service=FIXTURE_SHUTDOWN,
        )
        (output / "cooperative_shutdown_identity.json").write_text(json.dumps({
            "clock": "CLOCK_MONOTONIC", "boot_id": boot_id, "server": server_identity,
            "service": FIXTURE_SHUTDOWN, "mapped_library_paths": sorted(shutdown_paths),
            "library_sha256": expected_shutdown_hash, "maps": shutdown_maps,
            "prearm_probe": "read-only false request; no shutdown or arm",
        }, indent=2))
        # DiffDrive odometry starts at its local origin; Gazebo ground truth retains the world pose.
        if observer.odom_pose is None or math.hypot(*observer.odom_pose[:2]) > 0.01 or abs(observer.odom_pose[2]) > 0.02:
            raise RuntimeError(f"unexpected initial odometry frame: {observer.odom_pose}")
        if benchmark_navigation:
            lidar_publishers, lidar_subscribers = gz.topic_info("/lidar")
            gazebo_lidar_endpoint_rows.append({
                "topic": "/lidar",
                "publisher_count": len(lidar_publishers),
                "subscriber_count": len(lidar_subscribers),
                "local_subscription": "/lidar" in gz.subscribed_topics(),
                "publishers": [{"control": item.ctrl, "type": item.msg_type_name}
                               for item in lidar_publishers],
                "subscribers": [{"control": item.ctrl, "type": item.msg_type_name}
                                for item in lidar_subscribers],
            })
            for topic in contact_topics:
                publishers, subscribers = gz.topic_info(topic)
                if len(publishers) != 1 or len(subscribers) < 1:
                    raise RuntimeError(
                        f"contact sensor endpoint is not uniquely available: {topic}; "
                        f"publishers={publishers}, subscribers={subscribers}"
                    )
                contact_endpoint_rows.append({
                    "topic": topic, "publisher_count": len(publishers),
                    "subscriber_count": len(subscribers),
                    "local_subscription": topic in gz.subscribed_topics(),
                })
            (output / "contact_endpoint_verification.json").write_text(
                json.dumps({"topics": contact_topics, "endpoints": contact_endpoint_rows,
                            "callbacks_observed_during_zero_motion": dict(observer.contact_message_counts),
                            "contact_pair_rows": len(observer.contact_rows)}, indent=2),
                encoding="utf-8")
            if any(row[-1] for row in observer.contact_rows):
                raise RuntimeError("unexpected robot contact was present before arming")
        nav2_runtime = None
        nav2_result_path = output / "nav2_runtime.json"
        if uses_localization:
            # Candidate worlds may share an unchanged occupancy map. Use the
            # pinned manifest path, never guess its basename from the SDF.
            nav2_map_path = (share / scenario["map_yaml"]).resolve()
            if (not nav2_map_path.is_relative_to(share.resolve())
                    or not nav2_map_path.is_file()
                    or hashlib.sha256(nav2_map_path.read_bytes()).hexdigest()
                    != scenario["map_yaml_sha256"]):
                raise ValueError("localization map path or SHA-256 differs from the scenario")
            if not nav2_params_path.is_file() or not nav2_map_path.is_file():
                raise FileNotFoundError("Stage C Nav2 parameters or scenario map are missing")
            nav2_launch_log = (output / "nav2_launch.log").open("w", encoding="utf-8")
            nav2_launch = subprocess.Popen(
                [
                    "ros2", "launch", "robot_aplus_simulation", "navigation_stack.launch.py",
                    f"map:={nav2_map_path}", "use_sim_time:=true",
                    f"params_file:={nav2_params_path}", "autostart:=true",
                    f"use_composition:={nav2_composed}",
                    f"retain_behavior_plugins:={retain_nav2_behavior_plugins}",
                    f"container_exit_status:={nav2_exit_status_path}",
                    f"localization_only:={amcl_goal_assistance_enabled}",
                ],
                stdout=nav2_launch_log, stderr=subprocess.STDOUT,
                env=env, start_new_session=True,
            )
            nav2_localization_nodes = ("/map_server", "/amcl")
            nav2_navigation_nodes = (
                "/controller_server", "/planner_server", "/behavior_server",
                "/bt_navigator", "/velocity_smoother", "/collision_monitor",
            ) if nav2_mode else ()
            nav2_lifecycle_trace = output / "nav2_lifecycle_queries.jsonl"
            nav2_active_states = _wait_for_lifecycle_nodes(
                observer, executor_thread, nav2_launch,
                nav2_localization_nodes, timeout_s=30.0,
                trace_path=nav2_lifecycle_trace,
            )
            if any(value != "active" for value in nav2_active_states.values()):
                raise TimeoutError(
                    "Nav2 localization lifecycle did not become active: "
                    + json.dumps(nav2_active_states, sort_keys=True)
                )
            initial_pose_subscriber_deadline = time.monotonic() + 10.0
            while time.monotonic() < initial_pose_subscriber_deadline:
                _wait_for_executor(executor_thread)
                initial_pose_subscribers = observer.get_subscriptions_info_by_topic("/initialpose")
                if any(item.node_name == "amcl"
                       and item.topic_type == "geometry_msgs/msg/PoseWithCovarianceStamped"
                       for item in initial_pose_subscribers):
                    break
                time.sleep(0.05)
            else:
                raise TimeoutError("AMCL did not establish its initial-pose subscription")
            initial_pose_sent_wall = time.monotonic()
            observer.publish_initial_pose(
                float(scenario["start_pose"]["x"]),
                float(scenario["start_pose"]["y"]),
                float(scenario["start_pose"]["yaw"]),
            )
            localization_deadline = time.monotonic() + 10.0
            while time.monotonic() < localization_deadline:
                _wait_for_executor(executor_thread)
                if (observer.map_odom_received_wall is not None
                        and observer.map_odom_received_wall >= initial_pose_sent_wall
                        and time.monotonic() - observer.map_odom_received_wall <= MAX_AGE_S):
                    break
                time.sleep(0.05)
            else:
                raise TimeoutError("AMCL did not publish the current map-to-odom transform")
            map_odom_transform = observer.map_odom_transform
            if map_odom_transform is None:
                raise RuntimeError("AMCL map-to-odom transform values were not captured")
            map_odom_position_error = math.hypot(
                map_odom_transform[0] - float(scenario["start_pose"]["x"]),
                map_odom_transform[1] - float(scenario["start_pose"]["y"]),
            )
            map_odom_yaw_error = abs(math.atan2(
                math.sin(map_odom_transform[2] - float(scenario["start_pose"]["yaw"])),
                math.cos(map_odom_transform[2] - float(scenario["start_pose"]["yaw"])),
            ))
            if not localization_limits.accepts(
                map_odom_position_error, map_odom_yaw_error
            ):
                raise RuntimeError(
                    "Nav2 AMCL initial localization disagrees with the known simulation pose: "
                    f"position_error={map_odom_position_error:.3f} m, "
                    f"yaw_error={map_odom_yaw_error:.3f} rad, "
                    f"limits={localization_limits.maximum_position_error_m:.3f} m/"
                    f"{localization_limits.maximum_yaw_error_rad:.3f} rad"
                )
            observer.require_map_odom_tf = True
            nav2_navigation_states = _wait_for_lifecycle_nodes(
                observer, executor_thread, nav2_launch,
                nav2_navigation_nodes, timeout_s=45.0,
                trace_path=nav2_lifecycle_trace,
            )
            nav2_active_states.update(nav2_navigation_states)
            if any(value != "active" for value in nav2_navigation_states.values()):
                raise TimeoutError(
                    "Nav2 navigation lifecycle did not become active after localization: "
                    + json.dumps(nav2_active_states, sort_keys=True)
                )
            nav2_candidate_publishers = _endpoint_rows(observer, "/cmd_vel_nav_candidate")
            nav2_goal_subscribers = observer.get_subscriptions_info_by_topic("/goal_pose")
            if nav2_mode and (len(nav2_candidate_publishers) != 1
                    or nav2_candidate_publishers[0]["node"] != "collision_monitor"
                    or nav2_candidate_publishers[0]["type"] != "geometry_msgs/msg/TwistStamped"):
                raise RuntimeError(
                    "Nav2 output is not uniquely owned by the stamped collision-monitor route: "
                    + json.dumps(nav2_candidate_publishers, sort_keys=True)
                )
            if nav2_mode and not any(item.node_name == "bt_navigator"
                       and item.topic_type == "geometry_msgs/msg/PoseStamped"
                       for item in nav2_goal_subscribers):
                raise RuntimeError("Nav2 BT Navigator goal topic is not discovered")
            if amcl_goal_assistance_enabled and nav2_candidate_publishers:
                raise RuntimeError("localization-only launch unexpectedly created a navigation command source")
            nav2_runtime = {
                "localization_only": amcl_goal_assistance_enabled,
                "use_composition": nav2_composed,
                "retain_behavior_plugins": retain_nav2_behavior_plugins,
                "process": process_identity_snapshot(nav2_launch.pid),
                "lifecycle_states": nav2_active_states,
                "map_yaml": str(nav2_map_path),
                "map_yaml_sha256": hashlib.sha256(nav2_map_path.read_bytes()).hexdigest(),
                "map_image_sha256": hashlib.sha256(
                    nav2_map_path.with_name(yaml.safe_load(nav2_map_path.read_text())["image"]).read_bytes()
                ).hexdigest(),
                "params_file": str(nav2_params_path),
                "params_sha256": hashlib.sha256(nav2_params_path.read_bytes()).hexdigest(),
                "amcl_transform_tolerance_s": amcl_transform_tolerance_s,
                "initial_pose_world": scenario["start_pose"],
                "initial_pose_covariance_diagonal": [0.01, 0.01, 0.01],
                "map_to_odom_observed_after_initial_pose": (
                    observer.map_odom_received_wall is not None
                    and observer.map_odom_received_wall >= initial_pose_sent_wall
                ),
                "map_to_odom_receipt_wall": observer.map_odom_received_wall,
                "map_to_odom_transform": map_odom_transform,
                "map_to_odom_position_error_m": map_odom_position_error,
                "map_to_odom_yaw_error_rad": map_odom_yaw_error,
                "maximum_map_odom_position_error_m": (
                    localization_limits.maximum_position_error_m
                ),
                "maximum_map_odom_yaw_error_rad": (
                    localization_limits.maximum_yaw_error_rad
                ),
                "candidate_publishers": nav2_candidate_publishers,
                "goal_subscribers": [{
                    "node": item.node_name, "type": item.topic_type,
                    "gid": bytes(item.endpoint_gid).hex(),
                } for item in nav2_goal_subscribers],
                "final_output_topic": ("/cmd_vel_nav_candidate" if nav2_mode else "/cmd_vel_policy"),
                "supervisor_final_topic": "/cmd_vel",
            }
            nav2_result_path.write_text(json.dumps(nav2_runtime, indent=2), encoding="utf-8")
            if any(row[6] == "rejected" for row in observer.nav2_command_rows):
                raise RuntimeError("Nav2 emitted a command rejected by freshness or motion-envelope validation")
        final_before_supervisor = _endpoint_rows(observer, "/cmd_vel")
        candidate_before_supervisor = _endpoint_rows(observer, "/cmd_vel_policy")
        if final_before_supervisor:
            raise RuntimeError(f"stale final publisher before supervisor start: {final_before_supervisor}")
        if policy_mode:
            if (
                len(candidate_before_supervisor) != 1
                or candidate_before_supervisor[0]["node"] != "policy_worker"
                or candidate_before_supervisor[0]["type"] != "geometry_msgs/msg/TwistStamped"
                or worker_identity is None
                or candidate_before_supervisor[0]["gid"] != worker_identity.get("gid")
                or worker is None or worker.poll() is not None
                or worker_process_expected is None
                or not is_current_process(worker.pid, worker_process_expected)
            ):
                raise RuntimeError(
                    f"preloaded worker candidate endpoint identity mismatch: {candidate_before_supervisor}"
                )
        elif (len(candidate_before_supervisor) != 1
              or candidate_before_supervisor[0]["gid"] != publisher_gid(observer.candidates)
              or candidate_before_supervisor[0]["node"] != "stage_c_navigation_prearm_observer"):
            raise RuntimeError(
                f"candidate endpoint is not the owned zero probe: {candidate_before_supervisor}"
            )
        if len(observer.get_publishers_info_by_topic("/clock")) != 1:
            raise RuntimeError("ROS clock must have exactly one authoritative publisher")
        owner_file = output / "supervisor_identity.json"
        trace_path = output / "supervisor.jsonl"
        if owner_file.exists() or trace_path.exists():
            raise FileExistsError("refusing to overwrite supervisor identity or trace")
        supervisor_env = env.copy()
        supervisor_env.pop("ROBOT_APLUS_ENABLE_SCHEDULED_STOP", None)
        if scheduled_stop or bounded_policy_stop or navigation_episode:
            supervisor_env["ROBOT_APLUS_ENABLE_SCHEDULED_STOP"] = "1"
        supervisor_env.pop("ROBOT_APLUS_REQUIRE_SIMULATION_STOP", None)
        if navigation_episode and not is_navigation_pilot:
            supervisor_env["ROBOT_APLUS_REQUIRE_SIMULATION_STOP"] = "1"
        supervisor_env["ROBOT_APLUS_OWNER_IDENTITY"] = str(owner_file)
        supervisor_env["ROBOT_APLUS_TRACE_PATH"] = str(trace_path)
        dds_profile = Path(get_package_share_directory("robot_aplus_simulation")) / "config" / SUPERVISOR_DDS_PROFILE
        identity_path = output / "supervisor_transport.json"
        supervisor_log = (output / "supervisor.log").open("w", encoding="utf-8")
        supervisor = subprocess.Popen(
            (*supervisor_command(
                dds_profile,
                safety_goal_topic=("/policy_safety/goal_pose" if nav2_mode else None),
                safety_goal_tolerance_m=(nav2_goal_tolerance_m if nav2_mode else None),
                laser_inf_is_no_return=True,
            ), "-p", f"amcl_goal_assistance_enabled:={str(amcl_goal_assistance_enabled).lower()}",
               "-p", f"amcl_transform_tolerance_s:={amcl_transform_tolerance_s if uses_localization else 1.0}"),
            stdout=supervisor_log,
            stderr=subprocess.STDOUT, env=supervisor_env, start_new_session=True,
        )
        # The supervisor is intentionally started only after the generated world is healthy.
        expected_process = process_identity(supervisor.pid)
        owner_stable_since = None

        def candidate_owner_is_valid(rows: list[dict]) -> bool:
            if policy_mode:
                return (
                    worker is not None and worker.poll() is None
                    and worker_identity is not None and worker_process_expected is not None
                    and is_current_process(worker.pid, worker_process_expected)
                    and len(rows) == 1 and rows[0]["node"] == "policy_worker"
                    and rows[0]["type"] == "geometry_msgs/msg/TwistStamped"
                    and rows[0]["gid"] == worker_identity["gid"]
                )
            return (
                observer.candidates is not None and len(rows) == 1
                and rows[0]["gid"] == publisher_gid(observer.candidates)
                and rows[0]["node"] == "stage_c_navigation_prearm_observer"
            )
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            if supervisor.poll() is not None:
                raise RuntimeError(f"supervisor exited during startup ({supervisor.returncode})")
            _wait_for_executor(executor_thread)
            now = time.monotonic()
            if now - last_goal >= 0.10:
                observer.publish_goal(*goal_odom)
                last_goal = now
            observer.publish_zero_candidate()
            owner = _endpoint_rows(observer, "/cmd_vel")
            candidate = _endpoint_rows(observer, "/cmd_vel_policy")
            identity = None
            if owner_file.exists():
                try:
                    identity = json.loads(owner_file.read_text(encoding="utf-8"))
                except (OSError, json.JSONDecodeError):
                    identity = None
            owner_valid = (
                identity is not None and is_current_process(supervisor.pid, expected_process)
                and is_authorized_endpoint(owner, identity["gid"])
                and len(owner) == 1 and owner[0]["node"] == "command_safety_supervisor"
                and candidate_owner_is_valid(candidate)
            )
            if owner_valid:
                owner_stable_since = now if owner_stable_since is None else owner_stable_since
                if now - owner_stable_since >= 0.10 and observer.watchdog.state == "zero_only":
                    break
            else:
                owner_stable_since = None
        else:
            raise TimeoutError("unique command owner and fresh zero-only watchdog state not established")
        verify_loopback_transport(
            supervisor.pid, dds_profile, identity_path,
        )
        bridge_readers = observer.get_subscriptions_info_by_topic("/cmd_vel")
        bridge = [item for item in bridge_readers if item.node_name == COMMAND_BRIDGE_NAME
                  and item.topic_type == "geometry_msgs/msg/Twist"]
        if len(bridge) != 1:
            raise RuntimeError(f"expected one final bridge subscriber: {bridge}")
        command_endpoints = [_gazebo_endpoint_snapshot(gz, topic) for topic in (TOPIC, GUARDED)]
        (output / "gazebo_command_endpoints.json").write_text(
            json.dumps({"clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
                        "partition": env["GZ_PARTITION"], "topics": command_endpoints}, indent=2),
            encoding="utf-8",
        )
        for endpoint in command_endpoints:
            publishers = endpoint["publishers"]
            if len(publishers) != 1 or publishers[0]["type"] != "gz.msgs.Twist":
                raise RuntimeError(f"Gazebo command endpoint ownership is not unique: {endpoint}")
        abort_probe_start = time.monotonic()
        if not (navigation_episode or exercise_external_abort_guard):
            probe_watchdog_readiness(
                Path(get_package_prefix("robot_aplus_simulation")) /
                "lib/robot_aplus_simulation/watchdog_readiness_probe",
                output / "downstream_abort_probe.json", env=env,
                keepalive=lambda: _wait_for_executor(executor_thread),
            )
        localization_refresh_trace_path = output / "localization_refresh_events.jsonl"
        localization_refresh_sequence = 0
        localization_refresh_attempts = 0
        last_localization_refresh_sim_s = None
        last_localization_refresh_acknowledged = False
        last_localization_pose_source_sim_s = None
        readiness_client = None
        if amcl_goal_assistance_enabled:
            # AMCL can suppress pose publication while stationary. Endpoint matching
            # is necessary but does not prove a fresh localization measurement.
            startup_clients = {
                "supervisor": observer.create_client(Trigger, "/policy_safety/arm_readiness"),
            }
            readiness_client = startup_clients["supervisor"]
            if policy_mode:
                startup_clients["worker"] = observer.create_client(Trigger, "/policy_worker/input_readiness")
            subscription_deadline = time.monotonic() + 5.0
            subscription_records = []
            startup_futures = {role: None for role in startup_clients}
            matched_since = {role: None for role in startup_clients}
            while time.monotonic() < subscription_deadline:
                _wait_for_executor(executor_thread)
                observer.publish_goal(*goal_odom)
                observer.publish_zero_candidate()
                for role, client in startup_clients.items():
                    future = startup_futures[role]
                    if future is not None and future.done():
                        status = json.loads(future.result().message)
                        subscription_records.append({"consumer": role,
                            "received_wall": time.monotonic(), **status})
                        inputs_matched = status.get("localization_subscriptions", {}).get("has_matched_subscriptions") is True
                        matched_since[role] = (
                            matched_since[role] or time.monotonic() if inputs_matched else None
                        )
                        startup_futures[role] = None
                    if startup_futures[role] is None and client.service_is_ready():
                        startup_futures[role] = client.call_async(Trigger.Request())
                if all(value is not None and time.monotonic() - value >= .100
                       for value in matched_since.values()):
                    break
                time.sleep(.005)
            else:
                raise RuntimeError("localization subscriptions did not match before AMCL refresh")
            (output / "localization_subscription_startup.json").write_text(
                json.dumps(subscription_records, indent=2), encoding="utf-8")
            localizer_update_client = observer.create_client(Empty, "/request_nomotion_update")
            if not localizer_update_client.wait_for_service(timeout_sec=2.0):
                raise RuntimeError("AMCL no-motion update service unavailable before arm")
            localization_refresh_trace_path.open("x", encoding="utf-8").close()
            localization_refresh_sequence = 1
            localization_refresh_attempts = 1
            initial_refresh = _request_fresh_amcl_measurement(
                observer, executor_thread, localizer_update_client, readiness_client,
                trace_path=localization_refresh_trace_path,
                boot_id=boot_id, request_id=localization_refresh_sequence,
                keepalive=refresh_external_abort_heartbeat,
                is_disarmed=lambda: (
                    not supervisor_arm_succeeded and not gazebo_arm_succeeded
                ),
            )
            last_localization_refresh_sim_s = initial_refresh["request_sim_s"]
            last_localization_refresh_acknowledged = initial_refresh["service_acknowledged"]
            last_localization_pose_source_sim_s = (
                initial_refresh["measurement"]["source_sim_s"]
                if initial_refresh["success"] else None
            )
            result["localization_refresh_attempts"] = localization_refresh_attempts
            handoff("localization_measurement_request_enqueue", receipt_writer.submit,
                    output / "localization_measurement_request.json", {
                "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
                "service": "/request_nomotion_update", "request_count": 1,
                "request_id": localization_refresh_sequence,
                "request_sim_time_s": initial_refresh["request_sim_s"],
                "request_success": initial_refresh["success"],
                "fresh_measurement": initial_refresh["measurement"],
                "last_supervisor_readiness": initial_refresh.get("last_supervisor_readiness"),
                "source_age_sim_s": initial_refresh.get("source_age_sim_s"),
                "supervisor_armed": False, "downstream_armed": False,
                "service_ack_is_not_localization_authorization": True,
            })
        # Any AMCL service ACK is only a trigger result. A timed-out attempt
        # remains disarmed; bounded retries require a recoverable supervisor
        # diagnostic plus fresh sensors, current epoch and zero watchdog targets.
        if policy_mode:
            worker_stable_since = None
            worker_inference_deadline = None
            worker_deadline = time.monotonic() + 40.0
            while time.monotonic() < worker_deadline:
                if worker.poll() is not None:
                    raise RuntimeError(f"policy worker exited during discovery ({worker.returncode})")
                _wait_for_executor(executor_thread)
                now = time.monotonic()
                if now - last_goal >= 0.10:
                    observer.publish_goal(*goal_odom)
                    last_goal = now
                failures = observer.freshness_failures()
                if failures:
                    hard_faults = [failure for failure in failures if failure not in {
                        "clock_stale", "scan_stale", "odom_stale", "tf_stale",
                        "watchdog_stale", "scan_invalid_or_unsynchronized",
                        "odometry_invalid_or_unsynchronized",
                        "tf_invalid_or_unsynchronized", "watchdog_not_fresh_or_safe",
                        "watchdog_source_stale", "watchdog_sim_time_out_of_sync",
                    }]
                    observer.record_readiness("worker_discovery", now, failures)
                    if hard_faults:
                        raise RuntimeError(
                            "policy discovery encountered a nonrecoverable readiness fault: "
                            + ",".join(hard_faults)
                        )
                    worker_stable_since = None
                    worker_inference_deadline = None
                    continue
                endpoints = _endpoint_rows(observer, "/cmd_vel_policy")
                worker_discovery_identity = None
                if worker_identity_path.exists():
                    try:
                        worker_discovery_identity = json.loads(worker_identity_path.read_text(encoding="utf-8"))
                    except (OSError, json.JSONDecodeError):
                        worker_discovery_identity = None
                valid = (
                    worker_discovery_identity is not None and worker_discovery_identity.get("pid") == worker.pid
                    and worker_discovery_identity.get("boot") == boot_id
                    and is_current_process(worker.pid, worker_process_expected)
                    and len(endpoints) == 1 and endpoints[0]["node"] == "policy_worker"
                    and endpoints[0]["type"] == "geometry_msgs/msg/TwistStamped"
                    and endpoints[0]["gid"] == worker_discovery_identity.get("gid")
                    and sum(
                        1 for row in observer.candidate_rows
                        if world_launch_started_wall is not None
                        and row[0] >= world_launch_started_wall
                    ) >= 3
                    and observer.candidate_rows
                    and now - observer.candidate_rows[-1][0] <= MAX_AGE_S
                )
                if valid:
                    worker_stable_since = now if worker_stable_since is None else worker_stable_since
                    if now - worker_stable_since >= 0.10:
                        worker_identity = worker_discovery_identity
                        if worker_inference_deadline is None:
                            # The first clock-eligible adapter tick only establishes dt
                            # and correctly returns ARMING/zero. Allow subsequent real
                            # inference ticks before deciding that the checkpoint is idle.
                            worker_inference_deadline = now + 5.0
                        candidate_rows = tuple(observer.candidate_rows)
                        if any(v < 0.0 or v > policy_max_linear_mps
                               or abs(w) > policy_max_angular_radps
                               for _, _, v, w, _ in candidate_rows):
                            raise RuntimeError(
                                "policy candidate exceeded the bounded qualification caps"
                            )
                        policy_prearm_inference = find_applied_nonzero_candidate(
                            read_complete_policy_trace(worker_trace_path), candidate_rows
                        )
                        if policy_prearm_inference is not None:
                            break
                        if now >= worker_inference_deadline:
                            raise TimeoutError(
                                "no observed nonzero candidate correlated with an applied "
                                "policy decision within 5 seconds of stable worker ownership"
                            )
                else:
                    worker_stable_since = None
                    worker_inference_deadline = None
            else:
                raise TimeoutError(
                    "policy worker endpoint and fresh candidate stream were not established"
                )
        else:
            worker_process_expected = None
        arm_client = observer.create_client(Trigger, "/policy_safety/arm")
        if readiness_client is None:
            readiness_client = observer.create_client(Trigger, "/policy_safety/arm_readiness")
        if navigation_episode:
            navigation_stop_client = observer.create_client(
                SetParametersAtomically, "/command_safety_supervisor/set_parameters_atomically"
            )
        if navigation_episode and not is_navigation_pilot:
            terminal_confirmation_client = observer.create_client(
                Trigger, "/policy_safety/confirm_terminal_cutoff")
            if not terminal_confirmation_client.wait_for_service(timeout_sec=2.0):
                raise RuntimeError("terminal cutoff confirmation endpoint unavailable before arm")
        if not arm_client.wait_for_service(timeout_sec=2.0):
            raise RuntimeError("supervisor arm service unavailable")
        if navigation_episode or exercise_external_abort_guard:
            external_abort_heartbeat = output / "independent_abort.heartbeat.json"
            external_abort_trigger = output / "independent_abort.trigger.json"
            external_abort_ready = output / "independent_abort.ready.json"
            if any(path.exists() for path in (external_abort_heartbeat, external_abort_trigger,
                                               external_abort_ready)):
                raise FileExistsError("refusing to overwrite external abort monitor state")
            external_abort_log = (output / "independent_abort.log").open("w", encoding="utf-8")
            external_abort_started_wall = time.monotonic()
            external_abort = subprocess.Popen(
                [sys.executable, str(Path(__file__).with_name("independent_gazebo_abort.py")),
                 "--heartbeat", str(external_abort_heartbeat),
                 "--trigger", str(external_abort_trigger),
                 "--ready", str(external_abort_ready),
                 "--log", str(output / "independent_abort_events.jsonl"),
                 "--native-gazebo",
                 "--lease-ms", "250", "--wall-timeout-s", "900", "--startup-grace-s", "2"],
                stdout=external_abort_log, stderr=subprocess.STDOUT, env=env,
                start_new_session=True,
            )
            if external_abort.poll() is not None:
                raise RuntimeError("independent heartbeat abort monitor failed to start")
            external_abort_identity = process_identity_snapshot(external_abort.pid)
            external_abort_process_expected = process_identity(external_abort.pid)
            if (external_abort.pid in {os.getpid(), supervisor.pid, worker.pid if worker else -1}
                    or not is_current_process(external_abort.pid, external_abort_process_expected)):
                raise RuntimeError("external abort monitor is not an independent, live process")
            external_abort_identity["boot_id"] = boot_id
            # This wait is only for process initialization while both owners are disarmed.
            # The heartbeat lease and startup grace inside the independent guard still apply.
            ready_deadline = external_abort_started_wall + 5.0
            while time.monotonic() < ready_deadline and not external_abort_ready.exists():
                if external_abort.poll() is not None:
                    raise RuntimeError("independent abort monitor exited before its ready handshake")
                time.sleep(0.01)
            if not external_abort_ready.exists():
                raise TimeoutError("independent abort monitor ready handshake timed out")
            ready_record = json.loads(external_abort_ready.read_text(encoding="utf-8"))
            if (ready_record.get("event") != "monitor_ready"
                    or ready_record.get("clock") != "CLOCK_MONOTONIC"
                    or ready_record.get("boot_id") != boot_id
                    or ready_record.get("pid") != external_abort.pid
                    or ready_record.get("heartbeat_lease_s") != 0.25
                    or ready_record.get("transport") != "gazebo_native"
                    or not isinstance(ready_record.get("monotonic_ns"), int)
                    or not external_abort_started_wall <= ready_record["monotonic_ns"] / 1e9 <= ready_deadline
                    or not is_current_process(external_abort.pid, external_abort_process_expected)):
                raise RuntimeError("independent abort monitor ready identity failed verification")
            # Ready is emitted only after the isolated process's native read-only
            # probe succeeds. A second blocking request here would stall the ROS executor.
            abort_probe_start = ready_record["monotonic_ns"] / 1e9
            refresh_external_abort_heartbeat()
        # Prepare service discovery before the final freshness query. No arm token is sent.
        arm_client_executable = (
            Path(get_package_prefix("robot_aplus_simulation")) /
            "lib/robot_aplus_simulation/watchdog_arm_client"
        )
        arm_client_trace_path = output / "gazebo_arm_client.jsonl"
        arm_client_trigger_path = output / "gazebo_arm_trigger.txt"
        arm_client_log_path = output / "gazebo_arm_client.log"
        if (not arm_client_executable.is_file()
                or any(path.exists() for path in (
                    arm_client_trace_path, arm_client_trigger_path, arm_client_log_path
                ))):
            raise RuntimeError("native downstream arm client is unavailable or evidence path exists")
        arm_client_log = arm_client_log_path.open("x", encoding="utf-8")
        arm_client_process = subprocess.Popen(
            [str(arm_client_executable), ARM, str(arm_client_trigger_path),
             str(arm_client_trace_path)],
            stdout=arm_client_log, stderr=subprocess.STDOUT, env=env,
            start_new_session=True,
        )
        arm_client_process_expected = process_identity(arm_client_process.pid)
        arm_client_warmup_deadline = time.monotonic() + 4.0
        arm_client_ready = None
        arm_client_warmup = None
        while time.monotonic() < arm_client_warmup_deadline:
            if arm_client_process.poll() is not None:
                raise RuntimeError(
                    f"native Gazebo arm client exited before readiness "
                    f"({arm_client_process.returncode})"
                )
            refresh_external_abort_heartbeat()
            observer.publish_zero_candidate()
            _wait_for_executor(executor_thread)
            if arm_client_trace_path.exists():
                try:
                    arm_events = [
                        json.loads(line) for line in
                        arm_client_trace_path.read_text(encoding="utf-8").splitlines()
                    ]
                except (OSError, json.JSONDecodeError):
                    arm_events = []
                arm_client_ready = next(
                    (row for row in reversed(arm_events)
                     if row.get("event") == "arm_client_ready"), None
                )
                arm_client_warmup = next(
                    (row for row in reversed(arm_events)
                     if row.get("event") == "warmup_request_result"), None
                )
                if arm_client_ready is not None and arm_client_warmup is not None:
                    break
        if arm_client_ready is None or arm_client_warmup is None:
            raise TimeoutError("native Gazebo arm client did not complete its read-only warmup")
        if not all((
            arm_client_ready.get("clock") == "CLOCK_MONOTONIC",
            arm_client_warmup.get("clock") == "CLOCK_MONOTONIC",
            arm_client_ready.get("boot_id") == boot_id,
            arm_client_warmup.get("boot_id") == boot_id,
            arm_client_ready.get("pid") == arm_client_process.pid,
            arm_client_warmup.get("pid") == arm_client_process.pid,
            arm_client_ready.get("tid", 0) > 0,
            arm_client_warmup.get("request_data") is False,
            arm_client_warmup.get("request_executed") is True,
            arm_client_warmup.get("service_success") is True,
            arm_client_warmup.get("response_data") is False,
            arm_client_warmup.get("ready") is True,
            is_current_process(arm_client_process.pid, arm_client_process_expected),
            not arm_client_trigger_path.exists(),
        )):
            raise RuntimeError("native Gazebo arm client warmup identity or read-only result failed")
        handoff("arm_client_identity_enqueue", receipt_writer.submit, output / "gazebo_arm_client_identity.json", {
            "pid": arm_client_process.pid, "process_identity": arm_client_process_expected,
            "boot_id": boot_id, "warmup_event": arm_client_ready,
            "warmup_result": arm_client_warmup,
            "explicit_supervisor_arm_completed": False,
        })
        if localization_refresh_probe:
            if last_localization_pose_source_sim_s is None:
                raise RuntimeError("localization refresh probe lacks its first validated AMCL pose")
            probe_path = output / "localization_refresh_probe.json"
            probe_path.open("x", encoding="utf-8").close()
            probe_start_wall = time.monotonic()
            probe_start_sim_s = observer.clock_sim
            probe_target_sim_s = last_localization_pose_source_sim_s + 0.35
            probe_deadline = probe_start_wall + 15.0
            while observer.clock_sim is None or observer.clock_sim < probe_target_sim_s:
                refresh_external_abort_heartbeat()
                if (time.monotonic() >= probe_deadline or supervisor_arm_succeeded
                        or gazebo_arm_succeeded or observer.watchdog is None
                        or observer.watchdog.state != "zero_only"
                        or not observer.watchdog.wheel_targets_zero
                        or observer.watchdog.epoch != observer.clock_rewinds):
                    raise RuntimeError("disarmed localization refresh probe lost its bounded safe state")
                sensor_failures = [failure for failure in observer.freshness_failures()
                                   if failure != "map_odom_tf_invalid_or_unsynchronized"]
                if sensor_failures:
                    raise RuntimeError(
                        "localization refresh probe lost synchronized sensors: "
                        + ",".join(sensor_failures)
                    )
                observer.publish_zero_candidate()
                if any(v != 0.0 or w != 0.0 for _, v, w in observer.final_rows):
                    raise RuntimeError("nonzero final command occurred during the refresh probe")
                _wait_for_executor(executor_thread)
            probe_record = {
                "clock": "CLOCK_MONOTONIC",
                "boot_id": boot_id,
                "pid": os.getpid(),
                "epoch": observer.watchdog.epoch,
                "start_wall_s": probe_start_wall,
                "start_sim_s": probe_start_sim_s,
                "first_pose_source_sim_s": last_localization_pose_source_sim_s,
                "target_sim_s": probe_target_sim_s,
                "reached_wall_s": time.monotonic(),
                "reached_sim_s": observer.clock_sim,
                "measured_age_sim_s": observer.clock_sim - last_localization_pose_source_sim_s,
                "supervisor_armed": False,
                "downstream_armed": False,
                "all_final_commands_zero": True,
            }
            with probe_path.open("w", encoding="utf-8") as stream:
                json.dump(probe_record, stream, indent=2)
        # Read the supervisor's own readiness while still disarmed. In particular, its
        # isolated clock probe can discover Gazebo later than the test observer.
        pre_arm_deadline = time.monotonic() + 5.0
        pre_arm_ready_wall = None
        readiness_future = None
        readiness_next_query = 0.0
        readiness_records = []
        while time.monotonic() < pre_arm_deadline:
            refresh_external_abort_heartbeat()
            _wait_for_executor(executor_thread)
            now = time.monotonic()
            if now - last_goal >= 0.10:
                observer.publish_goal(*goal_odom)
                last_goal = now
            observer.publish_zero_candidate()
            failures = observer.freshness_failures()
            hard_faults = [failure for failure in failures if not any(
                marker in failure for marker in ("_stale", "_unsynchronized")
            )]
            if hard_faults:
                raise RuntimeError("unsafe pre-arm status: " + ",".join(hard_faults))
            if readiness_future is not None and readiness_future.done():
                readiness = readiness_future.result()
                status = json.loads(readiness.message)
                readiness_records.append({"received_wall": now, "ready": readiness.success, **status})
                readiness_future = None
                readiness_next_query = now + 0.10
                if (readiness.success and not failures and observer.watchdog is not None
                        and observer.watchdog.state == "zero_only"
                        and status["epoch"] == observer.watchdog.epoch
                        and (not status.get("localization_required")
                             or status.get("has_valid_localization") is True)):
                    pre_arm_ready_wall = now
                    break
                measurement_status = status.get("localization_measurement")
                if not isinstance(measurement_status, dict):
                    measurement_status = {}
                watchdog = observer.watchdog
                retry_sensor_failures = [
                    failure for failure in failures
                    if failure != "map_odom_tf_invalid_or_unsynchronized"
                ]
                epoch_matches = bool(
                    watchdog is not None
                    and status.get("epoch") == watchdog.epoch
                    and observer.clock_rewinds == watchdog.epoch
                )
                if (amcl_goal_assistance_enabled
                        and status.get("localization_required") is True
                        and localization_refresh_retry_is_allowed(
                            localization_required=True,
                            has_valid_localization=(
                                status.get("has_valid_localization") is True
                            ),
                            localization_reason=status.get("localization_reason") or "",
                            localization_detail=measurement_status.get("detail"),
                            request_pending=False,
                            previous_request_acknowledged=(
                                last_localization_refresh_acknowledged
                            ),
                            attempts=localization_refresh_attempts,
                            current_sim_s=(observer.clock_sim
                                           if observer.clock_sim is not None else math.nan),
                            last_request_sim_s=last_localization_refresh_sim_s,
                            supervisor_armed=supervisor_arm_succeeded,
                            downstream_armed=(
                                watchdog is None or watchdog.state != "zero_only"
                            ),
                            watchdog_state=watchdog.state if watchdog else "",
                            wheel_targets_zero=(
                                watchdog.wheel_targets_zero if watchdog else False
                            ),
                            epoch_matches=epoch_matches,
                            sensor_state_fresh=not retry_sensor_failures,
                        )):
                    localization_refresh_sequence += 1
                    localization_refresh_attempts += 1
                    refresh = _request_fresh_amcl_measurement(
                        observer, executor_thread, localizer_update_client, readiness_client,
                        trace_path=localization_refresh_trace_path,
                        boot_id=boot_id, request_id=localization_refresh_sequence,
                        keepalive=refresh_external_abort_heartbeat,
                        is_disarmed=lambda: (
                            not supervisor_arm_succeeded and not gazebo_arm_succeeded
                        ),
                    )
                    last_localization_refresh_sim_s = refresh["request_sim_s"]
                    last_localization_refresh_acknowledged = refresh["service_acknowledged"]
                    if refresh["success"]:
                        last_localization_pose_source_sim_s = refresh["measurement"]["source_sim_s"]
                    readiness_records[-1]["localization_refresh"] = {
                        "request_id": localization_refresh_sequence,
                        "request_sim_time_s": refresh["request_sim_s"],
                        "request_success": refresh["success"],
                        "last_supervisor_readiness": refresh.get("last_supervisor_readiness"),
                        "fresh_measurement": refresh["measurement"],
                        "source_age_sim_s": refresh.get("source_age_sim_s"),
                        "ack_is_not_localization_authorization": True,
                    }
                    result["localization_refresh_attempts"] = localization_refresh_attempts
            if (readiness_future is None and now >= readiness_next_query
                    and readiness_client.service_is_ready()):
                readiness_future = readiness_client.call_async(Trigger.Request())
        (output / "supervisor_arm_readiness.json").write_text(
            json.dumps({"boot_id": boot_id, "records": readiness_records}, indent=2), encoding="utf-8",
        )
        if pre_arm_ready_wall is None:
            raise RuntimeError(
                "fresh zero-only data did not recover after endpoint checks; "
                f"failures={observer.freshness_failures()}"
            )
        benchmark_initial_ground_truth = None
        if benchmark_navigation:
            status = observer.watchdog
            raw_status = observer.watchdog_raw or ""
            status_fields = {
                key: value for token in raw_status.split()[1:] if "=" in token
                for key, value in (token.split("=", 1),)
            }
            if (status is None or status.state != "zero_only"
                    or not status.wheel_targets_zero):
                raise RuntimeError("benchmark episode lacks a disarmed zero-target start state")
            try:
                benchmark_initial_ground_truth = (
                    float(status_fields["x"]), float(status_fields["y"])
                )
            except (KeyError, ValueError) as exc:
                raise RuntimeError("pre-arm watchdog status lacks finite ground-truth pose") from exc
            if not all(math.isfinite(value) for value in benchmark_initial_ground_truth):
                raise RuntimeError("pre-arm watchdog pose is not finite")
        owner = _endpoint_rows(observer, "/cmd_vel")
        candidate = _endpoint_rows(observer, "/cmd_vel_policy")
        if (len(owner) != 1 or not is_authorized_endpoint(owner, identity["gid"])
                or not candidate_owner_is_valid(candidate)):
            raise RuntimeError("command ownership changed before explicit supervisor arm")
        if nav2_mode and observer.goal_rows:
            raise RuntimeError("Nav2 goal was published before the explicit safety arm sequence")
        if nav2_mode and navigation_episode and any(
            row[4] != 0.0 or row[5] != 0.0 for row in observer.nav2_command_rows
        ):
            raise RuntimeError("Nav2 produced a nonzero candidate before the explicit arm sequence")
        candidate_endpoint_verified = candidate
        if prearm_only:
            if (observer.watchdog is None or observer.watchdog.state != "zero_only"
                    or not observer.watchdog.wheel_targets_zero
                    or supervisor_arm_succeeded or gazebo_arm_succeeded):
                raise RuntimeError("pre-arm-only boundary was reached without disarmed zero targets")
            nonzero_final_commands = sum(
                v != 0.0 or w != 0.0 for _, v, w in observer.final_rows
            )
            if nonzero_final_commands:
                raise RuntimeError("nonzero final command observed before pre-arm-only completion")
            result.update({
                "result": "PASS",
                "phase": "stage_c_validation_world_prearm_only",
                "prearm_only": True,
                "arm_attempts": 0,
                "supervisor_armed": False,
                "downstream_armed": False,
                "prearm_ready_wall": pre_arm_ready_wall,
                "localization_required": uses_localization,
                "localization_readiness": readiness_records[-1] if readiness_records else None,
                "localization_refresh_attempts": localization_refresh_attempts,
                "navigation_method": algorithm.upper() if policy_mode else "zero-only fixture",
                "scenario_id": scenario_id,
                "manifest_sha256": hashlib.sha256(manifest_path.read_bytes()).hexdigest(),
                "world_sha256": scenario["world_sha256"],
                "ros_final_publishers": owner,
                "verified_candidate_endpoint": candidate_endpoint_verified,
                "candidate_count": len(observer.candidate_rows),
                "nonzero_candidate_count": count_nonzero_candidate_rows(observer.candidate_rows),
                "final_command_count": len(observer.final_rows),
                "nonzero_final_command_count": nonzero_final_commands,
                "watchdog_state": observer.watchdog.state,
                "watchdog_wheel_targets_zero": observer.watchdog.wheel_targets_zero,
                "gazebo_ground_truth_drift_m": 0.0,
            })
            return result
        # Keep publishing only zero candidates until both explicit arm operations finish.
        arm_started = time.monotonic()
        future = arm_client.call_async(Trigger.Request())
        deadline = time.monotonic() + 2.0
        while not future.done() and time.monotonic() < deadline:
            refresh_external_abort_heartbeat()
            _wait_for_executor(executor_thread)
            now = time.monotonic()
            if now - last_goal >= 0.10:
                observer.publish_goal(*goal_odom)
                last_goal = now
            observer.publish_zero_candidate()
        handoff("prearm_sequence_enqueue", receipt_writer.submit, output / "prearm_sequence.json", {
            "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
            "native_client_ready_ns": arm_client_ready["monotonic_ns"],
            "final_readiness_received_wall": pre_arm_ready_wall,
            "supervisor_arm_requested_wall": arm_started,
            "supervisor_arm_reply_observed_wall": time.monotonic(),
            "reply_completed": future.done(),
            "accepted": bool(future.done() and future.result() is not None
                             and future.result().success),
            "arm_attempts": 1,
        })
        if not future.done() or future.result() is None or not future.result().success:
            raise RuntimeError("supervisor explicit arm rejected")
        supervisor_arm_succeeded = True
        supervisor_arm_ack_ns = time.monotonic_ns()
        if is_navigation_pilot:
            navigation_pilot_deadline_ns = (
                supervisor_arm_ack_ns + round(navigation_pilot_window_s * 1_000_000_000)
            )
            if not navigation_stop_client.service_is_ready():
                raise RuntimeError("navigation pilot deadline service not ready before downstream arm")
            handoff("navigation_pilot_bound_enqueue", receipt_writer.submit,
                    output / "navigation_pilot_bound.json", {
                "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
                "arm_ack_monotonic_ns": supervisor_arm_ack_ns,
                "deadline_ns": navigation_pilot_deadline_ns,
                "maximum_window_wall_s": navigation_pilot_window_s,
                "supervisor_pid": supervisor.pid, "watchdog_pid": observer.watchdog.process_id,
                "watchdog_epoch": observer.watchdog.epoch,
                "included_in_benchmark": False,
            })
        observer.nav2_supervisor_armed = True
        if bounded_policy_stop:
            deadline_client = observer.create_client(
                SetParametersAtomically, "/command_safety_supervisor/set_parameters_atomically"
            )
            deadline_service_wait_until = time.monotonic() + 2.0
            while not deadline_client.service_is_ready() and time.monotonic() < deadline_service_wait_until:
                refresh_external_abort_heartbeat()
                _wait_for_executor(executor_thread)
            if not deadline_client.service_is_ready():
                raise TimeoutError("supervisor final-command deadline service was not discovered")
            policy_deadline_started_ns = time.monotonic_ns()
            policy_command_deadline_ns = (
                policy_deadline_started_ns + int(round(pulse_duration_s * 1_000_000_000))
            )
            deadline_future = deadline_client.call_async(SetParametersAtomically.Request(
                parameters=[Parameter(
                    SCHEDULED_STOP_PARAMETER, value=policy_command_deadline_ns
                ).to_parameter_msg()],
            ))
            while not deadline_future.done() and time.monotonic_ns() < policy_command_deadline_ns:
                refresh_external_abort_heartbeat()
                observer.publish_zero_candidate()
                _wait_for_executor(executor_thread)
            if not deadline_future.done():
                raise TimeoutError("final-command deadline was not acknowledged inside the bounded window")
            deadline_response = deadline_future.result()
            policy_deadline_ack_ns = time.monotonic_ns()
            if (deadline_response is None or deadline_response.result is None
                    or not deadline_response.result.successful
                    or policy_deadline_ack_ns >= policy_command_deadline_ns):
                raise RuntimeError("supervisor rejected or acknowledged an expired policy deadline")
            handoff("policy_deadline_enqueue", receipt_writer.submit, output / "policy_command_deadline.json", {
                "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
                "started_monotonic_ns": policy_deadline_started_ns,
                "deadline_monotonic_ns": policy_command_deadline_ns,
                "acknowledged_monotonic_ns": policy_deadline_ack_ns,
                "duration_limit_s": pulse_duration_s,
                "supervisor_pid": supervisor.pid,
                "watchdog_pid": observer.watchdog.process_id,
                "watchdog_epoch": observer.watchdog.epoch,
                "state_at_ack": observer.watchdog.state,
            })
        if (policy_command_deadline_ns is not None
                and policy_command_deadline_ns - time.monotonic_ns() <= COMMAND_DRAIN_NS):
            raise RuntimeError("policy deadline has no final-publisher window left before Gazebo arm")
        if nav2_mode and observer.goal_rows:
            raise RuntimeError("Nav2 goal was published before downstream watchdog arm")
        if nav2_mode and navigation_episode and any(
            row[4] != 0.0 or row[5] != 0.0 for row in observer.nav2_command_rows
        ):
            raise RuntimeError("Nav2 produced a nonzero candidate before downstream watchdog arm")
        if (arm_client_process is None or arm_client_process.poll() is not None
                or arm_client_trigger_path is None or arm_client_trigger_path.exists()
                or not is_current_process(arm_client_process.pid, arm_client_process_expected)):
            raise RuntimeError("pre-warmed native Gazebo arm client identity changed before explicit arm")
        refresh_external_abort_heartbeat()
        if (policy_command_deadline_ns is not None
                and policy_command_deadline_ns - time.monotonic_ns() <= COMMAND_DRAIN_NS):
            raise RuntimeError("policy deadline expired before live arm token publication")
        arm_trigger_started_ns = time.monotonic_ns()
        handoff("arm_token_publication", publish_arm_token, arm_client_trigger_path)
        gazebo_arm_started = arm_trigger_started_ns / 1_000_000_000.0
        handoff("arm_trigger_enqueue", receipt_writer.submit, output / "gazebo_arm_client_trigger.json", {
            "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
            "trigger_monotonic_ns": arm_trigger_started_ns, "token": "arm",
            "caller_pid": os.getpid(), "client_pid": arm_client_process.pid,
            "supervisor_arm_completed": True,
            "supervisor_arm_ack_monotonic_ns": supervisor_arm_ack_ns,
            "policy_deadline_monotonic_ns": policy_command_deadline_ns,
        })
        arm_completion_deadline = (
            (policy_command_deadline_ns - COMMAND_DRAIN_NS) / 1_000_000_000.0
            if policy_command_deadline_ns is not None else time.monotonic() + 2.0
        )
        while (arm_client_process.poll() is None
               and time.monotonic() < arm_completion_deadline):
            refresh_external_abort_heartbeat()
            observer.publish_zero_candidate()
            _wait_for_executor(executor_thread)
        arm_client_returncode = arm_client_process.poll()
        if arm_client_returncode is None:
            # The independent abort monitor is triggered by the unchanged deadline.
            refresh_external_abort_heartbeat()
            raise TimeoutError("native Gazebo arm did not complete before the final-command drain window")
        try:
            arm_events = [
                json.loads(line) for line in
                arm_client_trace_path.read_text(encoding="utf-8").splitlines()
            ]
        except (OSError, json.JSONDecodeError) as exc:
            raise RuntimeError("native Gazebo arm trace is incomplete") from exc
        warmup_requests = [row for row in arm_events
                           if row.get("event") == "warmup_request_start"]
        warmup_results = [row for row in arm_events
                          if row.get("event") == "warmup_request_result"]
        arm_requests = [row for row in arm_events if row.get("event") == "arm_request_start"]
        arm_results = [row for row in arm_events if row.get("event") == "arm_request_result"]
        arm_result = arm_results[0] if len(arm_results) == 1 else None
        gazebo_arm_succeeded = bool(
            arm_result is not None and arm_result.get("accepted") is True
            and arm_result.get("request_data") is True
            and arm_result.get("request_executed") is True
            and arm_result.get("service_success") is True
            and arm_result.get("response_data") is True
        )
        arm_completion_cutoff_ns = (
            policy_command_deadline_ns - COMMAND_DRAIN_NS
            if policy_command_deadline_ns is not None else None
        )
        handoff("arm_result_enqueue", receipt_writer.submit, output / "gazebo_arm_client_result.json", {
            "returncode": arm_client_returncode, "boot_id": boot_id,
            "client_pid": arm_client_process.pid, "event_id": (
                arm_result.get("event_id") if arm_result is not None else None
            ),
            "request_count": len(arm_requests), "result_count": len(arm_results),
            "warmup_request_count": len(warmup_requests),
            "warmup_result_count": len(warmup_results),
            "supervisor_arm_ack_monotonic_ns": supervisor_arm_ack_ns,
            "trigger_monotonic_ns": arm_trigger_started_ns,
            "deadline_monotonic_ns": policy_command_deadline_ns,
            "completion_cutoff_monotonic_ns": arm_completion_cutoff_ns,
            "result": arm_result,
        })
        if (not gazebo_arm_succeeded or len(warmup_requests) != 1
                or len(warmup_results) != 1 or len(arm_requests) != 1
                or arm_client_returncode != 0
                or arm_result.get("boot_id") != boot_id
                or arm_result.get("pid") != arm_client_process.pid
                or arm_result.get("clock") != "CLOCK_MONOTONIC"
                or arm_requests[0].get("boot_id") != boot_id
                or arm_requests[0].get("clock") != "CLOCK_MONOTONIC"
                or arm_requests[0].get("pid") != arm_client_process.pid
                or arm_requests[0].get("request_data") is not True
                or arm_requests[0].get("event_id") != arm_result.get("event_id")
                or arm_requests[0].get("monotonic_ns", 0) < arm_trigger_started_ns
                or supervisor_arm_ack_ns is None
                or arm_client_ready.get("monotonic_ns", 2**63 - 1) >= supervisor_arm_ack_ns
                or arm_requests[0].get("monotonic_ns", 0) < supervisor_arm_ack_ns
                or (policy_deadline_ack_ns is not None and
                    arm_requests[0].get("monotonic_ns", 0) < policy_deadline_ack_ns)
                or arm_result.get("completed_ns", 0) < arm_result.get("started_ns", 0)
                or arm_result.get("latency_ns", -1) != (
                    arm_result.get("completed_ns", 0) - arm_result.get("started_ns", 0)
                )
                or arm_result.get("monotonic_ns", 0) < arm_result.get("completed_ns", 0)
                or (arm_completion_cutoff_ns is not None and
                    arm_result.get("completed_ns", 0) >= arm_completion_cutoff_ns)):
            raise RuntimeError("native Gazebo downstream arm failed its single-use identity/deadline gate")
        observer.nav2_downstream_armed = True
        post_arm_deadline = time.monotonic() + 1.5
        post_arm_ready_wall = None
        while time.monotonic() < post_arm_deadline:
            refresh_external_abort_heartbeat()
            _wait_for_executor(executor_thread)
            now = time.monotonic()
            if now - last_goal >= 0.10:
                observer.publish_goal(*goal_odom)
                last_goal = now
            observer.publish_zero_candidate()
            if (not policy_mode and
                    any(v != 0.0 or w != 0.0 for _, v, w in observer.final_rows)):
                raise RuntimeError("nonzero final command observed during zero-only post-arm recovery")
            failures = observer.freshness_failures(allow_leased=True)
            hard_faults = [
                failure for failure in failures
                if not any(marker in failure for marker in (
                    "_stale", "_unsynchronized", "watchdog_source_stale",
                )) and not (policy_mode and failure == "wheel_target_nonzero")
            ]
            if hard_faults:
                raise RuntimeError("unsafe condition after zero-only arm: " + ",".join(hard_faults))
            sensors_after_arm = all(
                received is not None and received > gazebo_arm_started
                for received in (observer.scan_received, observer.odom_received,
                                 observer.tf_received)
            )
            readiness_failures = [
                failure for failure in failures
                if not (policy_mode and failure == "wheel_target_nonzero")
            ]
            if (not readiness_failures and sensors_after_arm and observer.watchdog is not None
                    and observer.watchdog.state == "leased"):
                post_arm_ready_wall = now
                break
        if post_arm_ready_wall is None:
            raise RuntimeError(
                "fresh synchronized sensors did not recover after zero-only arm; "
                f"failures={observer.freshness_failures(allow_leased=True)}"
            )
        refresh_external_abort_heartbeat()
        observer.nav2_post_arm_inputs_fresh = True
        if navigation_episode and not is_navigation_pilot:
            status = observer.watchdog
            if status is None or status.state != "leased":
                raise RuntimeError("terminal drain requires a current leased watchdog")
            armed_event = _read_benchmark_arm_event(
                output / "watchdog.jsonl", expected_boot_id=boot_id,
                expected_epoch=status.epoch, expected_process_id=status.process_id,
                refresh_heartbeat=refresh_external_abort_heartbeat)
            cutoff_ns = benchmark_command_cutoff_sim_ns(
                armed_event, expected_boot_id=boot_id, expected_epoch=status.epoch,
                expected_process_id=status.process_id)
            if not navigation_stop_client.service_is_ready():
                raise RuntimeError("terminal drain parameter endpoint is unavailable")
            requested_ns = time.monotonic_ns()
            future = navigation_stop_client.call_async(
                SetParametersAtomically.Request(parameters=[Parameter(
                    SCHEDULED_SIM_STOP_PARAMETER, value=cutoff_ns).to_parameter_msg()]))
            ack_limit = time.monotonic() + 1.0
            while not future.done() and time.monotonic() < ack_limit:
                refresh_external_abort_heartbeat()
                _wait_for_executor(executor_thread)
            if (not future.done() or future.result() is None
                    or not future.result().result.successful
                    or observer.clock_sim_ns is None or observer.clock_sim_ns >= cutoff_ns
                    or observer.watchdog is None or observer.watchdog.state != "leased"
                    or observer.watchdog.epoch != status.epoch
                    or observer.watchdog.process_id != status.process_id
                    or any(failure != "wheel_target_nonzero" or not policy_mode
                           for failure in observer.freshness_failures(allow_leased=True))):
                raise RuntimeError("terminal simulation cutoff was not acknowledged in a fresh armed epoch")
            cutoff_ack_ns = time.monotonic_ns()
            confirmation_requested_ns = time.monotonic_ns()
            confirmation = terminal_confirmation_client.call_async(Trigger.Request())
            confirm_limit = time.monotonic() + 1.0
            while not confirmation.done() and time.monotonic() < confirm_limit:
                refresh_external_abort_heartbeat()
                _wait_for_executor(executor_thread)
            if (not confirmation.done() or confirmation.result() is None
                    or not confirmation.result().success):
                raise RuntimeError("terminal cutoff confirmation failed; motion remains inhibited")
            confirmed = json.loads(confirmation.result().message)
            if (confirmed.get("simulation_deadline_ns") != cutoff_ns
                    or confirmed.get("boot_id") != boot_id
                    or confirmed.get("supervisor_pid") != supervisor.pid
                    or type(confirmed.get("clock_epoch")) is not int):
                raise RuntimeError("terminal cutoff confirmation identity mismatch")
            terminal_command_drain = {
                "clock": "ROS_SIMULATION_TIME", "wall_clock": "CLOCK_MONOTONIC",
                "boot_id": boot_id, "watchdog_pid": status.process_id,
                "watchdog_epoch": status.epoch, "supervisor_pid": supervisor.pid,
                "native_arm_sim_ns": armed_event["sim_ns"],
                "command_cutoff_sim_ns": cutoff_ns,
                "native_timeout_sim_ns": armed_event["sim_ns"] + 120_000_000_000,
                "goal_hold_margin_sim_ns": 1_000_000_000,
                "requested_monotonic_ns": requested_ns,
                "acknowledged_monotonic_ns": cutoff_ack_ns,
                "confirmation_requested_ns": confirmation_requested_ns,
                "confirmation_observed_ns": time.monotonic_ns(),
                "supervisor_clock_epoch": confirmed["clock_epoch"],
                "applies_to_all_methods": True,
                "zero_only_qualification": terminal_drain_zero_only,
            }
            receipt_writer.submit(output / "terminal_command_drain.json", terminal_command_drain)
        if nav2_mode and navigation_episode and not terminal_drain_zero_only:
            if not nav2_goal_may_be_published(
                supervisor_armed=supervisor_arm_succeeded,
                downstream_armed=gazebo_arm_succeeded,
                fresh_post_arm_inputs=post_arm_ready_wall is not None,
            ):
                raise RuntimeError("Nav2 goal authorization prerequisites are not all satisfied")
            observer.nav2_goal_authorized = True
            observer.nav2_goal_authorized_wall = time.monotonic()
            observer.publish_goal(*goal_odom)
            last_goal = time.monotonic()
        if scheduled_stop:
            schedule_client = observer.create_client(
                SetParametersAtomically, "/command_safety_supervisor/set_parameters_atomically"
            )
            schedule_delay_s = scheduled_pulse_coordination_delay_s(
                pulse_duration_s, is_qualification=qualify_motion_envelope,
            )
            scheduled_stop_ns = time.monotonic_ns() + round(schedule_delay_s * 1_000_000_000)
            scheduled_start_wall = scheduled_stop_ns / 1e9 - (pulse_duration_s or 0.5)

            def keep_schedule_zero():
                nonlocal last_goal
                refresh_external_abort_heartbeat()
                now = time.monotonic()
                if now - last_goal >= 0.10:
                    observer.publish_goal(*goal_odom)
                    observer.publish_zero_candidate()
                    last_goal = now
                failures = observer.freshness_failures(allow_leased=True)
                if failures or observer.watchdog is None or observer.watchdog.state != "leased":
                    raise RuntimeError("scheduled stop preparation lost readiness: " + ",".join(failures))

            ok, _ = _request_gazebo_service(
                SCHEDULE_STOP_SERVICE, "gz.msgs.StringMsg", f'data: "{scheduled_stop_ns}"',
                str(scheduled_stop_ns), env=env, timeout_ms=1000, boot_id=boot_id,
                trace_path=output / "gazebo_service_calls.jsonl",
                executor_thread=executor_thread, refresh_heartbeat=keep_schedule_zero,
            )
            if not ok or not schedule_client.service_is_ready():
                raise RuntimeError("scheduled stop downstream acknowledgement or ROS endpoint missing")
            parameter = Parameter(SCHEDULED_STOP_PARAMETER, value=scheduled_stop_ns)
            future = schedule_client.call_async(SetParametersAtomically.Request(
                parameters=[parameter.to_parameter_msg()],
            ))
            while not future.done() and time.monotonic() < scheduled_start_wall:
                keep_schedule_zero()
                _wait_for_executor(executor_thread)
            if (not future.done() or future.result() is None or not future.result().result.successful
                    or time.monotonic() >= scheduled_start_wall):
                raise RuntimeError("both stop deadlines must be acknowledged before the pulse")
            (output / "scheduled_stop.json").write_text(json.dumps({
                "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
                "deadline_ns": scheduled_stop_ns, "motion_allowed_wall_s": scheduled_start_wall,
                "confirmed_ns": time.monotonic_ns(), "epoch": observer.watchdog.epoch,
                "supervisor_pid": supervisor.pid, "watchdog_pid": observer.watchdog.process_id,
            }, indent=2), encoding="utf-8")
            while time.monotonic() < scheduled_start_wall:
                keep_schedule_zero()
                _wait_for_executor(executor_thread)
        if pulse_duration_s > 0.0:
            if bounded_policy_stop:
                pulse_started_wall = policy_deadline_started_ns / 1e9
                pulse_deadline = policy_command_deadline_ns / 1e9
            else:
                pulse_started_wall = time.monotonic()
                pulse_deadline = (scheduled_stop_ns / 1e9 if scheduled_stop_ns is not None
                                  else pulse_started_wall + pulse_duration_s)
            next_candidate = pulse_started_wall
            while time.monotonic() < pulse_deadline:
                refresh_external_abort_heartbeat()
                _wait_for_executor(executor_thread)
                now = time.monotonic()
                if now >= pulse_deadline:
                    break
                if now - last_goal >= 0.10:
                    observer.publish_goal(*goal_odom)
                    last_goal = now
                if not policy_mode and next_candidate <= time.monotonic() < pulse_deadline:
                    observer.publish_zero_candidate(pulse_linear_mps, pulse_angular_radps)
                    next_candidate = now + 0.04
                if policy_mode:
                    if worker is None or worker.poll() is not None:
                        raise RuntimeError("policy worker exited during the bounded motion window")
                    if any(v < 0.0 or v > policy_max_linear_mps
                           or abs(w) > policy_max_angular_radps
                           for _, _, v, w, _ in observer.candidate_rows):
                        raise RuntimeError("policy candidate exceeded the verified motion envelope")
                    if any(v < 0.0 or v > policy_max_linear_mps
                           or abs(w) > policy_max_angular_radps
                           for _, v, w in observer.final_rows):
                        raise RuntimeError("supervisor command exceeded the verified motion envelope")
                failures = [failure for failure in observer.freshness_failures(allow_leased=True)
                            if failure != "wheel_target_nonzero"]
                if failures or observer.watchdog.state != "leased":
                    raise RuntimeError("readiness/watchdog failed during bounded pulse: " +
                                       ",".join(failures))
        elif navigation_episode:
            start_status = observer.watchdog
            if (start_status is None or start_status.state != "leased"
                    or benchmark_initial_ground_truth is None):
                raise RuntimeError("missing current armed benchmark start state")
            watchdog_trace_path = output / "watchdog.jsonl"
            episode_start_sim_s = _read_benchmark_arm_sim_time(
                watchdog_trace_path,
                expected_boot_id=boot_id,
                expected_epoch=start_status.epoch,
                expected_process_id=start_status.process_id,
                refresh_heartbeat=refresh_external_abort_heartbeat,
            )
            if (start_status.simulation_time_s < episode_start_sim_s
                    or start_status.simulation_time_s - episode_start_sim_s > MAX_AGE_S):
                raise RuntimeError("first leased watchdog state is not synchronized to arm time")
            episode_epoch = start_status.epoch
            watchdog_process_id = start_status.process_id
            start_x, start_y = benchmark_initial_ground_truth
            episode_monitor = PointGoalEpisodeMonitor(
                start_sim_s=episode_start_sim_s, start_x_m=start_x, start_y_m=start_y,
                coordinate_frame=goal_coordinate_frame,
                goal_x_m=float(scenario["goal_pose"]["x"]),
                goal_y_m=float(scenario["goal_pose"]["y"]),
                timeout_sim_s=episode_timeout_sim_s,
                goal_tolerance_m=float(scenario.get("goal_tolerance_m", 0.25)),
                goal_hold_sim_s=1.0, stopped_linear_mps=0.003,
                stopped_angular_radps=0.005, max_sample_gap_sim_s=MAX_AGE_S,
            )
            episode_wall_start = time.monotonic()
            next_watchdog_row = len(observer.watchdog_rows)
            next_contact_row = len(observer.contact_rows)
            collision_pending = False
            zero_checked_commands = 0
            loop_wall_limit = time.monotonic() + 880.0
            while time.monotonic() < loop_wall_limit:
                refresh_external_abort_heartbeat()
                _wait_for_executor(executor_thread)
                now = time.monotonic()
                if is_navigation_pilot:
                    remaining_ns = navigation_pilot_deadline_ns - time.monotonic_ns()
                    if remaining_ns <= 0:
                        if policy_command_deadline_ns is None or episode_update is None:
                            raise RuntimeError("pilot boundary reached without installed stop or pose evidence")
                        episode_outcome = "pilot_window_elapsed"
                        break
                    if policy_command_deadline_ns is None and remaining_ns <= 2_500_000_000:
                        # Immutable arm-based deadline; no extension and no change to the
                        # supervisor's existing 3-second setter or downstream watchdog.
                        policy_deadline_started_ns = supervisor_arm_ack_ns
                        policy_command_deadline_ns = navigation_pilot_deadline_ns
                        deadline_future = navigation_stop_client.call_async(
                            SetParametersAtomically.Request(parameters=[Parameter(
                                SCHEDULED_STOP_PARAMETER, value=policy_command_deadline_ns,
                            ).to_parameter_msg()]))
                        while (not deadline_future.done() and
                               time.monotonic_ns() < policy_command_deadline_ns - COMMAND_DRAIN_NS):
                            refresh_external_abort_heartbeat()
                            _wait_for_executor(executor_thread)
                        policy_deadline_ack_ns = time.monotonic_ns()
                        if (not deadline_future.done() or deadline_future.result() is None
                                or not deadline_future.result().result.successful
                                or policy_deadline_ack_ns >= policy_command_deadline_ns - COMMAND_DRAIN_NS):
                            raise RuntimeError("pilot final-command stop was not acknowledged before its drain window")
                        handoff("pilot_deadline_enqueue", receipt_writer.submit,
                                output / "policy_command_deadline.json", {
                            "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
                            "started_monotonic_ns": policy_deadline_started_ns,
                            "deadline_monotonic_ns": policy_command_deadline_ns,
                            "acknowledged_monotonic_ns": policy_deadline_ack_ns,
                            "duration_limit_s": navigation_pilot_window_s,
                            "supervisor_pid": supervisor.pid,
                            "watchdog_pid": observer.watchdog.process_id,
                            "watchdog_epoch": observer.watchdog.epoch,
                            "state_at_ack": observer.watchdog.state,
                        })
                    now = time.monotonic()
                    if time.monotonic_ns() >= navigation_pilot_deadline_ns:
                        raise RuntimeError("pilot stop acknowledgement consumed its final observation window")
                if terminal_drain_zero_only:
                    observer.publish_zero_candidate()
                    if observer.watchdog is not None and not observer.watchdog.wheel_targets_zero:
                        raise RuntimeError("nonzero wheel target in terminal-drain zero qualification")
                    new_final_rows = tuple(observer.final_rows[zero_checked_commands:])
                    zero_checked_commands += len(new_final_rows)
                    if any(v != 0.0 or w != 0.0 for _, v, w in new_final_rows):
                        raise RuntimeError("nonzero final command in terminal-drain zero qualification")
                if now - last_goal >= 0.10:
                    observer.publish_goal(*goal_odom)
                    last_goal = now
                terminal_timeout = (
                    observer.watchdog is not None
                    and observer.watchdog.state == "episode_timeout"
                )
                terminal_timeout_valid = terminal_timeout and watchdog_episode_timeout_is_valid(
                    observer.watchdog,
                    now_wall_s=now,
                    expected_boot_id=boot_id,
                    expected_epoch=episode_epoch,
                    expected_process_id=watchdog_process_id,
                    episode_start_sim_s=episode_start_sim_s,
                    timeout_sim_s=episode_timeout_sim_s,
                )
                failures = [failure for failure in observer.freshness_failures(allow_leased=True)
                            if failure != "wheel_target_nonzero"]
                if terminal_timeout and terminal_timeout_valid:
                    failures = [
                        failure for failure in failures
                        if failure != "watchdog_unsafe_state:episode_timeout"
                    ]
                if (failures or observer.watchdog is None
                        or observer.watchdog.state not in {"leased", "episode_timeout"}
                        or (terminal_timeout and not terminal_timeout_valid)):
                    raise RuntimeError("readiness/watchdog failed during navigation episode: "
                                       + ",".join(failures))
                if policy_mode and (worker is None or worker.poll() is not None):
                    raise RuntimeError("policy worker exited during navigation episode")
                if uses_localization and (nav2_launch is None or nav2_launch.poll() is not None):
                    raise RuntimeError("Nav2 bringup exited during navigation episode")
                if nav2_mode:
                    if any(row[6] == "rejected" for row in observer.nav2_command_rows):
                        raise RuntimeError("Nav2 command adapter rejected an active command")
                    latest_statuses = (
                        observer.nav2_action_status_rows[-1][1]
                        if observer.nav2_action_status_rows else ()
                    )
                    if any(status == 6 for _, status in latest_statuses):
                        raise RuntimeError("Nav2 NavigateToPose action entered ABORTED state")
                    if (observer.nav2_goal_published
                            and not any(status in {1, 2, 3, 4} for _, status in latest_statuses)
                            and now - last_goal > 10.0):
                        raise TimeoutError("Nav2 did not accept the published goal within 10 wall seconds")
                for _, _, v, w, _ in observer.candidate_rows:
                    if v < 0.0 or v > policy_max_linear_mps or abs(w) > policy_max_angular_radps:
                        raise RuntimeError("policy candidate exceeded the benchmark motion envelope")
                for _, v, w in observer.final_rows:
                    if v < 0.0 or v > policy_max_linear_mps or abs(w) > policy_max_angular_radps:
                        raise RuntimeError("supervisor output exceeded the benchmark motion envelope")
                collision_pending = collision_pending or any(
                    row[-1] for row in observer.contact_rows[next_contact_row:]
                )
                next_contact_row = len(observer.contact_rows)
                rows_snapshot = tuple(observer.watchdog_rows[next_watchdog_row:])
                next_watchdog_row = len(observer.watchdog_rows)
                for receipt_wall, raw in rows_snapshot:
                    status = parse_watchdog_status(raw)
                    if status is None:
                        raise RuntimeError("watchdog emitted malformed episode state")
                    fields = {key: value for token in raw.split()[1:] if "=" in token
                              for key, value in (token.split("=", 1),)}
                    try:
                        gt_x, gt_y, gt_yaw = (float(fields[name]) for name in ("x", "y", "yaw"))
                    except (KeyError, ValueError) as exc:
                        raise RuntimeError("watchdog state lacks Gazebo ground-truth pose") from exc
                    odom = next((row for row in reversed(observer.odom_rows)
                                 if abs(row[1] - status.simulation_time_s) <= MAX_AGE_S), None)
                    if odom is None:
                        raise RuntimeError("no synchronized odometry sample for ground-truth episode state")
                    if status.state not in {"leased", "episode_timeout"}:
                        raise RuntimeError("unexpected watchdog state inside a navigation episode")
                    update = episode_monitor.observe(
                        sim_time_s=status.simulation_time_s, x_m=gt_x, y_m=gt_y,
                        linear_mps=odom[5], angular_radps=odom[6],
                        frame_id=goal_coordinate_frame, collision=collision_pending,
                    )
                    if status.state == "episode_timeout":
                        if not watchdog_episode_timeout_is_valid(
                            status, now_wall_s=receipt_wall,
                            expected_boot_id=boot_id, expected_epoch=episode_epoch,
                            expected_process_id=watchdog_process_id,
                            episode_start_sim_s=episode_start_sim_s,
                            timeout_sim_s=episode_timeout_sim_s,
                        ) or update.outcome != "timeout":
                            raise RuntimeError(
                                "downstream episode timeout did not match the measured 120 s contract"
                            )
                        if any(
                            (linear != 0.0 or angular != 0.0)
                            for command_wall, linear, angular in observer.final_rows
                            if command_wall >= status.source_wall_s
                        ):
                            raise RuntimeError(
                                "nonzero final command was observed after downstream episode timeout"
                            )
                    episode_update = update
                    episode_samples.append((
                        receipt_wall, status.simulation_time_s, gt_x, gt_y, gt_yaw,
                        odom[5], odom[6], update.goal_distance_m,
                        update.stopped_hold_sim_s, update.path_length_m, update.outcome or "running",
                    ))
                    collision_pending = False
                    if update.outcome is not None:
                        if update.outcome == "timeout" and status.state != "episode_timeout":
                            raise RuntimeError(
                                "episode monitor reached timeout without downstream timeout latch"
                            )
                        episode_update = update
                        episode_outcome = update.outcome
                        break
                if episode_outcome is not None:
                    break
            else:
                raise TimeoutError("navigation episode exceeded 900 wall seconds before its 120 s simulation timeout")
            if episode_update is None:
                raise RuntimeError("navigation episode ended without an accepted terminal outcome")
            pulse_started_wall = episode_wall_start
        elif localization_loss_qualification:
            localization_fault_result = _qualify_localization_loss(
                observer, executor_thread, supervisor, nav2_launch,
                trace_path=trace_path, output=output, boot_id=boot_id,
                goal_odom=goal_odom, refresh_heartbeat=refresh_external_abort_heartbeat,
            )
        else:
            observe_until = (scheduled_stop_ns / 1e9 if scheduled_stop_ns is not None
                             else time.monotonic() + OBSERVE_S)
            while time.monotonic() < observe_until:
                refresh_external_abort_heartbeat()
                _wait_for_executor(executor_thread)
                now = time.monotonic()
                if scheduled_stop_ns is not None and now >= observe_until:
                    break
                if now - last_goal >= 0.10:
                    observer.publish_goal(*goal_odom)
                    last_goal = now
                observer.publish_zero_candidate()
                failures = observer.freshness_failures(allow_leased=True)
                if failures:
                    raise RuntimeError("readiness lost during zero-only arm window: " + ",".join(failures))
                if observer.watchdog.state != "leased":
                    raise RuntimeError("downstream watchdog did not remain leased after arm")
                if any(v != 0.0 or w != 0.0 for _, v, w in observer.final_rows):
                    raise RuntimeError("nonzero final command observed in zero-only test")
        if is_navigation_pilot and episode_outcome != "pilot_window_elapsed":
            # A genuine earlier terminal condition stops immediately; its trigger
            # is the actual request, not the unused future operator boundary.
            policy_command_deadline_ns = None
        # Correlated stop is sent down the simulator path and the ROS supervisor path.
        stop_kind = ("navigation-" + str(episode_outcome) if navigation_episode
                     else "bounded-stop" if pulse_duration_s > 0.0 else "zero-prearm")
        event_id = f"stagec-{stop_kind}-{os.getpid()}"
        stop_deadline_ns = (policy_command_deadline_ns if policy_command_deadline_ns is not None
                            else scheduled_stop_ns)
        stop_trigger_wall = (stop_deadline_ns / 1e9 if stop_deadline_ns is not None
                             else time.monotonic())
        stop_dispatch_ns = time.monotonic_ns()
        observer.stop_requests.publish(String(data=event_id))
        if ((navigation_episode or exercise_external_abort_guard)
                and not external_abort_trigger.exists()):
            write_json_atomic(external_abort_trigger, {
                "event_id": event_id,
                "reason": episode_outcome or (
                    "policy_command_deadline" if policy_command_deadline_ns is not None else
                    "scheduled_stop" if scheduled_stop_ns is not None else "explicit_stop_request"
                ),
                "clock": "CLOCK_MONOTONIC", "monotonic_ns": time.monotonic_ns(),
                "boot_id": boot_id,
            })
        stop_succeeded, stop_response = _request_gazebo_service(
            STOP_EVENT, "gz.msgs.StringMsg", f"data: {json.dumps(event_id)}", event_id,
            env=env, timeout_ms=1500, boot_id=boot_id,
            trace_path=output / "gazebo_service_calls.jsonl",
            executor_thread=executor_thread,
            refresh_heartbeat=refresh_external_abort_heartbeat,
        )
        if not stop_succeeded or stop_response is None:
            raise RuntimeError("Gazebo did not acknowledge the correlated stop")
        # Keep collecting after an explicit stop until the verifier can observe its
        # full 0.20 s simulation-time dwell. At low Gazebo real-time factors, a short
        # wall-time settle can end before that evidence window exists. This observation
        # allowance does not extend the 0.85 s wall-time stop acceptance limit: the
        # verifier still measures the first stable sample against terminal_trigger_wall.
        stop_observation_window_s = (
            5.0 if pulse_duration_s > 0.0 or navigation_episode else 0.35
        )
        settle_until = time.monotonic() + stop_observation_window_s
        while time.monotonic() < settle_until:
            refresh_external_abort_heartbeat()
            _wait_for_executor(executor_thread)
            if any(v != 0.0 or w != 0.0 for wall, v, w in observer.final_rows
                   if wall >= stop_trigger_wall):
                raise RuntimeError("nonzero final command observed after stop trigger")
        if external_abort is not None:
            try:
                external_abort_returncode = external_abort.wait(timeout=3.0)
            except subprocess.TimeoutExpired as exc:
                raise RuntimeError("independent Gazebo abort missed its bounded deadline") from exc
            if external_abort_returncode != 0:
                raise RuntimeError("independent Gazebo abort failed; inspect independent_abort.log")
        else:
            external_abort_returncode = None
        worker_cleanup_returncode = None
        if worker is not None and worker.poll() is None:
            cleanup = _stop_process_group(worker, output / "worker.cleanup.json")
            worker_cleanup_returncode = worker.returncode
            if worker.poll() is None:
                raise RuntimeError("policy worker remained live after stop-latched shutdown")
        elif worker is not None:
            worker_cleanup_returncode = worker.returncode
        # Freeze callback-owned trace lists before constructing cross-list summaries.
        # Without this boundary the background ROS executor can append a new status
        # between building  and pairing it with .
        shutdown_complete = executor.shutdown(timeout_sec=2.0)
        executor_thread.join(timeout=2.0)
        if not shutdown_complete or executor_thread.is_alive():
            raise RuntimeError("readiness executor did not stop cleanly before evidence snapshot")
        executor = None
        executor_thread = None
        statuses = [parse_watchdog_status(raw) for _, raw in observer.watchdog_rows]
        ground = []
        for (wall, raw), item in zip(observer.watchdog_rows, statuses, strict=True):
            if item is None:
                continue
            fields = {key: value for token in raw.split()[1:] if "=" in token
                      for key, value in (token.split("=", 1),)}
            try:
                ground.append({
                    "wall": wall, "state": item.state, "epoch": item.epoch,
                    "source_wall_s": item.source_wall_s,
                    "wheel_targets_zero": item.wheel_targets_zero,
                    "sim_time_s": item.simulation_time_s,
                    "x": float(fields["x"]), "y": float(fields["y"]),
                    "yaw": float(fields["yaw"]),
                })
            except (KeyError, ValueError):
                raise RuntimeError("watchdog status lacks valid Gazebo ground-truth pose")
        if not any(item["state"] == "emergency_stop" for item in ground):
            raise RuntimeError("downstream stop latch was not observed")
        _write_csv(output / "gazebo_trajectory.csv",
                   ("receipt_wall", "source_wall", "sim_time_s", "epoch", "state",
                    "wheel_targets_zero", "x", "y", "yaw"), [
                       (row["wall"], row["source_wall_s"], row["sim_time_s"], row["epoch"],
                        row["state"], row["wheel_targets_zero"], row["x"], row["y"], row["yaw"])
                       for row in ground
                   ])
        watchdog_trace_rows = [json.loads(line) for line in
                               (output / "watchdog.jsonl").read_text().splitlines()
                               if line.strip()]
        if policy_command_deadline_ns is not None:
            supervisor_events = [json.loads(line) for line in trace_path.read_text().splitlines()
                                 if line.strip()]
            accepted = [row for row in supervisor_events
                        if row.get("event") == "scheduled_stop_accepted"
                        and row.get("deadline_ns") == policy_command_deadline_ns
                        and row.get("boot_id") == boot_id and row.get("pid") == supervisor.pid]
            latched = [row for row in supervisor_events
                       if row.get("event") == "scheduled_stop_latched"
                       and row.get("deadline_ns") == policy_command_deadline_ns
                       and row.get("boot_id") == boot_id and row.get("pid") == supervisor.pid]
            if (len(accepted) != 1 or len(latched) != 1
                    or accepted[0]["monotonic_ns"] >= policy_command_deadline_ns
                    or not 0 <= latched[0]["monotonic_ns"] - policy_command_deadline_ns <= 850_000_000):
                raise RuntimeError("policy deadline lacks one timely supervisor acceptance and latch")
            if any(row.get("event") == "cmd_vel_publish_call"
                   and row.get("monotonic_ns", 0) >= policy_command_deadline_ns
                   and (row.get("linear_x") or row.get("angular_z"))
                   for row in supervisor_events):
                raise RuntimeError("supervisor published a nonzero command after the policy deadline")
            returned_sequences = {
                row.get("sequence") for row in supervisor_events
                if row.get("event") == "cmd_vel_publish_return"
            }
            if not any(row.get("event") == "cmd_vel_publish_call"
                       and row.get("monotonic_ns", 0) >= latched[0]["monotonic_ns"]
                       and not row.get("linear_x") and not row.get("angular_z")
                       and row.get("sequence") in returned_sequences
                       for row in supervisor_events):
                raise RuntimeError("policy deadline did not produce a returned zero command")
        if scheduled_stop_ns is not None:
            schedule_proof = json.loads((output / "scheduled_stop.json").read_text(encoding="utf-8"))
            supervisor_events = [json.loads(line) for line in trace_path.read_text().splitlines()
                                 if line.strip()]
            for event in ("scheduled_stop_accepted", "scheduled_stop_latched"):
                supervisor_matches = [
                    row for row in supervisor_events if row["event"] == event
                    and row.get("deadline_ns") == scheduled_stop_ns
                    and row["boot_id"] == boot_id and row["pid"] == schedule_proof["supervisor_pid"]
                ]
                downstream_matches = [
                    row for row in watchdog_trace_rows if row["event"] == event
                    and row["state"] == str(scheduled_stop_ns) and row["boot_id"] == boot_id
                    and row["pid"] == schedule_proof["watchdog_pid"]
                    and row["epoch"] == schedule_proof["epoch"]
                ]
                if len(supervisor_matches) != 1 or len(downstream_matches) != 1:
                    raise RuntimeError(f"scheduled stop lacks correlated {event} from both owners")
                stamps = [row["monotonic_ns"] for row in supervisor_matches + downstream_matches]
                if event == "scheduled_stop_accepted" and max(stamps) >= scheduled_stop_ns:
                    raise RuntimeError("scheduled stop acceptance arrived after the cutoff")
                if event == "scheduled_stop_latched" and (
                    min(stamps) < scheduled_stop_ns or max(stamps) - scheduled_stop_ns > 850_000_000
                ):
                    raise RuntimeError("scheduled stop latch outside the stopping window")
            if any(row["event"] == "cmd_vel_publish_call" and row["monotonic_ns"] >= scheduled_stop_ns
                   and (row["linear_x"] or row["angular_z"]) for row in supervisor_events):
                raise RuntimeError("supervisor published a nonzero command after the scheduled stop")
        external_estop_events = [row for row in watchdog_trace_rows
                                 if row.get("event") == "estop_request"]
        terminal_trigger_wall = stop_trigger_wall
        terminal_trigger_source = (
            "policy_command_deadline" if policy_command_deadline_ns is not None else
            "scheduled_stop_deadline" if scheduled_stop_ns is not None else "explicit_stop_request"
        )
        terminal_timeout_event = None
        if navigation_episode and episode_outcome == "timeout":
            timeout_events = [
                row for row in watchdog_trace_rows
                if row.get("event") == "episode_timeout"
            ]
            if len(timeout_events) != 1:
                raise RuntimeError("expected one correlated downstream episode-timeout event")
            terminal_timeout_event = timeout_events[0]
            terminal_trigger_wall = benchmark_timeout_wall_s_from_event(
                terminal_timeout_event,
                expected_boot_id=boot_id, expected_epoch=episode_epoch,
                expected_process_id=watchdog_process_id,
                episode_start_sim_s=episode_start_sim_s,
                timeout_sim_s=episode_timeout_sim_s,
            )
            terminal_trigger_source = "watchdog_episode_timeout"
        if (pulse_duration_s > 0.0 or navigation_episode or exercise_external_abort_guard) and not external_estop_events:
            raise RuntimeError("independent Gazebo emergency-stop request was not observed by the watchdog")
        lifecycle_rows = [json.loads(line) for line in
                          (output / "watchdog_lifecycle.jsonl").read_text().splitlines()
                          if line.strip()]
        ready_rows = [row for row in lifecycle_rows if row.get("event") == "diagnostic_ready"]
        if (len(ready_rows) != 1 or ready_rows[0].get("configured") is not True
                or ready_rows[0].get("navigation_qualification") is not (not benchmark_navigation)
                or ready_rows[0].get("benchmark_navigation") is not benchmark_navigation
                or ready_rows[0].get("motion_qualification") is not False
                or ready_rows[0].get("boot_id") != boot_id):
            raise RuntimeError("loaded watchdog mode or boot identity did not match the approved validation mode")
        if (pulse_duration_s == 0.0 and not navigation_episode and
                any(not item["wheel_targets_zero"] for item in ground)):
            raise RuntimeError("Gazebo wheel target became nonzero in zero-only test")
        if pulse_duration_s > 0.0 or navigation_episode:
            if not downstream_zero_latches_by_deadline(
                [
                    (item["source_wall_s"], item["wheel_targets_zero"])
                    for item in ground
                ],
                trigger_wall_s=terminal_trigger_wall,
                max_latency_s=STOP_TIME,
            ):
                raise RuntimeError(
                    "Gazebo wheel target did not latch zero within the unchanged "
                    f"{STOP_TIME:.2f} s stop limit or reactivated afterward"
                )
        start = ground[0]
        max_ground_drift = max(
            math.hypot(item["x"] - start["x"], item["y"] - start["y"])
            for item in ground
        )
        max_ground_yaw = max(abs(item["yaw"] - start["yaw"]) for item in ground)
        stop_metrics = None
        if pulse_duration_s > 0.0 or navigation_episode:
            truth_rows = [(
                row["sim_time_s"], row["source_wall_s"], row["x"], row["y"],
                row["state"], row["wheel_targets_zero"], row["yaw"],
            ) for row in ground]
            odom_rows = [(
                row[1], row[0], row[2], row[3], row[5], row[4], row[6],
            ) for row in observer.odom_rows]
            stop_metrics = verify_stopping(
                truth_rows, odom_rows, terminal_trigger_wall,
                require_pre_fault_motion=not navigation_episode,
            )
            if navigation_episode and max(
                stop_metrics["stop_gazebo_wall_s"], stop_metrics["stop_odom_wall_s"]
            ) > STOP_TIME:
                raise RuntimeError(
                    f"navigation terminal stop exceeded the unchanged {STOP_TIME:.2f} s limit"
                )
            if pulse_duration_s > 0.0 and (
                max_ground_drift > (0.14 if qualify_motion_envelope else 0.09)
                or max_ground_yaw > (0.30 if qualify_motion_envelope else 0.12)
        ):
                raise RuntimeError("navigation qualification envelope exceeded")
        elif max_ground_drift > 0.001 or max_ground_yaw > 0.002:
            raise RuntimeError("Gazebo ground truth changed during zero-only qualification")
        nonzero_final_commands_after_terminal = sum(
            v != 0.0 or w != 0.0 for wall, v, w in observer.final_rows
            if wall >= terminal_trigger_wall
        )
        if (pulse_duration_s > 0.0 or navigation_episode) and nonzero_final_commands_after_terminal:
            raise RuntimeError("nonzero final command was observed after the terminal trigger")
        if terminal_command_drain is not None:
            from robot_aplus_rl.terminal_command_window import verify_terminal_drain
            terminal_supervisor_events = read_complete_policy_trace(trace_path)
            accepted = [row for row in terminal_supervisor_events
                        if row.get("event") == "scheduled_simulation_stop_accepted"]
            if (len(accepted) != 1 or accepted[0].get("pid") != supervisor.pid
                    or accepted[0].get("boot_id") != boot_id
                    or accepted[0].get("simulation_deadline_ns")
                       != terminal_command_drain["command_cutoff_sim_ns"]):
                raise RuntimeError("terminal drain lacks its unique owner acceptance trace")
            confirmed_events = [row for row in terminal_supervisor_events
                                if row.get("event") == "terminal_cutoff_confirmed"]
            if (len(confirmed_events) != 1 or confirmed_events[0].get("pid") != supervisor.pid
                    or confirmed_events[0].get("boot_id") != boot_id
                    or confirmed_events[0].get("simulation_deadline_ns")
                       != terminal_command_drain["command_cutoff_sim_ns"]
                    or confirmed_events[0].get("epoch")
                       != terminal_command_drain["supervisor_clock_epoch"]):
                raise RuntimeError("terminal cutoff confirmation trace is missing or inconsistent")
            if any(row.get("event") == "cmd_vel_publish_call"
                   and (row.get("linear_x") or row.get("angular_z"))
                   and row["monotonic_ns"] <= confirmed_events[0]["monotonic_ns"]
                   for row in terminal_supervisor_events):
                raise RuntimeError("motion publication preceded terminal cutoff confirmation")
            if episode_outcome == "timeout":
                proof = verify_terminal_drain(
                    terminal_command_drain, terminal_supervisor_events,
                    watchdog_trace_rows, ground, observer.clock_rows)
                guard_wall = proof["latched_monotonic_ns"] / 1_000_000_000
                proof["stop_metrics_from_guard_latch"] = verify_stopping(
                    truth_rows, odom_rows, guard_wall, require_pre_fault_motion=False)
                proof["pre_latch_odometry_motion_observed"] = any(
                    guard_wall - 0.15 <= row[1] <= guard_wall
                    and (abs(row[4]) >= 0.005 or abs(row[6]) >= 0.015)
                    for row in odom_rows)
                terminal_command_drain["verification"] = proof
                receipt_writer.submit(output / "terminal_command_drain_verification.json", proof)
            else:
                terminal_command_drain["verification"] = {
                    "result": "NOT_APPLICABLE_EARLIER_OUTCOME",
                    "outcome": episode_outcome,
                }
        if terminal_drain_zero_only and (
            max_ground_drift > 0.001 or max_ground_yaw > 0.002
            or any(not item["wheel_targets_zero"] for item in ground)
            or any(v != 0.0 or w != 0.0 for _, v, w in observer.final_rows)
        ):
            raise RuntimeError("terminal-drain zero qualification observed motion or a nonzero command")
        if observer.odom_pose is None or observer.odom_velocity is None:
            raise RuntimeError("odometry unavailable after stop")
        if (pulse_duration_s == 0.0 and not navigation_episode and
                (math.hypot(observer.odom_pose[0], observer.odom_pose[1]) > 0.01
                 or abs(observer.odom_pose[2]) > 0.02)):
            raise RuntimeError("odometry pose changed during zero-only qualification")
        if (pulse_duration_s == 0.0 and not navigation_episode
                and max(abs(v) for v in observer.odom_velocity) > 0.003):
            raise RuntimeError("odometry velocity nonzero during zero-only qualification")
        initial_goal_distance = math.hypot(
            ground[0]["x"] - scenario["goal_pose"]["x"],
            ground[0]["y"] - scenario["goal_pose"]["y"],
        )
        final_goal_distance = math.hypot(
            ground[-1]["x"] - scenario["goal_pose"]["x"],
            ground[-1]["y"] - scenario["goal_pose"]["y"],
        )
        _write_csv(output / "contact_events.csv",
                   ("receipt_monotonic_s", "topic", "pair_index", "collision_a",
                    "collision_b", "unexpected_robot_contact"), observer.contact_rows)
        _write_csv(output / "episode_trajectory.csv",
                   ("receipt_monotonic_s", "simulation_time_s", "gt_x_m", "gt_y_m",
                    "gt_yaw_rad", "odom_linear_mps", "odom_angular_radps",
                    "goal_distance_m", "goal_hold_sim_s", "path_length_m", "outcome"),
                   episode_samples)
        result.update({
            "result": "PASS",
            "amcl_goal_assistance_enabled": amcl_goal_assistance_enabled,
            "localization_loss_qualification": (localization_fault_result if localization_loss_qualification else None),
            "localization_information_contract": (
                "AMCL map-assisted localization, fixed map goal, unchanged neural checkpoint; ground truth evaluation only"
                if amcl_goal_assistance_enabled else "wheel odometry with initial-frame goal; Nav2 localization separate"
            ),
            "navigation_pilot": ({
                "maximum_window_wall_s": navigation_pilot_window_s,
                "deadline_ns": navigation_pilot_deadline_ns,
                "arm_ack_monotonic_ns": supervisor_arm_ack_ns,
                "included_in_benchmark": False,
                "outcome": episode_outcome,
            } if is_navigation_pilot else None),
            "motion_envelope_qualification": ({
                "duration_wall_s": pulse_duration_s,
                "candidate_linear_mps": pulse_linear_mps,
                "candidate_angular_radps": pulse_angular_radps,
                "spatial_bound_m": 0.14, "yaw_bound_rad": 0.30,
                "stop_limit_wall_s": 0.85,
                "included_in_benchmark": False,
            } if qualify_motion_envelope else None),
            "navigation_method": (
                "Nav2 Jazzy / MPPI / NavFn" if nav2_mode else
                algorithm.upper() if policy_mode else "zero-only or bounded-command fixture"
            ),
            "nav2_runtime": nav2_runtime,
            "nav2_action_status_sample_count": len(observer.nav2_action_status_rows),
            "nav2_command_input_count": observer.nav2_command_sequence,
            "nav2_command_deferred_count": sum(row[6] == "deferred" for row in observer.nav2_command_rows),
            "nav2_goal_authorization": {
                "supervisor_armed": supervisor_arm_succeeded,
                "downstream_armed": gazebo_arm_succeeded,
                "fresh_post_arm_inputs": post_arm_ready_wall is not None,
                "authorized_wall": observer.nav2_goal_authorized_wall,
                "goal_published": observer.nav2_goal_published,
                "pre_authorization_command_count": sum(
                    row[7] == "safety_authorization_incomplete"
                    for row in observer.nav2_command_rows
                ),
                "goal_rows_before_arm": 0 if supervisor_arm_succeeded else len(observer.goal_rows),
            } if nav2_mode else None,
            "nav2_command_rejected_count": sum(
                row[6] == "rejected" for row in observer.nav2_command_rows
            ),
            "terminal_command_drain": terminal_command_drain,
            "episode": ({
                "outcome": episode_outcome,
                "start_sim_time_s": episode_start_sim_s,
                "elapsed_sim_s": episode_update.elapsed_sim_s,
                "goal_distance_m": episode_update.goal_distance_m,
                "time_to_goal_sim_s": (episode_update.elapsed_sim_s
                                        if episode_outcome == "success" else None),
                "path_length_m": episode_update.path_length_m,
                "goal_tolerance_m": 0.25,
                "goal_hold_sim_s": 1.0,
                "timeout_sim_s": episode_timeout_sim_s,
                "wall_elapsed_s": time.monotonic() - episode_wall_start,
                "contact_sensor_topics": contact_topics,
                "contact_endpoint_verification": contact_endpoint_rows,
                "contact_callback_counts": dict(observer.contact_message_counts),
                "contact_pair_rows": len(observer.contact_rows),
            } if navigation_episode else None),
            "contact_sensor_topics": contact_topics,
            "contact_endpoint_verification": contact_endpoint_rows,
            "contact_callback_counts": dict(observer.contact_message_counts),
            "contact_pair_rows": len(observer.contact_rows),
            "phase": ("stage_c_terminal_drain_zero_qualification" if terminal_drain_zero_only else
                      "stage_c_validation_world_navigation_episode" if navigation_episode else
                       "stage_c_validation_world_bounded_stop" if pulse_duration_s > 0.0 else
                       "stage_c_validation_world_abort_guard_zero_only" if exercise_external_abort_guard else
                       "stage_c_validation_world_policy_smoke" if policy_mode else
                       "stage_c_validation_world_zero_only_prearm"),
            "watchdog_mode": (
                "benchmark_navigation" if benchmark_navigation else "navigation_qualification"
            ),
            "policy": ({
                "algorithm": algorithm,
                "checkpoint": str(checkpoint),
                "checkpoint_sha256": expected_sha256,
                "qualification_caps": {
                    "linear_mps": policy_max_linear_mps,
                    "angular_radps": policy_max_angular_radps,
                },
                "worker_identity": worker_identity,
                "worker_preload": ({
                    "started_wall_s": worker_preload_started_wall,
                    "ready_wall_s": worker_ready_wall,
                    "elapsed_wall_s": (
                        worker_ready_wall - worker_preload_started_wall
                        if worker_ready_wall is not None and worker_preload_started_wall is not None
                        else None
                    ),
                    "world_started_after_load": (
                        world_launch_started_wall is not None and worker_ready_wall is not None
                        and world_launch_started_wall >= worker_ready_wall
                    ),
                    "prelaunch_candidate_count": len(prelaunch_candidates),
                    "prelaunch_nonzero_candidate_count": sum(
                        v != 0.0 or w != 0.0
                        for _, _, v, w, _ in prelaunch_candidates
                    ),
                } if policy_mode else None),
                "worker_cleanup_returncode": worker_cleanup_returncode,
                "worker_trace": str(worker_trace_path),
                "prearm_applied_nonzero_candidate": policy_prearm_inference,
            } if policy_mode else None),
            "controlled_policy_pilot": ({
                "window_wall_s": policy_pilot_window_s,
                "maximum_window_wall_s": 2.5,
                "included_in_benchmark": False,
                "original_policy_smoke_max_s": 0.8,
                "original_synthetic_pulse_max_s": 0.5,
            } if is_policy_pilot else None),
            "motion_pulse": {"duration_s": pulse_duration_s,
                              "linear_mps": pulse_linear_mps,
                              "angular_radps": pulse_angular_radps,
                              "started_wall": pulse_started_wall,
                              "policy_deadline_started_ns": policy_deadline_started_ns,
                              "policy_command_deadline_ns": policy_command_deadline_ns,
                              "policy_deadline_ack_ns": policy_deadline_ack_ns,
                              "scheduled_stop_ns": scheduled_stop_ns,
                              "stop_dispatch_ns": stop_dispatch_ns,
                              "stop_trigger_wall": stop_trigger_wall,
                              "terminal_trigger_wall": terminal_trigger_wall,
                              "terminal_trigger_source": terminal_trigger_source},
            "episode_timeout_event": terminal_timeout_event,
            "nonzero_final_commands_after_terminal": nonzero_final_commands_after_terminal,
            "stop_metrics": stop_metrics,
            "external_abort": {"pid": external_abort.pid if external_abort else None,
                                "identity": external_abort_identity,
                                "started_wall": external_abort_started_wall,
                                "returncode": external_abort_returncode,
                                "watchdog_estop_request_events": external_estop_events},
            "scenario_id": scenario_id,
            "benchmark_plan_sha256": benchmark_plan_sha256,
            "benchmark_entry_id": benchmark_entry_id,
            "manifest_sha256": hashlib.sha256(manifest_path.read_bytes()).hexdigest(),
            "world_sha256": scenario["world_sha256"],
            "qualification_scan_hz": qualification_scan_hz,
            "start_pose_world": scenario["start_pose"],
            "goal_pose_world": scenario["goal_pose"],
            "goal_pose_odom": goal_odom,
            "initial_goal_distance_m": initial_goal_distance,
            "final_goal_distance_m": final_goal_distance,
            "goal_tolerance_m": 0.25,
            "goal_reached": episode_outcome == "success" if navigation_episode else False,
            "goal_completion_status": (episode_outcome if navigation_episode else
                "NOT EVALUATED; this bounded smoke does not run the 1.0 s goal-hold monitor"),
            "ros_domain_id": int(env["ROS_DOMAIN_ID"]),
            "gz_partition": env["GZ_PARTITION"],
            "supervisor_process": process_identity_snapshot(supervisor.pid),
            "supervisor_owner": identity,
            "ros_final_publishers": _endpoint_rows(observer, "/cmd_vel"),
            "ros_candidate_publishers_after_worker_stop": _endpoint_rows(observer, "/cmd_vel_policy"),
            "verified_candidate_endpoint": candidate_endpoint_verified,
            "ros_final_bridge_subscribers": [{
                "node": item.node_name, "gid": bytes(item.endpoint_gid).hex(),
                "type": item.topic_type,
            } for item in bridge],
            "downstream_abort_probe": {"wall": abort_probe_start, "available": True,
                                        "already_latched": False},
            "arm": {"pre_arm_fresh_input_wall": pre_arm_ready_wall,
                    "supervisor_started_wall": arm_started,
                    "gazebo_started_wall": gazebo_arm_started,
                    "post_arm_fresh_input_wall": post_arm_ready_wall,
                    "supervisor_accepted": True, "gazebo_accepted": True,
                    "epoch": observer.watchdog.epoch},
            "explicit_stop_event": event_id,
            "max_watchdog_status_source_age_observed_ms": max(
                [(wall - item.source_wall_s) * 1000.0
                 for (wall, _), item in zip(observer.watchdog_rows, statuses, strict=True)
                 if item is not None] or [0.0]
            ),
            "final_command_count": len(observer.final_rows),
            "candidate_count": len(observer.candidate_rows),
            "nonzero_final_command_count": sum(
                v != 0.0 or w != 0.0 for _, v, w in observer.final_rows
            ),
            "nonzero_final_commands_after_stop": sum(
                v != 0.0 or w != 0.0 for wall, v, w in observer.final_rows
                if wall >= stop_trigger_wall
            ),
            "max_ground_truth_drift_m": max_ground_drift,
            "max_ground_truth_yaw_change_rad": max_ground_yaw,
            "final_odometry_pose": observer.odom_pose,
            "final_odometry_velocity": observer.odom_velocity,
            "watchdog_configuration_trace": str(output / "watchdog_lifecycle.jsonl"),
            "watchdog_trace": str(output / "watchdog.jsonl"),
            "supervisor_trace": str(trace_path),
        })
        return result
    except BaseException as exc:
        result["result"] = "FAIL"
        result["reason"] = repr(exc)
        failure_wall = time.monotonic()
        failure_event_id = f"stagec-failure-{os.getpid()}-{time.monotonic_ns()}"
        result["failure_event"] = {
            "event_id": failure_event_id,
            "clock": "CLOCK_MONOTONIC",
            "monotonic_ns": time.monotonic_ns(),
            "wall_s": failure_wall,
            "boot_id": boot_id,
            "pid": os.getpid(),
            "reason": repr(exc),
            "readiness_evaluation": (
                getattr(observer, "last_freshness_evaluation", None)
                if observer is not None else None
            ),
            "supervisor_armed": supervisor_arm_succeeded,
            "downstream_armed": gazebo_arm_succeeded,
            "simulation_time_s": observer.clock_sim if observer is not None else None,
        }
        try:
            (output / "failure_event.json").write_text(
                json.dumps(result["failure_event"], indent=2), encoding="utf-8"
            )
        except OSError:
            pass
        if (external_abort is not None and external_abort.poll() is None
                and external_abort_trigger is not None and (supervisor_arm_succeeded or gazebo_arm_succeeded)):
            try:
                if external_abort_trigger.exists():
                    result["failure_event"]["independent_abort_trigger_written"] = False
                    result["failure_event"]["independent_abort_trigger_preexisted"] = True
                else:
                    write_json_atomic(external_abort_trigger, {
                        "event_id": failure_event_id,
                        "reason": "stage_c_runner_exception",
                        "clock": "CLOCK_MONOTONIC",
                        "monotonic_ns": result["failure_event"]["monotonic_ns"],
                        "boot_id": boot_id,
                        "pid": os.getpid(),
                    })
                    result["failure_event"]["independent_abort_trigger_written"] = True
            except (OSError, ValueError) as trigger_error:
                result["failure_event"]["independent_abort_trigger_error"] = repr(trigger_error)
        result["phase"] = ("stage_c_validation_world_navigation_episode" if navigation_episode else
                           "stage_c_validation_world_bounded_stop" if pulse_duration_s > 0.0 else
                           "stage_c_validation_world_abort_guard_zero_only" if exercise_external_abort_guard else
                           "stage_c_validation_world_policy_smoke" if policy_mode else
                           "stage_c_validation_world_zero_only_prearm")
        if observer is not None:
            result["observer_counts"] = {
                "clock": observer.clock_count, "clock_rewinds": observer.clock_rewinds,
                "scan": observer.scan_count, "scan_invalid": observer.scan_invalid,
                "odom": observer.odom_count, "tf": observer.tf_count,
                "watchdog": len(observer.watchdog_rows),
                "watchdog_status": observer.watchdog_raw,
                "nav2_commands": observer.nav2_command_sequence,
                "nav2_command_rejections": sum(
                    row[6] == "rejected" for row in observer.nav2_command_rows
                ),
                "freshness_failures": observer.freshness_failures(),
                "ros_clock_publishers": len(observer.get_publishers_info_by_topic("/clock")),
            }
        raise
    finally:
        artifact_failure = None
        nav2_cleanup_failure = None
        if (result.get("result") != "PASS" and
                (supervisor_arm_succeeded or gazebo_arm_succeeded) and env is not None):
            stop_log = (output / "exception_path_emergency_stop.log").open("w", encoding="utf-8")
            stop_started_wall = time.monotonic()
            stop_started_ns = time.monotonic_ns()
            try:
                stop_result = subprocess.run(
                    ["gz", "service", "-s", ESTOP, "--reqtype", "gz.msgs.Boolean",
                     "--reptype", "gz.msgs.Boolean", "--timeout", "1500",
                     "--req", "data: true"], env=env, text=True,
                    stdout=stop_log, stderr=subprocess.STDOUT, timeout=2.5, check=False,
                )
                (output / "exception_path_emergency_stop.json").write_text(
                    json.dumps({
                        "attempted": True, "returncode": stop_result.returncode,
                        "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
                        "pid": os.getpid(), "event_id": failure_event_id,
                        "started_monotonic_ns": stop_started_ns,
                        "started_wall_s": stop_started_wall,
                        "completed_monotonic_ns": time.monotonic_ns(),
                        "completed_wall_s": time.monotonic(),
                    }, indent=2),
                    encoding="utf-8",
                )
            except Exception as exc:
                (output / "exception_path_emergency_stop.json").write_text(
                    json.dumps({
                        "attempted": True, "error": repr(exc),
                        "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
                        "pid": os.getpid(), "event_id": failure_event_id,
                        "started_monotonic_ns": stop_started_ns,
                        "started_wall_s": stop_started_wall,
                        "completed_monotonic_ns": time.monotonic_ns(),
                        "completed_wall_s": time.monotonic(),
                    }, indent=2), encoding="utf-8"
                )
            finally:
                stop_log.close()
            if observer is not None:
                if executor_thread is not None and executor_thread.is_alive():
                    observation_deadline = (
                        failure_wall + 0.85 if failure_wall is not None
                        else time.monotonic() + 0.85
                    )
                    while time.monotonic() < observation_deadline:
                        time.sleep(0.02)
                watchdog_status = observer.watchdog
                result["failure_artifact_status"] = write_failure_observation_artifacts(
                    output,
                    event_id=failure_event_id,
                    boot_id=boot_id,
                    failure_wall_s=failure_wall,
                    executor_thread_alive=(
                        executor_thread is not None and executor_thread.is_alive()
                    ),
                    odometry_rows=observer.odom_rows,
                    final_command_rows=observer.final_rows,
                    watchdog_rows=observer.watchdog_rows,
                    latest_odometry_velocity=observer.odom_velocity,
                    latest_odometry_pose=observer.odom_pose,
                    latest_watchdog_state=watchdog_status.state if watchdog_status else None,
                    latest_watchdog_wheel_targets_zero=(
                        watchdog_status.wheel_targets_zero if watchdog_status else None
                    ),
                    latest_watchdog_source_wall_s=(
                        watchdog_status.source_wall_s if watchdog_status else None
                    ),
                    latest_simulation_time_s=observer.clock_sim,
                )
        if arm_client_process is not None and arm_client_process.poll() is None:
            try:
                _stop_process_group(
                    arm_client_process, output / "gazebo_arm_client.cleanup.json"
                )
            except Exception as exc:
                (output / "gazebo_arm_client.cleanup.error.txt").write_text(
                    repr(exc), encoding="utf-8"
                )
        if arm_client_log is not None:
            arm_client_log.close()
        if worker is not None and worker.poll() is None:
            try:
                _stop_process_group(worker, output / "worker.cleanup.json")
            except Exception as exc:
                (output / "worker.cleanup.error.txt").write_text(repr(exc), encoding="utf-8")
        if worker_log is not None:
            worker_log.close()
        if executor is not None:
            try:
                executor.shutdown(timeout_sec=2.0)
            except Exception as exc:
                (output / "observer_executor_shutdown.error.txt").write_text(
                    repr(exc), encoding="utf-8"
                )
        if executor_thread is not None:
            executor_thread.join(timeout=2.0)
            if executor_thread.is_alive():
                (output / "observer_executor_shutdown.error.txt").write_text(
                    "readiness executor thread did not stop within 2 seconds", encoding="utf-8"
                )
        if observer is not None:
            try:
                _write_csv(output / "contact_events.csv",
                           ("receipt_monotonic_s", "topic", "pair_index", "collision_a",
                            "collision_b", "unexpected_robot_contact"), observer.contact_rows)
                _write_csv(output / "episode_trajectory.csv",
                           ("receipt_monotonic_s", "simulation_time_s", "gt_x_m", "gt_y_m",
                            "gt_yaw_rad", "odom_linear_mps", "odom_angular_radps",
                            "goal_distance_m", "goal_hold_sim_s", "path_length_m", "outcome"),
                           episode_samples)
                _write_csv(output / "clock_samples.csv",
                           ("receipt_wall", "simulation_time_s"), observer.clock_rows)
                _write_csv(output / "scan_samples.csv",
                           ("receipt_wall", "scan_sim_time_s", "ray_count"), observer.scan_rows)
                _write_csv(
                    output / "gazebo_scan_samples.csv",
                    ("receipt_wall", "scan_sim_time_s", "frame_id", "ray_count"),
                    gazebo_scan_rows,
                )
                (output / "gazebo_lidar_endpoints.json").write_text(
                    json.dumps(gazebo_lidar_endpoint_rows, indent=2), encoding="utf-8",
                )
                if observer.scan_messages:
                    first_scan = observer.scan_messages[0][2]
                    scan_header = ("receipt_wall", "scan_sim_time_s", "frame_id",
                                   "angle_min", "angle_increment", "range_min", "range_max",
                                   *(f"range_{index:03d}" for index in range(len(first_scan.ranges)))
                                   )
                    _write_csv(output / "laser_scan_samples.csv", scan_header, [
                        (wall, sim, message.header.frame_id, message.angle_min,
                         message.angle_increment, message.range_min, message.range_max,
                         *message.ranges)
                        for wall, sim, message in observer.scan_messages
                    ])
                _write_csv(output / "goal_samples.csv",
                           ("receipt_wall", "goal_sim_time_s", "frame_id", "x", "y"),
                           observer.goal_rows)
                _write_csv(output / "safety_goal_samples.csv",
                           ("receipt_wall", "goal_sim_time_s", "x_odom", "y_odom"),
                           observer.safety_goal_rows)
                if result.get("result") == "PASS" or not (output / "odometry_samples.csv").exists():
                    _write_csv(output / "odometry_samples.csv",
                               ("receipt_wall", "odometry_sim_time_s", "x", "y", "yaw",
                                "linear_mps", "angular_radps"), observer.odom_rows)
                _write_csv(output / "tf_samples.csv",
                           ("receipt_wall", "tf_sim_time_s"), observer.tf_rows)
                _write_csv(output / "tf_pair_samples.csv",
                           ("receipt_wall", "parent_frame", "child_frame",
                            "transform_sim_time_s", "clock_sim_time_s",
                            "clock_minus_transform_s"), observer.tf_pair_rows)
                if result.get("result") == "PASS" or not (output / "final_commands.csv").exists():
                    _write_csv(output / "final_commands.csv",
                               ("receipt_wall", "linear_x", "angular_z"), observer.final_rows)
                _write_csv(output / "policy_candidates.csv",
                           ("receipt_wall", "created_monotonic_s", "linear_x", "angular_z",
                            "created_monotonic_ns"), observer.candidate_rows)
                _write_csv(output / "nav2_commands.csv",
                           ("receipt_monotonic_s", "sequence", "source_sim_ns",
                            "current_sim_s", "linear_x", "angular_z", "decision", "reason"),
                           observer.nav2_command_rows)
                (output / "nav2_action_status.jsonl").write_text(
                    "".join(json.dumps({"receipt_monotonic_s": wall, "statuses": statuses})
                           + "\n" for wall, statuses in observer.nav2_action_status_rows),
                    encoding="utf-8",
                )
                if result.get("result") == "PASS" or not (output / "watchdog_status.csv").exists():
                    _write_csv(output / "watchdog_status.csv",
                               ("receipt_wall", "status"), observer.watchdog_rows)
                _write_csv(output / "readiness_timeline.csv",
                           ("monotonic_wall_s", "phase", "clock_sim_s", "scan_sim_s",
                            "odom_sim_s", "latest_tf_stamp_diagnostic_s", "watchdog_source_wall_s",
                            "watchdog_sim_s", "watchdog_source_age_ms",
                            "clock_minus_watchdog_sim_s", "failures"),
                           observer.readiness_rows)
                _write_csv(output / "odometry_final.csv",
                           ("sim_time_s", "receipt_wall", "x", "y", "yaw", "linear_mps", "angular_radps"),
                           [(observer.odom_sim, time.monotonic(), *(observer.odom_pose or (None, None, None)),
                             *(observer.odom_velocity or (None, None)))])
            except Exception as exc:
                result["artifact_finalization_error"] = repr(exc)
                if result["result"] == "PASS":
                    artifact_failure = exc
                    result["result"] = "FAIL"
                    result["reason"] = "required evidence export failed"
            observer.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if external_abort is not None and external_abort.poll() is None:
            try:
                _stop_process_group(external_abort, output / "independent_abort.cleanup.json")
            except Exception as exc:
                (output / "independent_abort.cleanup.error.txt").write_text(repr(exc), encoding="utf-8")
        if external_abort_log is not None:
            external_abort_log.close()
        if nav2_launch is not None and nav2_launch.poll() is None:
            try:
                _stop_process_group(nav2_launch, output / "nav2.cleanup.json", launch_owner_only=True)
            except Exception as exc:
                (output / "nav2.cleanup.error.txt").write_text(repr(exc), encoding="utf-8")
                nav2_cleanup_failure = exc
        if nav2_composed and nav2_launch is not None:
            try:
                exit_status = json.loads(nav2_exit_status_path.read_text(encoding="utf-8"))
                result["nav2_container_exit"] = exit_status
                if type(exit_status.get("returncode")) is not int or exit_status["returncode"] != 0:
                    raise RuntimeError(f"Nav2 container did not exit cleanly: {exit_status}")
            except (OSError, TypeError, ValueError, AttributeError, RuntimeError) as exc:
                nav2_cleanup_failure = exc
        if nav2_cleanup_failure is not None:
            result["nav2_cleanup_error"] = repr(nav2_cleanup_failure)
            if result["result"] == "PASS":
                result["result"] = "FAIL"
                result["reason"] = "Nav2 shutdown infrastructure failure"
        if supervisor is not None and supervisor.poll() is None:
            try:
                _stop_process_group(supervisor, output / "supervisor.cleanup.json")
            except Exception as exc:
                (output / "supervisor.cleanup.error.txt").write_text(repr(exc), encoding="utf-8")
        if launch is not None:
            try:
                if server_identity is not None:
                    shutdown_started_ns = time.monotonic_ns()
                    stop_fixture_server(launch, server_identity)
                    server_exit_ns = time.monotonic_ns()
                _stop_process_group(launch, output / "simulation.cleanup.json", launch_owner_only=True)
                if server_identity is not None:
                    if launch.returncode != 0:
                        raise RuntimeError(f"Gazebo launch returned {launch.returncode} during cleanup")
                    (output / "cooperative_shutdown_completion.json").write_text(json.dumps({
                        "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
                        "started_ns": shutdown_started_ns, "server_exit_ns": server_exit_ns,
                        "completed_ns": time.monotonic_ns(), "launch_returncode": launch.returncode,
                        "server": server_identity, "server_exit_observed_by_pidfd": True,
                        "service": FIXTURE_SHUTDOWN,
                    }, indent=2))
            except Exception as exc:
                (output / "simulation.cleanup.error.txt").write_text(repr(exc), encoding="utf-8")
                result["result"] = "FAIL"
                result["simulation_cleanup_error"] = repr(exc)
                artifact_failure = exc
                if launch.poll() is None:
                    # Failure cleanup stays scoped to this launch. It can never count as PASS.
                    try:
                        _stop_process_group(launch, output / "simulation.failure_cleanup.json",
                                            launch_owner_only=True)
                    except Exception as failure_cleanup_error:
                        (output / "simulation.failure_cleanup.error.txt").write_text(
                            repr(failure_cleanup_error), encoding="utf-8")
        if supervisor_log is not None:
            supervisor_log.close()
        if nav2_launch_log is not None:
            nav2_launch_log.close()
        if launch_log is not None:
            launch_log.close()
        if result.get("result") == "PASS":
            try:
                result["watchdog_trace_completion"] = require_completed_watchdog_trace(
                    output, boot_id=boot_id, process_id=observer.watchdog.process_id)
            except (RuntimeError, AttributeError) as exc:
                result["result"] = "FAIL"
                result["watchdog_trace_completion_error"] = repr(exc)
                artifact_failure = exc
        try:
            receipt_writer.close(timeout_s=2.0)
        except (RuntimeError, TimeoutError) as exc:
            result["result"] = "FAIL"
            result["receipt_export_error"] = repr(exc)
            if artifact_failure is None:
                artifact_failure = exc
        with (output / "control_handoff_timings.json").open("x", encoding="utf-8") as stream:
            json.dump({"boot_id": boot_id, "pid": os.getpid(), "records": handoff_timings,
                       "receipt_writer_records": receipt_writer.timings,
                       "persistence": "export after stop/cleanup; not SIGKILL-safe"}, stream, indent=2)
        (output / "result.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
        if artifact_failure is not None:
            raise RuntimeError("required evidence export failed") from artifact_failure
        if nav2_cleanup_failure is not None and failure_event_id is None:
            raise RuntimeError("Nav2 shutdown infrastructure failure") from nav2_cleanup_failure


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=Path("ai/configs/navigation_benchmark/scenario_manifest.generated.yaml"))
    parser.add_argument("--scenario-id", required=True)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--pulse-duration-s", type=float, default=0.0)
    parser.add_argument(
        "--policy-pilot-window-s", type=float, default=0.0,
        help="explicit low-speed policy pilot, 0.8 < window <= 2.5 wall seconds; excluded from benchmark",
    )
    parser.add_argument("--pulse-linear-mps", type=float, default=0.0)
    parser.add_argument("--pulse-angular-radps", type=float, default=0.0)
    parser.add_argument("--algorithm", choices=("ppo", "sac"))
    parser.add_argument("--navigation-method", choices=("nav2",))
    parser.add_argument("--nav2-composed", action="store_true")
    parser.add_argument("--retain-nav2-behavior-plugins", action="store_true")
    parser.add_argument("--qualification-scan-hz", type=int, choices=(20, 30), default=20)
    parser.add_argument("--nav2-params", type=Path,
                        default=Path("ai/configs/navigation_benchmark/nav2_params.yaml"))
    parser.add_argument("--checkpoint", type=Path)
    parser.add_argument("--expected-sha256")
    parser.add_argument("--policy-max-linear-mps", type=float, default=0.02)
    parser.add_argument("--policy-max-angular-radps", type=float, default=0.04)
    parser.add_argument("--benchmark-navigation", action="store_true")
    parser.add_argument("--navigation-episode", action="store_true")
    parser.add_argument("--terminal-drain-zero-only", action="store_true",
                        help="no goal/policy: qualify terminal drain through native120s timeout")
    parser.add_argument(
        "--exercise-external-abort-guard", action="store_true",
        help="run the independent 250 ms heartbeat abort monitor (required for pulse motion)",
    )
    parser.add_argument("--scheduled-stop", action="store_true")
    parser.add_argument("--qualify-motion-envelope", action="store_true")
    parser.add_argument("--navigation-pilot-window-s", type=float, default=0.0)
    parser.add_argument("--amcl-goal-assistance-enabled", action="store_true")
    parser.add_argument("--localization-loss-qualification", action="store_true")
    parser.add_argument("--prearm-only", action="store_true",
                        help="verify readiness and ownership without arming or permitting motion")
    parser.add_argument("--localization-refresh-probe", action="store_true",
                        help="zero-only: let AMCL source age exceed 300 ms, then verify safe refresh")
    parser.add_argument("--episode-timeout-sim-s", type=float, default=120.0)
    parser.add_argument("--benchmark-plan", type=Path)
    parser.add_argument("--benchmark-entry-id")
    args = parser.parse_args()
    print(json.dumps(run(
        args.manifest, args.scenario_id, args.output,
        pulse_duration_s=args.pulse_duration_s, pulse_linear_mps=args.pulse_linear_mps,
        pulse_angular_radps=args.pulse_angular_radps, algorithm=args.algorithm,
        checkpoint=args.checkpoint, expected_sha256=args.expected_sha256,
        navigation_method=args.navigation_method,
        nav2_params_file=args.nav2_params, nav2_composed=args.nav2_composed,
        retain_nav2_behavior_plugins=args.retain_nav2_behavior_plugins,
        qualification_scan_hz=args.qualification_scan_hz,
        policy_max_linear_mps=args.policy_max_linear_mps,
        policy_max_angular_radps=args.policy_max_angular_radps,
        benchmark_navigation=args.benchmark_navigation,
        navigation_episode=args.navigation_episode,
        exercise_external_abort_guard=args.exercise_external_abort_guard,
        episode_timeout_sim_s=args.episode_timeout_sim_s, scheduled_stop=args.scheduled_stop,
        policy_pilot_window_s=args.policy_pilot_window_s,
        qualify_motion_envelope=args.qualify_motion_envelope,
        navigation_pilot_window_s=args.navigation_pilot_window_s,
        amcl_goal_assistance_enabled=args.amcl_goal_assistance_enabled,
        localization_loss_qualification=args.localization_loss_qualification,
        prearm_only=args.prearm_only,
        localization_refresh_probe=args.localization_refresh_probe,
        terminal_drain_zero_only=args.terminal_drain_zero_only,
        benchmark_plan_path=args.benchmark_plan,
        benchmark_entry_id=args.benchmark_entry_id,
    ), indent=2))


if __name__ == "__main__":
    main()
