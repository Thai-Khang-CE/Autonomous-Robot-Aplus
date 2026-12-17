#!/usr/bin/env python3
"""Verify the Gazebo command safety path and evaluate scoped navigation episodes."""

from __future__ import annotations

import argparse
from collections import deque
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
from nav2_msgs.srv import ManageLifecycleNodes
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
    is_authorized_policy_endpoint,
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
from robot_aplus_rl.policy_trace import (
    find_acknowledged_prearm_candidate, find_applied_nonzero_candidate,
    read_complete_policy_trace,
    worker_input_bootstrap_ready, worker_readiness_epoch_matches,
    worker_input_session_crossed_boundary, worker_policy_inference_state,
)
from robot_aplus_rl.independent_abort import (
    create_live_heartbeat_directory, refresh_heartbeat, write_json_atomic,
)
from robot_aplus_rl.control_handoff_trace import measure_handoff
from robot_aplus_rl.evidence_receipt_writer import EvidenceReceiptWriter
from robot_aplus_rl.ros_executor_lifecycle import ObserverExecutorThread
from robot_aplus_rl.prepared_stop_client import PreparedStopClient
from robot_aplus_rl.control_window_collection import ControlWindowCollection
from robot_aplus_rl.runtime_timing import RuntimeTimingRecorder
from robot_aplus_rl.zero_command_session_observation import (
    ArmedZeroCommandSessionObservation, ZeroCommandSessionObservation,
)
from robot_aplus_rl.transform_sample_selection import (
    MapOdomSample, TRANSFORM_HISTORY_CAPACITY, select_map_odom_sample,
)
from robot_aplus_rl.runtime_source_identity import capture_runtime_source_identity
from robot_aplus_rl.navigation_benchmark_plan import (
    CONFIGS, QUALIFIED_C2_POLICY_RUNTIME_PROFILE, BenchmarkPlanError,
    frozen_lifecycle_requirements, get_plan_entry,
    load_benchmark_plan, validate_plan_current,
    require_gazebo_motion_authorization, sha256_file, validate_policy_runtime_profile, validate_runtime_nav2_params,
)
from robot_aplus_rl.localization_feedback_contract import (
    localization_error_limits,
    validate_amcl_motion_update_thresholds,
)
from robot_aplus_rl.localization_feedback_refresh import (
    localization_refresh_retry_is_allowed,
    supervisor_localization_is_fresh_after_request,
    worker_amcl_pose_needs_refresh,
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
    select_episode_feedback_start, EpisodeFeedbackHistory,
    EpisodeVelocityHistory, EpisodeContactHistory, EpisodeTerminalTiming,
    episode_current_feedback_failures, observe_episode_feedback, EPISODE_TRAJECTORY_COLUMNS,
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
def _is_qualified_stamped_policy_benchmark(
    plan: dict | None, method: str, *, benchmark_navigation: bool,
    navigation_episode: bool, amcl_goal_assistance_enabled: bool,
    nav2_composed: bool, retain_nav2_behavior_plugins: bool,
    qualification_scan_hz: int, software_render_threads: int,
    rendering_backend: str, policy_max_linear_mps: float,
    policy_max_angular_radps: float, policy_goal_approach_tolerance_m: float | None,
) -> bool:
    """Allow stamped motion only for the exact current-source C1-qualified C2 profile."""
    return (
        plan is not None and plan.get("methods") == ["ppo", "sac"]
        and plan.get("policy_runtime_profile") == QUALIFIED_C2_POLICY_RUNTIME_PROFILE
        and method in {"ppo", "sac"}
        and benchmark_navigation and navigation_episode
        and amcl_goal_assistance_enabled and nav2_composed
        and not retain_nav2_behavior_plugins
        and qualification_scan_hz == 30 and software_render_threads == 2
        and rendering_backend == "auto"
        and policy_max_linear_mps == 0.07 and policy_max_angular_radps == 0.15
        and policy_goal_approach_tolerance_m == 0.15
    )


OBSERVE_S = 1.0
LIFECYCLE_QUERY_RESPONSE_TIMEOUT_S = 1.0
LIFECYCLE_QUERY_RETRY_DELAY_S = 0.2
LOCALIZATION_LIFECYCLE_AUTOSTART_ENABLED = False
ABORT_HEARTBEAT_LEASE_NS = 250_000_000
SCHEDULE_STOP_SERVICE = "/model/robot_aplus/command_watchdog/schedule_stop"
POLICY_TRACE_BARRIER_SERVICE = "/policy_worker/trace_barrier"
REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_EXPERIMENT_PROTOCOL_PATH = REPOSITORY_ROOT / CONFIGS["protocol"]
DEFAULT_SCENARIO_MANIFEST_PATH = REPOSITORY_ROOT / CONFIGS["scenario_manifest"]
DEFAULT_NAV2_PARAMS_PATH = REPOSITORY_ROOT / CONFIGS["nav2_params"]


def _wait_for_executor(executor_thread: threading.Thread, timeout_s: float = 0.02) -> None:
    if (type(timeout_s) not in (int, float) or not math.isfinite(timeout_s)
            or timeout_s < 0.0):
        raise ValueError("executor wait timeout must be finite and non-negative")
    diagnostics = getattr(executor_thread, "diagnostics", None)
    if diagnostics is not None:
        return diagnostics.measure(
            "harness_wait_for_executor", _wait_for_executor_body,
            executor_thread, timeout_s,
        )
    return _wait_for_executor_body(executor_thread, timeout_s)


def _wait_for_executor_body(executor_thread: threading.Thread, timeout_s: float = 0.02) -> None:
    time.sleep(timeout_s)
    if isinstance(executor_thread, ObserverExecutorThread):
        executor_thread.require_healthy()
    elif not executor_thread.is_alive():
        raise RuntimeError("ROS readiness executor stopped unexpectedly")


def _wait_for_lifecycle_nodes(
    observer: "ReadinessObserver",
    executor_thread: threading.Thread,
    launch: subprocess.Popen,
    node_names: tuple[str, ...],
    timeout_s: float,
    trace_path: Path,
    readiness_guard=None,
    target_state_id: int = LifecycleState.PRIMARY_STATE_ACTIVE,
    target_state_label: str = "active",
) -> dict[str, str]:
    deadline = time.monotonic() + timeout_s
    states = dict.fromkeys(node_names, "service undiscovered")
    clients = {name: observer.create_client(GetState, f"{name}/get_state") for name in node_names}
    pending = {}
    query_attempts = dict.fromkeys(node_names, 0)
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
            if readiness_guard is not None:
                readiness_guard()
            now = time.monotonic()
            for name, client in clients.items():
                if states[name] == target_state_label:
                    continue
                if name in pending:
                    future, started_ns, attempt = pending[name]
                    if not future.done():
                        if now - started_ns / 1_000_000_000.0 >= LIFECYCLE_QUERY_RESPONSE_TIMEOUT_S:
                            future.cancel()
                            record(
                                name, started_ns, "service response timeout; retry scheduled",
                                attempt=attempt,
                                response_timeout_s=LIFECYCLE_QUERY_RESPONSE_TIMEOUT_S,
                            )
                            del pending[name]
                            next_query[name] = now + LIFECYCLE_QUERY_RETRY_DELAY_S
                        continue
                    response = future.result()
                    state = response.current_state
                    states[name] = (target_state_label if state.id == target_state_id
                                    else f"{state.label} [{state.id}]")
                    record(name, started_ns, states[name], attempt=attempt,
                           state_id=state.id, state_label=state.label)
                    del pending[name]
                    next_query[name] = now + LIFECYCLE_QUERY_RETRY_DELAY_S
                elif now >= next_query[name] and client.service_is_ready():
                    started_ns = time.monotonic_ns()
                    query_attempts[name] += 1
                    pending[name] = (
                        client.call_async(GetState.Request()), started_ns, query_attempts[name]
                    )
            if all(value == target_state_label for value in states.values()):
                return states
        for name, (future, started_ns, attempt) in pending.items():
            future.cancel()
            states[name] = "service response deadline"
            record(name, started_ns, states[name], attempt=attempt,
                   response_timeout_s=LIFECYCLE_QUERY_RESPONSE_TIMEOUT_S)
    return states


def _start_localization_once(
    observer: "ReadinessObserver",
    executor_thread: threading.Thread,
    launch: subprocess.Popen,
    node_names: tuple[str, ...],
    timeout_s: float,
    trace_path: Path,
    *,
    can_wait_for_refresh=None,
) -> dict[str, str]:
    """Start localization only after its lifecycle endpoints answer in this epoch."""
    if not node_names:
        return {}
    deadline = time.monotonic() + timeout_s
    epoch = observer.clock_rewinds
    watchdog_epoch = observer.watchdog_epoch

    def require_prearm_readiness():
        waited = False
        while True:
            if (observer.clock_rewinds != epoch or observer.watchdog_epoch != watchdog_epoch
                    or observer.nav2_supervisor_armed or observer.nav2_downstream_armed
                    or observer.nav2_goal_authorized or observer.nav2_goal_published):
                raise RuntimeError("localization startup crossed an epoch or control authorization boundary")
            failures = observer.freshness_failures(allow_leased=False)
            if waited and (time.monotonic() >= deadline or launch.poll() is not None):
                raise RuntimeError("localization startup did not recover within its live startup window")
            if not failures:
                return
            if (can_wait_for_refresh is None or time.monotonic() >= deadline
                    or launch.poll() is not None or not can_wait_for_refresh(failures)):
                raise RuntimeError("localization startup data is not fresh: " + json.dumps(failures))
            if not waited:
                record("localization_startup_waiting_disarmed_for_fresh_feedback", failures=failures)
            waited = True
            _wait_for_executor(executor_thread)

    def record(event, **details):
        with trace_path.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps({
                "event": event, "clock": "CLOCK_MONOTONIC",
                "monotonic_ns": time.monotonic_ns(), "boot_id": observer.boot_id,
                "caller_pid": os.getpid(), "simulation_time_s": observer.clock_sim,
                "clock_epoch": epoch, "watchdog_epoch": watchdog_epoch, **details,
            }, sort_keys=True) + "\n")

    require_prearm_readiness()
    states = _wait_for_lifecycle_nodes(
        observer, executor_thread, launch, node_names,
        timeout_s=max(0.0, deadline - time.monotonic()), trace_path=trace_path,
        readiness_guard=require_prearm_readiness,
        target_state_id=LifecycleState.PRIMARY_STATE_UNCONFIGURED,
        target_state_label="unconfigured",
    )
    if any(value != "unconfigured" for value in states.values()):
        record("localization_initial_states_rejected", states=states)
        raise RuntimeError("localization nodes were not unconfigured before explicit startup")

    status_client = observer.localization_status_client
    while time.monotonic() < deadline:
        if launch.poll() is not None:
            raise RuntimeError("Nav2 bringup exited before localization manager status probe")
        _wait_for_executor(executor_thread)
        require_prearm_readiness()
        if status_client.service_is_ready():
            break
    else:
        record("localization_manager_status_service_timeout")
        raise TimeoutError("Nav2 localization manager status service was not ready")

    require_prearm_readiness()
    status_requested_ns = time.monotonic_ns()
    status_future = status_client.call_async(Trigger.Request())
    record("localization_manager_status_requested",
           service="/lifecycle_manager_localization/is_active",
           requested_monotonic_ns=status_requested_ns)
    while time.monotonic() < deadline:
        if launch.poll() is not None:
            status_future.cancel()
            raise RuntimeError("Nav2 bringup exited during localization manager status probe")
        _wait_for_executor(executor_thread)
        require_prearm_readiness()
        if status_future.done():
            status_response = status_future.result()
            if status_response is None:
                record("localization_manager_status_invalid")
                raise RuntimeError("Nav2 localization manager returned no status response")
            if status_response.success:
                record("localization_manager_unexpectedly_active")
                raise RuntimeError("Nav2 localization manager was already active before explicit startup")
            record("localization_manager_inactive_observed",
                   message=getattr(status_response, "message", ""))
            break
    else:
        status_future.cancel()
        record("localization_manager_status_response_timeout",
               requested_monotonic_ns=status_requested_ns,
               elapsed_ns=time.monotonic_ns() - status_requested_ns,
               service_ready_at_timeout=status_client.service_is_ready())
        raise TimeoutError("Nav2 localization manager status probe did not respond before deadline")

    client = observer.localization_startup_client
    while time.monotonic() < deadline:
        if launch.poll() is not None:
            raise RuntimeError("Nav2 bringup exited before explicit localization startup")
        _wait_for_executor(executor_thread)
        require_prearm_readiness()
        if client.service_is_ready():
            break
    else:
        record("localization_manager_service_timeout")
        raise TimeoutError("Nav2 localization lifecycle management service was not ready")

    require_prearm_readiness()
    request = ManageLifecycleNodes.Request()
    request.command = ManageLifecycleNodes.Request.STARTUP
    record("localization_startup_request", node_names=node_names)
    future = client.call_async(request)
    while time.monotonic() < deadline:
        if launch.poll() is not None:
            future.cancel()
            raise RuntimeError("Nav2 bringup exited during explicit localization startup")
        _wait_for_executor(executor_thread)
        require_prearm_readiness()
        if future.done():
            response = future.result()
            if response is None or response.success is not True:
                record("localization_startup_rejected")
                raise RuntimeError("Nav2 localization lifecycle manager rejected startup")
            record("localization_startup_acknowledged")
            break
    else:
        future.cancel()
        record("localization_startup_response_timeout")
        raise TimeoutError("Nav2 localization lifecycle startup did not acknowledge before deadline")

    states = _wait_for_lifecycle_nodes(
        observer, executor_thread, launch, node_names,
        timeout_s=max(0.0, deadline - time.monotonic()), trace_path=trace_path,
        readiness_guard=require_prearm_readiness,
    )
    require_prearm_readiness()
    record("localization_startup_states", states=states)
    return states


def _start_navigation_after_localization(
    observer: "ReadinessObserver",
    executor_thread: threading.Thread,
    launch: subprocess.Popen,
    node_names: tuple[str, ...],
    timeout_s: float,
    trace_path: Path,
) -> dict[str, str]:
    """Activate once after synchronized localization; never arm the robot here."""
    if not node_names:
        return {}
    deadline = time.monotonic() + timeout_s
    epoch = observer.clock_rewinds
    watchdog_epoch = observer.watchdog_epoch

    def require_localization():
        if (observer.clock_rewinds != epoch or observer.watchdog_epoch != watchdog_epoch
                or observer.nav2_supervisor_armed or observer.nav2_downstream_armed
                or observer.nav2_goal_authorized or observer.nav2_goal_published):
            raise RuntimeError("navigation startup crossed an epoch or control authorization boundary")
        if observer.synchronized_map_odom_sample() is None:
            raise RuntimeError("navigation startup requires a fresh synchronized map-to-odom transform")
        failures = observer.freshness_failures(allow_leased=False)
        if failures:
            raise RuntimeError("navigation startup data is not fresh: " + json.dumps(failures))

    def record(event, **details):
        with trace_path.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps({
                "event": event, "clock": "CLOCK_MONOTONIC",
                "monotonic_ns": time.monotonic_ns(), "boot_id": observer.boot_id,
                "caller_pid": os.getpid(), "simulation_time_s": observer.clock_sim,
                "clock_epoch": epoch, "watchdog_epoch": watchdog_epoch, **details,
            }, sort_keys=True) + "\n")

    require_localization()
    client = observer.navigation_startup_client
    while time.monotonic() < deadline:
        if launch.poll() is not None:
            raise RuntimeError("Nav2 bringup exited before explicit navigation startup")
        _wait_for_executor(executor_thread)
        require_localization()
        if client.service_is_ready():
            break
    else:
        raise TimeoutError("Nav2 navigation lifecycle management service was not ready")
    require_localization()
    request = ManageLifecycleNodes.Request()
    request.command = ManageLifecycleNodes.Request.STARTUP
    record("navigation_startup_request", node_names=node_names)
    future = client.call_async(request)
    while time.monotonic() < deadline:
        if launch.poll() is not None:
            raise RuntimeError("Nav2 bringup exited during explicit navigation startup")
        _wait_for_executor(executor_thread)
        require_localization()
        if future.done():
            response = future.result()
            if response is None or response.success is not True:
                record("navigation_startup_rejected")
                raise RuntimeError("Nav2 navigation lifecycle manager rejected startup")
            record("navigation_startup_acknowledged")
            break
    else:
        record("navigation_startup_response_timeout")
        raise TimeoutError("Nav2 navigation lifecycle startup did not acknowledge before deadline")
    states = _wait_for_lifecycle_nodes(
        observer, executor_thread, launch, node_names,
        timeout_s=max(0.0, deadline - time.monotonic()), trace_path=trace_path,
        readiness_guard=require_localization,
    )
    require_localization()
    record("navigation_startup_states", states=states)
    return states


def supervisor_localization_measurement_is_current(
    status: dict, *, now_monotonic_ns: int, expected_epoch: int,
    observer_sim_s: float, expected_map_publisher_gid: str,
    expected_pose_publisher_gid: str, max_future_s: float,
) -> bool:
    """Check a delayed verifier TF copy against the live supervisor monitor."""
    if (not isinstance(status, dict) or type(now_monotonic_ns) is not int
            or type(expected_epoch) is not int or expected_epoch < 0
            or not math.isfinite(observer_sim_s) or not math.isfinite(max_future_s)
            or max_future_s < 0.0):
        return False
    measurement = status.get("localization_measurement")
    if (status.get("localization_required") is not True
            or status.get("has_valid_localization") is not True
            or status.get("localization_reason") != "valid"
            or type(status.get("epoch")) is not int
            or status.get("epoch") != expected_epoch
            or not isinstance(measurement, dict)
            or measurement.get("valid") is not True
            or measurement.get("reason") != "valid"
            or type(measurement.get("epoch")) is not int
            or measurement.get("epoch") != expected_epoch
            or measurement.get("map_transform_publisher_gid") != expected_map_publisher_gid
            or measurement.get("amcl_pose_publisher_gid") != expected_pose_publisher_gid):
        return False
    map_receipt_ns = measurement.get("map_transform_received_monotonic_ns")
    map_stamp_ns = measurement.get("map_transform_scan_sim_ns")
    current_sim_ns = measurement.get("current_sim_ns")
    epoch_started_sim_ns = measurement.get("epoch_started_sim_ns")
    if (any(type(value) is not int or value <= 0 for value in
            (map_receipt_ns, map_stamp_ns, current_sim_ns))
            or type(epoch_started_sim_ns) is not int or epoch_started_sim_ns < 0
            or map_stamp_ns < epoch_started_sim_ns):
        return False
    source_age_ns = now_monotonic_ns - map_receipt_ns
    if not 0 <= source_age_ns <= round(MAX_AGE_S * 1_000_000_000):
        return False
    current_sim = current_sim_ns / 1_000_000_000
    if abs(current_sim - observer_sim_s) > MAX_AGE_S:
        return False
    return transform_stamp_is_valid(
        map_stamp_ns / 1_000_000_000, current_sim,
        max_age_s=MAX_AGE_S, max_future_s=max_future_s,
    )


class ReadinessObserver(Node):
    def __init__(self, boot_id: str, *, publish_candidates: bool = True,
                 nav2_mode: bool = False, nav2_goal_map: tuple[float, float] | None = None,
                 amcl_transform_tolerance_s: float = 0.0,
                 track_localization: bool = False,
                 max_command_linear_mps: float = 0.05,
                 max_command_angular_radps: float = 0.1,
                 localized_policy_goal_map: tuple[float, float] | None = None,
                 stamped_final_commands: bool = False) -> None:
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
        self.map_odom_history = deque(maxlen=TRANSFORM_HISTORY_CAPACITY)
        self.tf_alignment_rows = []
        self.tf_alignment_fallback_count = 0
        self.tf_alignment_records_omitted = 0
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
        # One observed-receipt boundary for watchdog, odometry and contact metrics.
        self.contact_lock = threading.Lock()
        self.first_unexpected_contact_receipt_wall_s = None
        self.final_rows = []
        self.candidate_rows = []
        self.final_command_envelope_violation = False
        self.candidate_envelope_violation = False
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
        final_message, final_callback = (
            (TwistStamped, self._on_stamped_final) if stamped_final_commands else
            (Twist, self._on_final)
        )
        self.create_subscription(final_message, "/cmd_vel", final_callback, 30)
        self.create_subscription(TwistStamped, "/cmd_vel_policy", self._on_candidate, 30)
        if track_localization:
            # Status is read-only; STARTUP is sent once only after observed readiness.
            self.localization_status_client = self.create_client(
                Trigger, "/lifecycle_manager_localization/is_active"
            )
            self.localization_startup_client = self.create_client(
                ManageLifecycleNodes, "/lifecycle_manager_localization/manage_nodes"
            )
        if nav2_mode:
            # Create before the executor starts; retain until observer teardown.
            self.navigation_startup_client = self.create_client(
                ManageLifecycleNodes, "/lifecycle_manager_navigation/manage_nodes"
            )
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
            # Discard authorization cache only; raw historical TF rows remain.
            self.map_odom_history.clear()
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
        with self.contact_lock:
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
                    transform.translation.y, yaw, self.clock_rewinds,
                ))
                self.map_odom_history.append(MapOdomSample(
                    self.tf_received, stamp_s, self.clock_rewinds,
                    (transform.translation.x, transform.translation.y, yaw),
                ))

    def episode_history_snapshot(self, *, watchdog_cursor=0, odometry_cursor=0,
                                 contact_cursor=0):
        """Metric-only immutable slices under one observed-receipt boundary."""
        with self.contact_lock:
            watchdog_rows = tuple(self.watchdog_rows[watchdog_cursor:])
            odometry_rows = tuple(self.odom_rows[odometry_cursor:])
            contact_rows = tuple(self.contact_rows[contact_cursor:])
            return time.monotonic(), watchdog_rows, odometry_rows, contact_rows

    def require_preparation_contacts_clear(self, *, arm_wall_s=None):
        with self.contact_lock:
            first = self.first_unexpected_contact_receipt_wall_s
            if first is not None and (arm_wall_s is None or first < arm_wall_s):
                raise RuntimeError("unexpected robot contact was observed during preparation")

    def _on_contact(self, topic: str, message: GazeboContacts) -> None:
        pairs = [(item.collision1.name, item.collision2.name) for item in message.contact]
        with self.contact_lock:
            # Observed receipt is the append's linearization time, not contact source time.
            wall = time.monotonic()
            if (self.first_unexpected_contact_receipt_wall_s is None
                    and any(unexpected_robot_contact(a, b) for a, b in pairs)):
                self.first_unexpected_contact_receipt_wall_s = wall
            self.contact_message_counts[topic] = self.contact_message_counts.get(topic, 0) + 1
            self.contact_rows.extend(
                (wall, topic, index, name_a, name_b,
                 unexpected_robot_contact(name_a, name_b))
                for index, (name_a, name_b) in enumerate(pairs)
            )

    def _on_watchdog(self, message: String) -> None:
        with self.contact_lock:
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

    def _on_stamped_final(self, message: TwistStamped) -> None:
        self._on_final(message.twist)

    def _on_final(self, message: Twist) -> None:
        linear_x = message.linear.x
        angular_z = message.angular.z
        if (linear_x < 0.0 or linear_x > self.max_command_linear_mps
                or abs(angular_z) > self.max_command_angular_radps):
            self.final_command_envelope_violation = True
        self.final_rows.append((time.monotonic(), linear_x, angular_z))

    def _on_candidate(self, message: TwistStamped) -> None:
        created_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        linear_x = message.twist.linear.x
        angular_z = message.twist.angular.z
        if (linear_x < 0.0 or linear_x > self.max_command_linear_mps
                or abs(angular_z) > self.max_command_angular_radps):
            self.candidate_envelope_violation = True
        self.candidate_rows.append((
            time.monotonic(), created_ns / 1e9,
            linear_x, angular_z, created_ns,
        ))

    def _publish_observed(self, phase: str, publisher, message) -> None:
        diagnostics = getattr(self, "runtime_diagnostics", None)
        if diagnostics is None:
            return publisher.publish(message)
        return diagnostics.measure(phase, publisher.publish, message)

    def publish_goal(self, x: float, y: float, *, frame_id: str = "odom") -> None:
        diagnostics = getattr(self, "runtime_diagnostics", None)
        if diagnostics is not None:
            return diagnostics.measure(
                "harness_publish_goal", self._publish_goal_body, x, y, frame_id=frame_id
            )
        return self._publish_goal_body(x, y, frame_id=frame_id)

    def _publish_goal_body(self, x: float, y: float, *, frame_id: str = "odom") -> None:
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
        self._publish_observed("harness_goal_publish_call", self.goals, message)
        self.goal_rows.append((time.monotonic(), message.header.stamp.sec +
                               message.header.stamp.nanosec / 1e9,
                               frame_id, message.pose.position.x, message.pose.position.y))
        if self.nav2_mode:
            self.nav2_goal_published = True

    def publish_safety_goal(self, x: float, y: float) -> None:
        diagnostics = getattr(self, "runtime_diagnostics", None)
        if diagnostics is not None:
            return diagnostics.measure(
                "harness_publish_safety_goal", self._publish_safety_goal_body, x, y
            )
        return self._publish_safety_goal_body(x, y)

    def _publish_safety_goal_body(self, x: float, y: float) -> None:
        message = PoseStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "odom"
        message.pose.position.x = x
        message.pose.position.y = y
        message.pose.orientation.w = 1.0
        self._publish_observed("harness_safety_goal_publish_call", self.safety_goals, message)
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
        diagnostics = getattr(self, "runtime_diagnostics", None)
        if diagnostics is not None:
            return diagnostics.measure(
                "harness_publish_candidate", self._publish_candidate_body, linear_x, angular_z
            )
        return self._publish_candidate_body(linear_x, angular_z)

    def _publish_candidate_body(self, linear_x: float, angular_z: float) -> None:
        stamp_ns = time.monotonic_ns()
        message = TwistStamped()
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
        message.header.frame_id = "base_link"
        message.twist.linear.x = linear_x
        message.twist.angular.z = angular_z
        if self.candidates is not None:
            self._publish_observed("harness_candidate_publish_call", self.candidates, message)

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

    def synchronized_map_odom_sample(self) -> MapOdomSample | None:
        clock_sim = self.clock_sim
        epoch = self.clock_rewinds
        history = tuple(self.map_odom_history)
        return select_map_odom_sample(
            history, now_wall_s=time.monotonic(), current_sim_s=clock_sim,
            epoch=epoch, max_age_s=MAX_AGE_S,
            max_future_s=self.amcl_transform_tolerance_s + 0.000001,
        )

    def freshness_failures(self, *, allow_leased: bool = False) -> list[str]:
        diagnostics = getattr(self, "runtime_diagnostics", None)
        if diagnostics is not None:
            return diagnostics.measure(
                "harness_freshness", self._evaluate_freshness, allow_leased=allow_leased
            )
        return self._evaluate_freshness(allow_leased=allow_leased)

    def _evaluate_freshness(self, *, allow_leased: bool = False) -> list[str]:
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
        # Actual nodes always own this bounded cache. A missing cache in a
        # diagnostic fixture cannot authorize a required map/odom transform.
        state.map_odom_history = tuple(getattr(self, "map_odom_history", ()))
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
        map_odom_tf = None
        if state.require_map_odom_tf:
            map_odom_tf = select_map_odom_sample(
                state.map_odom_history, now_wall_s=now,
                current_sim_s=state.clock_sim, epoch=state.clock_rewinds,
                max_age_s=MAX_AGE_S,
                max_future_s=state.amcl_transform_tolerance_s + 0.000001,
            )
            if map_odom_tf is None:
                failures.append("map_odom_tf_invalid_or_unsynchronized")
            elif map_odom_tf is not state.map_odom_history[-1]:
                self.tf_alignment_fallback_count += 1
                if len(self.tf_alignment_rows) < 256:
                    latest_map_tf = state.map_odom_history[-1]
                    self.tf_alignment_rows.append({
                        "clock": "CLOCK_MONOTONIC", "boot_id": state.boot_id,
                        "evaluation_monotonic_s": now, "clock_sim_s": state.clock_sim,
                        "epoch": state.clock_rewinds,
                        "latest_received_wall_s": latest_map_tf.received_wall_s,
                        "latest_stamp_sim_s": latest_map_tf.stamp_sim_s,
                        "selected_received_wall_s": map_odom_tf.received_wall_s,
                        "selected_stamp_sim_s": map_odom_tf.stamp_sim_s,
                        "selected_pose_2d": map_odom_tf.pose_2d,
                        "max_age_s": MAX_AGE_S,
                        "max_future_s": state.amcl_transform_tolerance_s + 0.000001,
                    })
                else:
                    self.tf_alignment_records_omitted += 1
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
            "clock_sim_s": state.clock_sim,
            "map_odom_selected": (
                None if map_odom_tf is None else {
                    "received_wall_s": map_odom_tf.received_wall_s,
                    "stamp_sim_s": map_odom_tf.stamp_sim_s, "epoch": map_odom_tf.epoch,
                    "pose_2d": map_odom_tf.pose_2d,
                }
            ),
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
    sensors = root.findall(".//sensor[@type='contact']")
    topics = [(sensor.findtext("contact/topic") or "").strip() for sensor in sensors]
    if not topics or any(not topic.startswith("/") for topic in topics):
        raise RuntimeError("world must declare absolute Gazebo contact sensor topics")
    if len(set(topics)) != len(topics):
        raise RuntimeError("world must declare a unique topic for each Gazebo contact sensor")
    return tuple(sorted(topics))


def _verify_contact_endpoint(node: GazeboNode, topic: str) -> dict:
    snapshot = _gazebo_endpoint_snapshot(node, topic)
    publishers = snapshot["publishers"]
    subscribers = snapshot["subscribers"]
    expected_type = GazeboContacts.DESCRIPTOR.full_name
    local_subscription = topic in node.subscribed_topics()
    if (len(publishers) != 1 or publishers[0]["type"] != expected_type
            or not any(item["type"] == expected_type for item in subscribers)
            or not local_subscription):
        raise RuntimeError(
            f"contact sensor endpoint is not uniquely available with type {expected_type}: "
            f"{topic}; snapshot={snapshot}, local_subscription={local_subscription}"
        )
    return {
        **snapshot,
        "publisher_count": len(publishers),
        "subscriber_count": len(subscribers),
        "local_subscription": local_subscription,
    }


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


def configured_nav2_plugins(parameters: dict) -> dict[str, dict[str, str]]:
    """Describe the plugins pinned by the recorded Nav2 parameter file."""
    configured = {}
    for kind in ("controller", "planner"):
        server = parameters[f"{kind}_server"]["ros__parameters"]
        configured[f"configured_{kind}_plugins"] = {
            plugin_id: server[plugin_id]["plugin"]
            for plugin_id in server[f"{kind}_plugins"]
        }
    return configured


def nav2_safety_goal_tolerance(controller_tolerance_m: float, *,
                               is_nav2_validation: bool) -> float:
    """Keep the existing safety-goal guard when a validation controller aims closer."""
    minimum_controller_tolerance_m = 0.20 if is_nav2_validation else 0.24
    if not minimum_controller_tolerance_m <= controller_tolerance_m <= 0.25:
        raise ValueError("Nav2 goal tolerance must be in the validated profile interval")
    return max(0.24, controller_tolerance_m)


def bind_frozen_dds_profile(env: dict, xml_path: Path, expected_sha256: str) -> dict:
    if not xml_path.is_file() or sha256_file(xml_path) != expected_sha256:
        raise ValueError("installed Fast DDS profile differs from the frozen policy XML")
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "SYSTEM_DEFAULT"
    env["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(xml_path)
    env["FASTDDS_BUILTIN_TRANSPORTS"] = "UDPv4"
    return {"profile_sha256": expected_sha256, "discovery": "SYSTEM_DEFAULT",
            "builtin_transports": "UDPv4"}


def verify_stamped_command_bridge(installed_share: Path, source_root: Path) -> str:
    """Verify the installed command route against the source snapshot."""
    filename = "bridge_policy_stamped_command.yaml"
    installed = installed_share / "config" / filename
    source = source_root / "src/robot_aplus_simulation/config" / filename
    expected_sha256 = sha256_file(source)
    if not installed.is_file() or sha256_file(installed) != expected_sha256:
        raise ValueError("installed stamped command bridge differs from the source configuration")
    return expected_sha256


def verify_frozen_watchdog_mapping(loaded: dict, frozen_plugin: dict) -> None:
    """Bind the live Gazebo mapping to the independently frozen binary."""
    if (Path(loaded["mapped_library_path"]).resolve() != Path(frozen_plugin["path"]).resolve()
            or loaded["mapped_library_sha256"] != frozen_plugin["sha256"]):
        raise ValueError("loaded watchdog does not match the frozen benchmark plugin")


def _load_navigation_protocol(benchmark_plan: dict | None) -> tuple[dict, dict]:
    """Read and validate the same config bytes that the verifier will use."""
    paths = benchmark_plan.get("config_paths", {}) if benchmark_plan is not None else {}
    hashes = benchmark_plan.get("config_sha256", {}) if benchmark_plan is not None else {}

    def load(path: Path, key: str) -> dict:
        try:
            data = path.read_bytes()
        except OSError as exc:
            raise ValueError(f"the Stage C {key} cannot be read") from exc
        if benchmark_plan is not None and hashlib.sha256(data).hexdigest() != hashes.get(key):
            raise ValueError(f"held-out {key} contents differ from the frozen plan")
        document = yaml.safe_load(data)
        if not isinstance(document, dict):
            raise ValueError(f"the Stage C {key} must be a YAML mapping")
        return document

    protocol_path = DEFAULT_EXPERIMENT_PROTOCOL_PATH
    if benchmark_plan is not None:
        if not paths.get("protocol") or not paths.get("runtime_contract"):
            raise ValueError("held-out plan lacks its frozen protocol or runtime contract")
        protocol_path = Path(paths["protocol"])
    protocol = load(protocol_path, "protocol")
    try:
        goal_frame = protocol["episode"]["goal_frame"]
        contract_ref = protocol["benchmark"]["runtime_contract"]
    except (KeyError, TypeError) as exc:
        raise ValueError("experiment protocol lacks its goal frame or runtime contract") from exc
    if goal_frame != "world":
        raise ValueError(
            "the frozen scenario manifest and Gazebo ground-truth pose use world coordinates; "
            "a different goal frame requires an explicit tested transform"
        )
    if not isinstance(contract_ref, str) or not contract_ref:
        raise ValueError("experiment protocol lacks its runtime contract reference")
    contract_path = (REPOSITORY_ROOT / contract_ref).resolve()
    if benchmark_plan is not None:
        require_gazebo_motion_authorization(protocol, benchmark_plan)
        if contract_path != Path(paths["runtime_contract"]).resolve():
            raise ValueError("held-out protocol runtime contract differs from the frozen plan")
    return protocol, load(contract_path, "runtime_contract")


def run(manifest_path: Path, scenario_id: str, output: Path, *,
        pulse_duration_s: float = 0.0, pulse_linear_mps: float = 0.0,
        pulse_angular_radps: float = 0.0, algorithm: str | None = None,
        checkpoint: Path | None = None, expected_sha256: str | None = None,
        navigation_method: str | None = None,
        nav2_params_file: Path = DEFAULT_NAV2_PARAMS_PATH,
        nav2_composed: bool = False,
        retain_nav2_behavior_plugins: bool = False,
        qualification_scan_hz: int = 20,
        policy_max_linear_mps: float = 0.02,
        policy_max_angular_radps: float = 0.04,
        policy_goal_approach_tolerance_m: float | None = None,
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
        zero_command_observation_s: float = OBSERVE_S,
        benchmark_plan_path: Path | None = None,
        benchmark_entry_id: str | None = None,
        rendering_backend: str = "auto", software_render_threads: int = 0,
        prearm_dds_profile_sha256: str | None = None,
        validation_dds_profile_sha256: str | None = None) -> dict:
    if prearm_dds_profile_sha256 is not None and not (
        prearm_only and algorithm in {"ppo", "sac"} and benchmark_plan_path is None
        and not navigation_episode and benchmark_navigation
    ):
        raise ValueError("the explicit validation DDS hash is restricted to disarmed policy pre-arm")
    if validation_dds_profile_sha256 is not None and not (
        benchmark_navigation and navigation_episode and not prearm_only
        and algorithm in {"ppo", "sac"} and navigation_method is None
        and benchmark_plan_path is None and prearm_dds_profile_sha256 is None
        and amcl_goal_assistance_enabled and nav2_composed and not retain_nav2_behavior_plugins
        and qualification_scan_hz == 30 and software_render_threads == 2
        and rendering_backend == "auto" and not terminal_drain_zero_only
        and policy_goal_approach_tolerance_m == 0.15
        and policy_max_linear_mps == 0.07 and policy_max_angular_radps == 0.15
        and not navigation_pilot_window_s and not policy_pilot_window_s
    ):
        raise ValueError("explicit validation DDS requires the matched full PPO/SAC validation profile")
    if type(software_render_threads) is not int or software_render_threads not in (0, 2):
        raise ValueError("software renderer threads must be 0 (inherited) or 2 (measured candidate)")
    if software_render_threads and rendering_backend != "auto":
        raise ValueError("software thread cap cannot be combined with a hardware renderer")
    if rendering_backend not in {"auto", "wsl_d3d12"}:
        raise ValueError("unsupported rendering backend")
    if rendering_backend != "auto" and benchmark_plan_path is not None:
        raise ValueError("candidate rendering backend requires a separately qualified frozen benchmark contract")
    if rendering_backend == "wsl_d3d12" and (
        algorithm is not None or pulse_duration_s != 0.0
        or pulse_linear_mps != 0.0 or pulse_angular_radps != 0.0
        or policy_pilot_window_s != 0.0 or navigation_pilot_window_s != 0.0
        or qualify_motion_envelope or not (prearm_only or terminal_drain_zero_only)
    ):
        raise ValueError("unqualified WSL renderer is restricted to explicit zero-only verification")
    if type(prearm_only) is not bool:
        raise ValueError("pre-arm-only mode must be a boolean")
    if (type(zero_command_observation_s) not in (int, float)
            or not math.isfinite(zero_command_observation_s)
            or not OBSERVE_S <= zero_command_observation_s <= 120.0):
        raise ValueError("zero-command observation must be finite and between 1 and 120 wall seconds")
    if zero_command_observation_s != OBSERVE_S and not (
        benchmark_navigation and amcl_goal_assistance_enabled
        and exercise_external_abort_guard and algorithm is None
        and navigation_method is None and not navigation_episode
        and pulse_duration_s == 0.0 and not prearm_only
        and not localization_loss_qualification and not scheduled_stop
        and not qualify_motion_envelope and policy_pilot_window_s == 0.0
        and navigation_pilot_window_s == 0.0 and benchmark_plan_path is None
    ):
        raise ValueError("extended zero-command observation requires the explicit AMCL zero-only abort-guard fixture")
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
            benchmark_navigation and navigation_episode
            and (navigation_method == "nav2" or (
                navigation_method is None and amcl_goal_assistance_enabled is True
            ))
            and algorithm is None and pulse_duration_s == 0.0
            and not is_navigation_pilot and benchmark_plan_path is None
        )
    ):
        raise ValueError("terminal-drain zero qualification requires an unplanned zero-only Nav2 or AMCL observation episode")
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
        not (policy_mode or nav2_mode or terminal_drain_zero_only) or not benchmark_navigation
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
        profile = benchmark_plan.get("policy_runtime_profile")
        if profile and retain_nav2_behavior_plugins and method != "nav2":
            raise ValueError("the frozen PPO/SAC profile excludes Nav2 behavior libraries")
        if software_render_threads and not profile:
            raise ValueError("renderer worker cap requires an explicitly frozen benchmark contract")
        source_deadline_env = os.environ.get("ROBOT_APLUS_SOURCE_DEADLINE_NS")
        expected_source_deadline = (profile or {}).get("command_source_deadline_ns")
        expected_source_deadline_env = (
            str(expected_source_deadline) if expected_source_deadline is not None else None
        )
        if source_deadline_env != expected_source_deadline_env:
            raise ValueError("command source deadline environment differs from the frozen plan")
        validate_policy_runtime_profile(benchmark_plan, method, {
            "command_source_deadline_ns": expected_source_deadline,
            "nav2_composed": nav2_composed,
            "software_render_threads": software_render_threads,
            "policy_goal_approach_tolerance_m": policy_goal_approach_tolerance_m,
        }, include_dds=False)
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
    experiment_protocol, runtime_contract = _load_navigation_protocol(benchmark_plan)
    runtime_dependency_preflight = None
    if uses_localization:
        from robot_aplus_rl.nav2_runtime_dependencies import verify_navigation_runtime_dependencies
        requirements = frozen_lifecycle_requirements(benchmark_plan or {}, REPOSITORY_ROOT)
        runtime_dependency_preflight = verify_navigation_runtime_dependencies(requirements)
    goal_coordinate_frame = experiment_protocol["episode"]["goal_frame"]
    localization_limits = localization_error_limits(experiment_protocol, runtime_contract)
    output.mkdir(parents=True, exist_ok=False)
    write_json_atomic(output / "source_identity.json", source_identity)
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
    episode_goal_tolerance_m = float(scenario.get("goal_tolerance_m", 0.25))
    if policy_goal_approach_tolerance_m is not None:
        if (not policy_mode or not benchmark_navigation or not navigation_episode
                or nav2_mode or (benchmark_plan is not None
                                 and not benchmark_plan.get("policy_runtime_profile"))):
            raise ValueError(
                "a tighter policy approach tolerance requires a validation episode or an exact frozen policy profile"
            )
        if (type(policy_goal_approach_tolerance_m) not in (int, float)
                or not math.isfinite(policy_goal_approach_tolerance_m)
                or not 0.0 < policy_goal_approach_tolerance_m < episode_goal_tolerance_m):
            raise ValueError(
                "policy approach tolerance must be positive and strictly tighter than the episode success radius"
            )
    effective_policy_goal_approach_tolerance_m = (
        episode_goal_tolerance_m if policy_goal_approach_tolerance_m is None
        else float(policy_goal_approach_tolerance_m)
    )
    yaw = scenario["start_pose"]["yaw"]
    dx_world = scenario["goal_pose"]["x"] - scenario["start_pose"]["x"]
    dy_world = scenario["goal_pose"]["y"] - scenario["start_pose"]["y"]
    goal_odom = (
        math.cos(yaw) * dx_world + math.sin(yaw) * dy_world,
        -math.sin(yaw) * dx_world + math.cos(yaw) * dy_world,
    )
    share = Path(get_package_share_directory("robot_aplus_simulation"))
    dds_profile = share / "config" / SUPERVISOR_DDS_PROFILE
    world_rel = Path(scenario["world_file"])
    world_path = (share / world_rel).resolve()
    if not world_path.is_file() or hashlib.sha256(world_path.read_bytes()).hexdigest() != scenario["world_sha256"]:
        raise ValueError("installed validation world differs from the frozen manifest")
    nav2_params_path = Path(nav2_params_file).resolve()
    amcl_transform_tolerance_s = 0.0
    nav2_safety_goal_tolerance_m = None
    nav2_plugin_configuration = {}
    if uses_localization:
        if not nav2_params_path.is_file():
            raise FileNotFoundError("Stage C Nav2 parameters are missing")
        nav2_config = yaml.safe_load(nav2_params_path.read_bytes())
        try:
            amcl_transform_tolerance_s = float(
                nav2_config["amcl"]["ros__parameters"]["transform_tolerance"]
            )
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError("AMCL localization transform_tolerance is missing or invalid") from exc
        if nav2_mode:
            try:
                controller_goal_tolerance_m = float(
                    nav2_config["controller_server"]["ros__parameters"]["general_goal_checker"]["xy_goal_tolerance"]
                )
                nav2_plugin_configuration = configured_nav2_plugins(nav2_config)
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError("Nav2 controller or planner configuration is missing or invalid") from exc
            nav2_safety_goal_tolerance_m = nav2_safety_goal_tolerance(
                controller_goal_tolerance_m,
                is_nav2_validation=(navigation_episode and benchmark_plan is None),
            )
        validate_amcl_motion_update_thresholds(nav2_config, runtime_contract)
        if not math.isfinite(amcl_transform_tolerance_s) or amcl_transform_tolerance_s < 0.0:
            raise ValueError("AMCL transform_tolerance must be finite and non-negative")
    boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    env = os.environ.copy()
    stamped_final_commands = "ROBOT_APLUS_SOURCE_DEADLINE_NS" in env
    guarded_scheduled_rotation = (
        env.get("ROBOT_APLUS_ROTATION_GUARD") == "1"
        and env.get("ROBOT_APLUS_SOURCE_DEADLINE_NS") == "140000000"
        and benchmark_navigation and qualify_motion_envelope and scheduled_stop
        and exercise_external_abort_guard and not navigation_episode
        and scenario_id == "open-validation-00-00" and pulse_linear_mps == 0.0
        and pulse_angular_radps == 0.15 and pulse_duration_s == 1.5
    )
    bridge_loss_trial = env.get("ROBOT_APLUS_ROTATION_BRIDGE_LOSS") == "1"
    if "ROBOT_APLUS_ROTATION_BRIDGE_LOSS" in env and not (
        bridge_loss_trial and guarded_scheduled_rotation
    ):
        raise ValueError("bridge loss is restricted to the authorized guarded rotation")
    if bridge_loss_trial:
        from robot_aplus_rl.motion_fault_qualification import (
            MotionFaultWindow, fault_samples, plateau_evidence, select_command_bridge,
            verify_fault_attribution,
        )
    bridge_fd = None
    fault_window = None
    fault_completion = None
    guarded_scheduled_zero = (
        env.get("ROBOT_APLUS_ROTATION_GUARD") == "1"
        and env.get("ROBOT_APLUS_SOURCE_DEADLINE_NS") == "0"
        and benchmark_navigation and scheduled_stop and exercise_external_abort_guard
        and not navigation_episode and scenario_id == "open-validation-00-00"
        and pulse_duration_s == pulse_linear_mps == pulse_angular_radps == 0.0
    )
    if "ROBOT_APLUS_ROTATION_GUARD" in env and not (
        guarded_scheduled_zero or guarded_scheduled_rotation
    ):
        raise ValueError("the rotation guard requires an isolated scheduled Open control")
    stamped_c1_validation = (
        env.get("ROBOT_APLUS_SOURCE_DEADLINE_NS") == "140000000"
        and validation_dds_profile_sha256 is not None
        and scenario_id in {"open-validation-00-00", "indoor-validation-02-08", "narrow-validation-01-08"}
    )
    stamped_policy_benchmark = _is_qualified_stamped_policy_benchmark(
        benchmark_plan, (algorithm or navigation_method or "").lower(),
        benchmark_navigation=benchmark_navigation, navigation_episode=navigation_episode,
        amcl_goal_assistance_enabled=amcl_goal_assistance_enabled, nav2_composed=nav2_composed,
        retain_nav2_behavior_plugins=retain_nav2_behavior_plugins,
        qualification_scan_hz=qualification_scan_hz,
        software_render_threads=software_render_threads, rendering_backend=rendering_backend,
        policy_max_linear_mps=policy_max_linear_mps,
        policy_max_angular_radps=policy_max_angular_radps,
        policy_goal_approach_tolerance_m=policy_goal_approach_tolerance_m,
    )
    matched_plan = (benchmark_plan or {}).get("methods") == ["nav2", "sac"]
    matched_validation = (
        benchmark_plan is None and nav2_mode and scenario["split"] == "validation"
        and Path(nav2_params_file).resolve() == REPOSITORY_ROOT / "comparison/mppi.yaml"
    )
    matched_execution = (
        (matched_plan or matched_validation) and benchmark_navigation and navigation_episode
        and nav2_composed and qualification_scan_hz == 30 and software_render_threads == 2
        and rendering_backend == "auto" and policy_max_linear_mps == 0.07
        and policy_max_angular_radps == 0.15 and not navigation_pilot_window_s
        and not policy_pilot_window_s and not terminal_drain_zero_only
        and env.get("ROBOT_APLUS_SOURCE_DEADLINE_NS") == "140000000"
        and ((nav2_mode and retain_nav2_behavior_plugins and not amcl_goal_assistance_enabled)
             or (algorithm == "sac" and amcl_goal_assistance_enabled
                 and not retain_nav2_behavior_plugins and policy_goal_approach_tolerance_m == 0.15))
    )
    if matched_plan or matched_validation:
        if not matched_execution:
            raise ValueError("SAC/MPPI comparison requires the complete stamped evaluation profile")
        from robot_aplus_rl.navigation_benchmark_plan import validate_matched_controller
        validate_matched_controller(nav2_config, REPOSITORY_ROOT)
    if stamped_final_commands and (
        not benchmark_navigation
        or (benchmark_plan_path is not None and not (stamped_policy_benchmark or matched_execution))
        or not (terminal_drain_zero_only or guarded_scheduled_zero
                or guarded_scheduled_rotation or stamped_c1_validation
                or stamped_policy_benchmark or matched_execution)
    ):
        raise ValueError("stamped commands require zero-only verification, a guarded control, or the exact qualified PPO/SAC profile")
    final_command_type = (
        "geometry_msgs/msg/TwistStamped" if stamped_final_commands else "geometry_msgs/msg/Twist"
    )
    if stamped_final_commands:
        write_json_atomic(output / "stamped_command_bridge_identity.json", {
            "sha256": verify_stamped_command_bridge(share, REPOSITORY_ROOT),
        })
    # Keep each domain's default DDS ports below Linux's ephemeral port range.
    env["ROS_DOMAIN_ID"] = str(1 + os.getpid() % 100)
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
    transport_profile = (benchmark_plan or {}).get("policy_runtime_profile")
    expected_dds_sha256 = (transport_profile["dds_profile_sha256"] if transport_profile
                           else prearm_dds_profile_sha256 or validation_dds_profile_sha256)
    if matched_execution:
        expected_dds_sha256 = QUALIFIED_C2_POLICY_RUNTIME_PROFILE["dds_profile_sha256"]
    transport_receipt = None
    if expected_dds_sha256 is not None:
        env.pop("ROS_LOCALHOST_ONLY", None)
        transport_receipt = bind_frozen_dds_profile(
            env, dds_profile, expected_dds_sha256,
        )
    command = [
        "ros2", "launch", "robot_aplus_simulation", "simulation.launch.py",
        f"world:={world_rel.with_suffix('').as_posix().removeprefix('worlds/')}",
        "gui:=false", "spawn_robot:=true",
        f"rendering_backend:={rendering_backend}",
        f"software_render_threads:={software_render_threads}",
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
    episode_terminal_timing = None
    episode_native_timeout_observed = False
    worker = None
    worker_log = None
    worker_identity = None
    worker_identity_path = None
    worker_trace_path = None
    worker_trace_barrier_client = None
    worker_process_expected = None
    prepared_stop_client = None
    arm_client_process = None
    arm_client_log = None
    arm_client_trace_path = None
    arm_client_trigger_path = None
    arm_client_process_expected = None
    worker_preload_started_wall = None
    worker_ready_wall = None
    world_launch_started_wall = None
    policy_prearm_inference = None
    policy_prearm_gate_checks: list[dict] = []
    supervisor_arm_succeeded = False
    gazebo_arm_succeeded = False
    scheduled_stop_ns = None
    terminal_command_drain = None
    zero_session_observation = None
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
              "controlled_policy_pilot_window_wall_s": policy_pilot_window_s,
              "episode_goal_tolerance_m": episode_goal_tolerance_m,
              "policy_goal_approach_tolerance_m": effective_policy_goal_approach_tolerance_m,
              "policy_goal_approach_tolerance_is_tighter": (
                  effective_policy_goal_approach_tolerance_m < episode_goal_tolerance_m
              )}
    handoff_timings = []
    heartbeat_runtime_directory = None
    collection_window = None
    observer_diagnostics = None
    simulator_exit_verified = False
    receipt_writer = EvidenceReceiptWriter()

    def handoff(name, operation, *arguments, **keywords):
        return measure_handoff(handoff_timings, name, operation, *arguments, **keywords)

    def refresh_external_abort_heartbeat(*, checkpoint_name: str | None = None) -> None:
        nonlocal external_abort_sequence, external_abort_last_heartbeat_ns
        if collection_window is not None:
            if observer_diagnostics is None:
                collection_window.require_healthy()
            else:
                observer_diagnostics.measure(
                    "harness_collection_health", collection_window.require_healthy,
                )
        if (navigation_episode or exercise_external_abort_guard) and external_abort_heartbeat is not None:
            has_abort_trigger = (
                external_abort_trigger is not None
                and (external_abort_trigger.exists() if observer_diagnostics is None
                     else observer_diagnostics.measure(
                         "harness_abort_trigger_exists", external_abort_trigger.exists,
                     ))
            )
            if has_abort_trigger:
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
            external_abort_last_heartbeat_ns = handoff(
                "heartbeat_refresh" if checkpoint_name is None else "heartbeat_refresh_" + checkpoint_name,
                refresh_heartbeat,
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

    def refresh_policy_localization_before_arm(stage: str) -> None:
        """Refresh AMCL while disarmed immediately before the final policy gate.

        The earlier worker-input refresh can age out while the harness completes
        its remaining pre-arm checks. Keep the existing freshness contract and
        request a new no-motion measurement before correlating the final candidate.
        """
        nonlocal localization_refresh_sequence, localization_refresh_attempts
        nonlocal last_localization_refresh_sim_s, last_localization_refresh_acknowledged
        nonlocal last_localization_pose_source_sim_s
        if (stage != "before_supervisor_arm_request" or not policy_mode
                or not amcl_goal_assistance_enabled):
            return

        watchdog = observer.watchdog
        if (supervisor_arm_succeeded or gazebo_arm_succeeded or watchdog is None
                or watchdog.state != "zero_only" or not watchdog.wheel_targets_zero
                or watchdog.epoch != observer.clock_rewinds):
            raise RuntimeError(
                "final AMCL refresh requires both owners disarmed and current zero-only watchdog"
            )
        unrelated_failures = [
            failure for failure in observer.freshness_failures()
            if failure != "map_odom_tf_invalid_or_unsynchronized"
        ]
        if unrelated_failures:
            raise RuntimeError(
                "final AMCL refresh requires fresh synchronized sensors: "
                + ",".join(unrelated_failures)
            )
        if (localizer_update_client is None or readiness_client is None
                or not localizer_update_client.service_is_ready()
                or not readiness_client.service_is_ready()):
            raise RuntimeError("final AMCL no-motion refresh service is unavailable")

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
        last_localization_pose_source_sim_s = (
            refresh["measurement"]["source_sim_s"] if refresh["success"] else None
        )
        result["localization_refresh_attempts"] = localization_refresh_attempts
        result["localization_prearm_refresh"] = {
            "request_id": localization_refresh_sequence,
            "request_sim_time_s": refresh["request_sim_s"],
            "request_success": refresh["success"],
            "source_age_sim_s": refresh.get("source_age_sim_s"),
            "supervisor_armed": False,
            "downstream_armed": False,
            "ack_is_not_localization_authorization": True,
        }
        handoff("localization_measurement_request_enqueue", receipt_writer.submit,
                output / "localization_measurement_request_prearm.json", {
            "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
            "service": "/request_nomotion_update",
            "request_count": localization_refresh_attempts,
            "request_id": localization_refresh_sequence,
            "request_sim_time_s": refresh["request_sim_s"],
            "request_success": refresh["success"],
            "fresh_measurement": refresh.get("measurement"),
            "last_supervisor_readiness": refresh.get("last_supervisor_readiness"),
            "source_age_sim_s": refresh.get("source_age_sim_s"),
            "supervisor_armed": False, "downstream_armed": False,
            "service_ack_is_not_localization_authorization": True,
        })
        if not refresh["success"]:
            raise RuntimeError("final AMCL no-motion refresh did not produce fresh localization")

    def require_fresh_policy_prearm_candidate(stage: str) -> dict | None:
        nonlocal policy_prearm_inference
        if not policy_mode:
            return None
        refresh_policy_localization_before_arm(stage)
        correlation_wait_started = time.monotonic()
        correlation_deadline = correlation_wait_started + MAX_AGE_S
        checked_at = correlation_wait_started
        watchdog = None
        expected_epoch = None
        freshness_failures = []
        worker_is_current = False
        worker_trace = []
        candidate_rows = ()
        candidate = None
        epoch_matches = False
        passed = False
        trace_barrier_payload = None
        trace_barrier_ack_wall = None
        trace_barrier_error = None
        trace_snapshot_stable = False
        trace_barrier_visible = False
        while True:
            watchdog = observer.watchdog
            expected_epoch = watchdog.epoch if watchdog is not None else None
            freshness_failures = observer.freshness_failures()
            worker_is_current = bool(
                worker is not None and worker.poll() is None
                and worker_process_expected is not None
                and is_current_process(worker.pid, worker_process_expected)
            )
            epoch_matches = bool(
                watchdog is not None and observer.watchdog_epoch == watchdog.epoch
                and observer.clock_rewinds == watchdog.epoch
            )
            if freshness_failures or not worker_is_current or not epoch_matches:
                break

            rows_before_request = tuple(observer.candidate_rows)
            latest_nonzero_tick = None
            if rows_before_request:
                latest_row = rows_before_request[-1]
                try:
                    _, _, latest_linear, latest_angular, latest_tick = latest_row
                except (TypeError, ValueError):
                    latest_linear = latest_angular = 0.0
                    latest_tick = None
                if (type(latest_tick) is int and latest_tick > 0
                        and type(latest_linear) in (int, float)
                        and type(latest_angular) in (int, float)
                        and math.isfinite(latest_linear) and math.isfinite(latest_angular)
                        and (latest_linear != 0.0 or latest_angular != 0.0)):
                    latest_nonzero_tick = latest_tick

            if (latest_nonzero_tick is not None
                    and (trace_barrier_payload is None
                         or trace_barrier_payload.get("requested_for_tick")
                         != latest_nonzero_tick)):
                if worker_trace_barrier_client is None:
                    trace_barrier_error = "trace_barrier_client_unavailable"
                    break
                if worker_trace_barrier_client.service_is_ready():
                    barrier_future = worker_trace_barrier_client.call_async(Trigger.Request())
                    while not barrier_future.done():
                        remaining_s = correlation_deadline - time.monotonic()
                        if remaining_s <= 0.0:
                            barrier_future.cancel()
                            trace_barrier_error = "trace_barrier_response_deadline"
                            break
                        refresh_external_abort_heartbeat()
                        _wait_for_executor(
                            executor_thread, min(0.02, max(0.0, remaining_s))
                        )
                    if trace_barrier_error == "trace_barrier_response_deadline":
                        break
                    try:
                        barrier_response = barrier_future.result()
                        trace_barrier_ack_wall = time.monotonic()
                        barrier_receipt = json.loads(barrier_response.message)
                    except (AttributeError, json.JSONDecodeError, RuntimeError) as error:
                        trace_barrier_error = (
                            f"trace_barrier_response_invalid:{type(error).__name__}"
                        )
                        break
                    latest_policy_tick = barrier_receipt.get("latest_policy_tick")
                    if (barrier_response.success is not True
                            or barrier_receipt.get("queued") is not True
                            or not isinstance(barrier_receipt.get("barrier_id"), str)
                            or not isinstance(latest_policy_tick, dict)):
                        trace_barrier_error = (
                            barrier_receipt.get("reason", "trace_barrier_refused")
                        )
                        break
                    trace_barrier_payload = {
                        **barrier_receipt,
                        "requested_for_tick": latest_nonzero_tick,
                    }
                    trace_barrier_error = None
                else:
                    trace_barrier_error = "trace_barrier_service_not_ready"

            # Snapshot the ROS candidate rows before reading the worker trace.
            # The producer-side FIFO barrier makes all preceding worker records
            # readable; the second row snapshot rejects a concurrent mixed view.
            candidate_rows = tuple(observer.candidate_rows)
            worker_trace = (
                read_complete_policy_trace(worker_trace_path)
                if worker_trace_path else []
            )
            checked_at = time.monotonic()
            candidate_rows_after_trace = tuple(observer.candidate_rows)
            trace_snapshot_stable = candidate_rows == candidate_rows_after_trace
            trace_barrier_visible = False
            candidate = None
            if trace_barrier_payload is not None:
                barrier_id = trace_barrier_payload.get("barrier_id")
                latest_policy_tick = trace_barrier_payload.get("latest_policy_tick") or {}
                acknowledged_tick = latest_policy_tick.get("tick_started_monotonic_ns")
                trace_barrier_visible = any(
                    record.get("event") == "trace_visibility_barrier"
                    and record.get("barrier_id") == barrier_id
                    and record.get("through_tick_started_monotonic_ns") == acknowledged_tick
                    for record in worker_trace
                )
                latest_snapshot_tick = (
                    candidate_rows[-1][4] if candidate_rows and len(candidate_rows[-1]) == 5
                    else None
                )
                if (trace_snapshot_stable and trace_barrier_visible
                        and trace_barrier_ack_wall is not None
                        and trace_barrier_ack_wall <= correlation_deadline
                        and latest_snapshot_tick == acknowledged_tick
                        and latest_policy_tick.get("reason") == "applied"
                        and latest_policy_tick.get("clock_epoch") == expected_epoch):
                    candidate = find_acknowledged_prearm_candidate(
                        worker_trace, candidate_rows,
                        barrier_id=barrier_id,
                        acknowledged_tick=acknowledged_tick,
                        correlation_started_wall_s=correlation_wait_started,
                        correlation_deadline_wall_s=correlation_deadline,
                        snapshot_completed_wall_s=checked_at,
                        max_age_s=MAX_AGE_S,
                        expected_epoch=expected_epoch,
                    )

            final_freshness_failures = observer.freshness_failures()
            final_watchdog = observer.watchdog
            final_epoch_matches = bool(
                final_watchdog is not None
                and observer.watchdog_epoch == final_watchdog.epoch
                and observer.clock_rewinds == final_watchdog.epoch
                and final_watchdog.epoch == expected_epoch
            )
            final_worker_is_current = bool(
                worker is not None and worker.poll() is None
                and worker_process_expected is not None
                and is_current_process(worker.pid, worker_process_expected)
            )
            correlation_completed_wall = time.monotonic()
            passed = bool(
                not final_freshness_failures and final_epoch_matches
                and final_worker_is_current and candidate is not None
                and trace_snapshot_stable and trace_barrier_visible
                and trace_barrier_ack_wall is not None
                and trace_barrier_ack_wall <= correlation_deadline
                and correlation_completed_wall <= correlation_deadline
            )
            freshness_failures = final_freshness_failures
            watchdog = final_watchdog
            epoch_matches = final_epoch_matches
            worker_is_current = final_worker_is_current
            checked_at = correlation_completed_wall
            if passed:
                break
            if freshness_failures or not worker_is_current or not epoch_matches:
                break
            if correlation_completed_wall >= correlation_deadline:
                break
            refresh_external_abort_heartbeat()
            _wait_for_executor(
                executor_thread,
                min(0.02, max(0.0, correlation_deadline - time.monotonic())),
            )
        record = {
            "event": "policy_prearm_candidate_gate",
            "stage": stage,
            "clock": "CLOCK_MONOTONIC",
            "boot_id": boot_id,
            "checked_wall_s": checked_at,
            "correlation_wait_elapsed_ms": max(
                0.0, (checked_at - correlation_wait_started) * 1000.0
            ),
            "passed": passed,
            "freshness_failures": freshness_failures,
            "watchdog": ({
                "state": watchdog.state,
                "epoch": watchdog.epoch,
                "source_wall_s": watchdog.source_wall_s,
                "source_age_s": checked_at - watchdog.source_wall_s,
                "wheel_targets_zero": watchdog.wheel_targets_zero,
                "boot_id": watchdog.boot_id,
            } if watchdog is not None else None),
            "observer_watchdog_epoch": observer.watchdog_epoch,
            "observer_clock_epoch": observer.clock_rewinds,
            "worker": ({
                "pid": worker.pid,
                "returncode": worker.poll(),
                "process_identity_current": worker_is_current,
                "trace_path": str(worker_trace_path) if worker_trace_path else None,
                "trace_record_count": len(worker_trace),
            } if worker is not None else None),
            "candidate": candidate,
            "max_age_s": MAX_AGE_S,
            "correlation_deadline_wall_s": correlation_deadline,
            "correlation_completed_wall_s": checked_at,
            "trace_visibility": {
                "service": POLICY_TRACE_BARRIER_SERVICE,
                "barrier_id": (
                    trace_barrier_payload.get("barrier_id")
                    if trace_barrier_payload is not None else None
                ),
                "requested_for_tick": (
                    trace_barrier_payload.get("requested_for_tick")
                    if trace_barrier_payload is not None else None
                ),
                "acknowledged_tick": (
                    (trace_barrier_payload.get("latest_policy_tick") or {}).get(
                        "tick_started_monotonic_ns"
                    ) if trace_barrier_payload is not None else None
                ),
                "acknowledgment_wall_s": trace_barrier_ack_wall,
                "barrier_visible_in_trace": trace_barrier_visible,
                "candidate_snapshot_stable": trace_snapshot_stable,
                "error": trace_barrier_error,
            },
        }
        policy_prearm_gate_checks.append(record)
        gate_path = output / f"policy_prearm_gate_{len(policy_prearm_gate_checks):02d}.json"
        receipt_writer.submit(gate_path, record)
        result["policy_prearm_gate_checks"] = list(policy_prearm_gate_checks)
        if not passed:
            raise RuntimeError(
                f"fresh applied policy candidate gate failed at {stage}; "
                f"failures={freshness_failures}; watchdog_epoch={expected_epoch}; "
                f"observer_epoch={observer.clock_rewinds}; worker_current={worker_is_current}; "
                f"trace_barrier={trace_barrier_error or 'unresolved'}"
            )
        policy_prearm_inference = candidate
        return candidate

    try:
        # Observe GC boundaries before any ROS observer thread can allocate.
        collection_window = ControlWindowCollection()
        observer_timing_path = os.environ.get("ROBOT_APLUS_OBSERVER_TIMING_PATH")
        if observer_timing_path:
            if Path(observer_timing_path).exists():
                raise FileExistsError("observer timing output already exists")
            observer_diagnostics = RuntimeTimingRecorder(Path(observer_timing_path))
        for name in ("ROS_DOMAIN_ID", "ROS_AUTOMATIC_DISCOVERY_RANGE", "RMW_IMPLEMENTATION",
                     "GZ_PARTITION"):
            os.environ[name] = env[name]
        os.environ.pop("ROS_STATIC_PEERS", None)
        if transport_receipt is not None:
            for name in ("FASTDDS_DEFAULT_PROFILES_FILE", "FASTDDS_ENVIRONMENT_FILE",
                         "SKIP_DEFAULT_XML", "ROS_LOCALHOST_ONLY"):
                os.environ.pop(name, None)
            for name in ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_BUILTIN_TRANSPORTS"):
                os.environ[name] = env[name]
        rclpy.init()
        observer = ReadinessObserver(
            boot_id, publish_candidates=not policy_mode, nav2_mode=nav2_mode,
            stamped_final_commands=stamped_final_commands,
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
        observer.runtime_diagnostics = observer_diagnostics
        if observer_diagnostics is None:
            executor = SingleThreadedExecutor()
        else:
            from robot_aplus_rl.ros_executor_timing import DiagnosticSingleThreadedExecutor
            executor = DiagnosticSingleThreadedExecutor(observer_diagnostics)
        executor.add_node(observer)
        executor_thread = ObserverExecutorThread(executor, diagnostics=observer_diagnostics)
        executor_thread.start()
        if observer_diagnostics is not None:
            # Diagnostic identity is exported before simulator launch or arm.
            # Thread.native_id is set before Thread.start() returns.
            observer_threads = {
                "clock": "CLOCK_MONOTONIC", "boot_id": observer_diagnostics.boot_id,
                "captured_ns": time.monotonic_ns(), "pid": os.getpid(),
                "process_start_ticks": Path("/proc/self/stat").read_text().rsplit(")", 1)[1].split()[19],
                "main_tid": threading.get_native_id(),
                "observer_tid": executor_thread.native_id,
                "namespace": "distribution-local procfs; not kernel ftrace IDs",
                "purpose": "read-only external scheduler-counter observation",
            }
            with (output / "observer_threads.json").open("x", encoding="utf-8") as stream:
                json.dump(observer_threads, stream, indent=2)
            observer_diagnostics.metadata["observer_threads"] = observer_threads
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
                 "-p", f"defer_policy_input_session:={str(amcl_goal_assistance_enabled).lower()}",
                 *(["-p", f"policy_goal_approach_tolerance_m:={policy_goal_approach_tolerance_m}"]
                   if policy_goal_approach_tolerance_m is not None else []),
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
            worker_trace_barrier_client = observer.create_client(
                Trigger, POLICY_TRACE_BARRIER_SERVICE
            )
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
                if not gz.subscribe(GazeboContacts, topic,
                                    lambda message, contact_topic=topic:
                                    observer._on_contact(contact_topic, message)):
                    raise RuntimeError(f"Gazebo contact subscription was rejected: {topic}")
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
        if benchmark_plan is not None:
            verify_frozen_watchdog_mapping(loaded, benchmark_plan["runtime_plugin"])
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
            contact_endpoint_rows = [
                _verify_contact_endpoint(gz, topic) for topic in contact_topics
            ]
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
                    # Cleanup signals the launch owner, so it must forward SIGINT to its children.
                    "ros2", "launch", "--noninteractive", "robot_aplus_simulation",
                    "navigation_stack.launch.py",
                    f"map:={nav2_map_path}", "use_sim_time:=true",
                    f"params_file:={nav2_params_path}",
                    f"autostart:={str(LOCALIZATION_LIFECYCLE_AUTOSTART_ENABLED).lower()}",
                    "navigation_autostart_enabled:=false",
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
                "/controller_server", "/smoother_server", "/planner_server", "/behavior_server",
                "/bt_navigator", "/velocity_smoother", "/collision_monitor",
            ) if nav2_mode else ()
            nav2_lifecycle_trace = output / "nav2_lifecycle_queries.jsonl"
            nav2_active_states = _start_localization_once(
                observer, executor_thread, nav2_launch,
                nav2_localization_nodes, timeout_s=30.0,
                trace_path=nav2_lifecycle_trace,
                can_wait_for_refresh=lambda failures: can_wait_for_disarmed_startup_refresh(
                    failures, status=observer.watchdog,
                    expected_boot_id=boot_id, expected_epoch=startup_watchdog_status.epoch,
                    expected_process_id=startup_watchdog_status.process_id,
                    epoch_started_wall_s=observer.epoch_started_wall, now_wall_s=time.monotonic(),
                    is_supervisor_created=supervisor is not None,
                    final_publisher_count=observer.count_publishers("/cmd_vel"),
                    clock_publisher_count=observer.count_publishers("/clock"),
                    clock_rewinds=observer.clock_rewinds, invalid_scan_count=observer.scan_invalid,
                    is_watchdog_process_current=is_current_process(
                        startup_watchdog_status.process_id, startup_watchdog_process),
                ),
            )
            if any(value != "active" for value in nav2_active_states.values()):
                raise TimeoutError(
                    "Nav2 localization lifecycle did not become active: "
                    + json.dumps(nav2_active_states, sort_keys=True)
                )
            if runtime_dependency_preflight is None:
                raise RuntimeError("AMCL runtime identity was not verified before localization launch")
            from robot_aplus_rl.nav2_runtime_dependencies import verify_amcl_process_mapping
            amcl_loaded_library = verify_amcl_process_mapping(
                nav2_launch.pid, runtime_dependency_preflight["amcl_overlay"]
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
                initial_map_odom_sample = observer.synchronized_map_odom_sample()
                if (initial_map_odom_sample is not None
                        and initial_map_odom_sample.received_wall_s >= initial_pose_sent_wall):
                    break
                time.sleep(0.05)
            else:
                raise TimeoutError("AMCL did not publish the current map-to-odom transform")
            map_odom_transform = (
                *initial_map_odom_sample.pose_2d, initial_map_odom_sample.stamp_sim_s
            )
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
            nav2_navigation_states = _start_navigation_after_localization(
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
                **nav2_plugin_configuration,
                "localization_only": amcl_goal_assistance_enabled,
                "navigation_autostart_enabled": False,
                "navigation_startup_requires_synchronized_localization": True,
                "use_composition": nav2_composed,
                "retain_behavior_plugins": retain_nav2_behavior_plugins,
                "process": process_identity_snapshot(nav2_launch.pid),
                "lifecycle_states": nav2_active_states,
                "amcl_loaded_library": amcl_loaded_library,
                "amcl_overlay_identity": runtime_dependency_preflight["amcl_overlay"],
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
        identity_path = output / "supervisor_transport.json"
        supervisor_log = (output / "supervisor.log").open("w", encoding="utf-8")
        supervisor = subprocess.Popen(
            (*supervisor_command(
                dds_profile,
                safety_goal_topic=("/policy_safety/goal_pose" if nav2_mode else None),
                safety_goal_tolerance_m=(nav2_safety_goal_tolerance_m if nav2_mode else None),
                policy_goal_approach_tolerance_m=(
                    policy_goal_approach_tolerance_m if policy_mode else None
                ),
                benchmark_navigation_enabled=benchmark_navigation,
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
                    and is_authorized_policy_endpoint(rows, worker_identity["gid"])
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
                and is_authorized_endpoint(owner, identity["gid"], final_command_type)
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
                  and item.topic_type == final_command_type]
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
            worker_activation_client = (
                observer.create_client(Trigger, "/policy_worker/activate_inputs")
                if policy_mode else None
            )
            subscription_deadline = time.monotonic() + 5.0
            subscription_records = []
            startup_futures = {role: None for role in startup_clients}
            matched_since = {role: None for role in startup_clients}
            worker_activation_service_ready_since = None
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
                if worker_activation_client is not None:
                    if worker_activation_client.service_is_ready():
                        worker_activation_service_ready_since = (
                            worker_activation_service_ready_since or time.monotonic()
                        )
                    else:
                        worker_activation_service_ready_since = None
                supervisor_ready = all(
                    value is not None and time.monotonic() - value >= .100
                    for value in matched_since.values()
                )
                worker_service_ready = (
                    worker_activation_client is None
                    or worker_activation_service_ready_since is not None
                    and time.monotonic() - worker_activation_service_ready_since >= .100
                )
                if supervisor_ready and worker_service_ready:
                    break
                time.sleep(.005)
            else:
                raise RuntimeError("localization subscriptions did not match before AMCL refresh")
            (output / "localization_subscription_startup.json").write_text(
                json.dumps(subscription_records, indent=2), encoding="utf-8")
            if worker_activation_client is not None:
                subscription_records.append({
                    "consumer": "worker_activation_service",
                    "received_wall": time.monotonic(),
                    "service_ready_stable_since": worker_activation_service_ready_since,
                    "service_is_ready": worker_activation_client.service_is_ready(),
                    "note": "Service discovery is not input readiness; activate and verify worker subscriptions before the fresh AMCL update.",
                })
                (output / "localization_subscription_startup.json").write_text(
                    json.dumps(subscription_records, indent=2), encoding="utf-8")
            localizer_update_client = observer.create_client(Empty, "/request_nomotion_update")
            if not localizer_update_client.wait_for_service(timeout_sec=2.0):
                raise RuntimeError("AMCL no-motion update service unavailable before arm")
            localization_refresh_trace_path.open("x", encoding="utf-8").close()
            localization_refresh_sequence = 1
            localization_refresh_attempts = 1
            if policy_mode:
                if worker_activation_client is None:
                    raise RuntimeError("localized policy worker has no deferred-input activation service")
                activation_trace_path = output / "worker_input_session_readiness.jsonl"
                activation_trace_path.open("x", encoding="utf-8").close()
                scan_refresh_wait_started_ns: dict[str, int] = {}

                def require_worker_activation_guard(
                    *, phase: str, allow_startup_scan_refresh: bool = False,
                ) -> tuple[int, bool]:
                    failures = observer.freshness_failures()
                    current_watchdog = observer.watchdog
                    current_epoch = (
                        current_watchdog.epoch if current_watchdog is not None else None
                    )
                    if (current_watchdog is None or current_watchdog.state != "zero_only"
                            or not current_watchdog.wheel_targets_zero
                            or current_epoch != observer.clock_rewinds
                            or supervisor_arm_succeeded or gazebo_arm_succeeded):
                        raise RuntimeError(
                            "worker input activation crossed a watchdog, epoch or arm boundary"
                        )
                    if worker.poll() is not None or not is_current_process(
                        worker.pid, worker_process_expected
                    ):
                        raise RuntimeError("policy worker identity changed during input activation")
                    if any(v != 0.0 or w != 0.0 for _, v, w in observer.final_rows):
                        raise RuntimeError("nonzero final command appeared before input readiness")
                    if failures:
                        if not (allow_startup_scan_refresh
                                and can_wait_for_startup_scan_refresh(failures)):
                            raise RuntimeError(
                                "external readiness failed during worker input activation: "
                                + ",".join(failures)
                            )
                        now_ns = time.monotonic_ns()
                        if phase not in scan_refresh_wait_started_ns:
                            scan_refresh_wait_started_ns[phase] = now_ns
                            with activation_trace_path.open("a", encoding="utf-8") as trace:
                                trace.write(json.dumps({
                                    "event": "worker_scan_refresh_wait_started",
                                    "phase": phase,
                                    "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
                                    "monotonic_ns": now_ns,
                                    "failure_reasons": failures,
                                    "watchdog_epoch": current_epoch,
                                    "watchdog_state": current_watchdog.state,
                                    "watchdog_wheel_targets_zero": current_watchdog.wheel_targets_zero,
                                    "supervisor_armed": supervisor_arm_succeeded,
                                    "downstream_armed": gazebo_arm_succeeded,
                                    "worker_pid": worker.pid,
                                    "worker_process_current": True,
                                    "final_command_count": len(observer.final_rows),
                                }, sort_keys=True) + "\n")
                        return current_epoch, False
                    wait_started_ns = scan_refresh_wait_started_ns.pop(
                        phase, None
                    )
                    if wait_started_ns is not None:
                        now_ns = time.monotonic_ns()
                        with activation_trace_path.open("a", encoding="utf-8") as trace:
                            trace.write(json.dumps({
                                "event": "worker_scan_refresh_recovered",
                                "phase": phase,
                                "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
                                "monotonic_ns": now_ns,
                                "wait_duration_s": (now_ns - wait_started_ns) / 1_000_000_000.0,
                                "watchdog_epoch": current_epoch,
                                "watchdog_state": current_watchdog.state,
                                "watchdog_wheel_targets_zero": current_watchdog.wheel_targets_zero,
                                "supervisor_armed": supervisor_arm_succeeded,
                                "downstream_armed": gazebo_arm_succeeded,
                            }, sort_keys=True) + "\n")
                    return current_epoch, True

                endpoints = _endpoint_rows(observer, "/cmd_vel_policy")
                worker_endpoint_valid = candidate_owner_is_valid(endpoints)
                (output / "worker_endpoint_identity_before_activation.json").write_text(
                    json.dumps({
                        "clock": "CLOCK_MONOTONIC",
                        "boot_id": boot_id,
                        "checked_monotonic_ns": time.monotonic_ns(),
                        "topic": "/cmd_vel_policy",
                        "observed_endpoints": endpoints,
                        "expected_worker_identity": worker_identity,
                        "supervisor_owner_gid": identity.get("gid") if identity else None,
                        "worker_pid": worker.pid if worker is not None else None,
                        "worker_process_expected": worker_process_expected,
                        "worker_process_current": (
                            worker is not None and worker.poll() is None
                            and worker_process_expected is not None
                            and is_current_process(worker.pid, worker_process_expected)
                        ),
                        "authorized": worker_endpoint_valid,
                    }, sort_keys=True, indent=2) + "\n",
                    encoding="utf-8",
                )
                if not worker_endpoint_valid:
                    raise RuntimeError("private policy publisher identity failed before activation")
                expected_worker_epoch, _ = require_worker_activation_guard(
                    phase="before_worker_input_activation"
                )
                activation_future = worker_activation_client.call_async(Trigger.Request())
                activation_deadline = time.monotonic() + 2.0
                while not activation_future.done() and time.monotonic() < activation_deadline:
                    refresh_external_abort_heartbeat()
                    _wait_for_executor(executor_thread)
                    activation_epoch, _ = require_worker_activation_guard(
                        phase="worker_input_activation_service"
                    )
                    if activation_epoch != expected_worker_epoch:
                        raise RuntimeError("simulation epoch changed during worker activation")
                if not activation_future.done():
                    raise TimeoutError("worker input-session activation service timed out")
                activation_response = activation_future.result()
                try:
                    activation_status = json.loads(activation_response.message)
                except (AttributeError, json.JSONDecodeError) as error:
                    raise RuntimeError("worker input-session activation response was malformed") from error
                if activation_response is None or activation_response.success is not True or (
                    activation_status.get("accepted") is not True
                    or activation_status.get("input_session_active") is not False
                ):
                    raise RuntimeError("worker refused one-shot input-session activation")
                with activation_trace_path.open("a", encoding="utf-8") as trace:
                    trace.write(json.dumps({
                        "event": "worker_input_activation_accepted",
                        "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
                        "monotonic_ns": time.monotonic_ns(),
                        "watchdog_epoch": expected_worker_epoch,
                        "worker_pid": worker.pid,
                        "response": activation_status,
                    }, sort_keys=True) + "\n")

                worker_readiness_client = observer.create_client(
                    Trigger, "/policy_worker/input_readiness"
                )
                bootstrap_deadline = time.monotonic() + 10.0
                bootstrap_future = None
                bootstrap_next_query = 0.0
                bootstrap_stable_since = None
                bootstrap_discard_response = False
                bootstrap_records = []
                observer.publish_goal(*goal_odom)
                observer.publish_zero_candidate()
                last_goal = time.monotonic()
                while time.monotonic() < bootstrap_deadline:
                    current_epoch, inputs_fresh = require_worker_activation_guard(
                        phase="worker_input_bootstrap", allow_startup_scan_refresh=True
                    )
                    if current_epoch != expected_worker_epoch:
                        raise RuntimeError(
                            "simulation epoch changed while worker subscriptions became ready"
                        )
                    now = time.monotonic()
                    if not inputs_fresh:
                        bootstrap_stable_since = None
                        if bootstrap_future is not None:
                            bootstrap_discard_response = True
                        bootstrap_next_query = max(bootstrap_next_query, now + 0.025)
                        refresh_external_abort_heartbeat()
                        _wait_for_executor(executor_thread)
                        continue
                    if now - last_goal >= 0.100:
                        observer.publish_goal(*goal_odom)
                        last_goal = now
                    observer.publish_zero_candidate()
                    if (bootstrap_future is None and now >= bootstrap_next_query
                            and worker_readiness_client.service_is_ready()):
                        bootstrap_future = worker_readiness_client.call_async(Trigger.Request())
                    if bootstrap_future is not None and bootstrap_future.done():
                        if bootstrap_discard_response:
                            discarded_record = {
                                "event": "worker_input_bootstrap_sample_discarded_after_scan_gap",
                                "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
                                "monotonic_ns": time.monotonic_ns(),
                                "reason": "readiness response was in flight during scan_stale",
                            }
                            bootstrap_future.result()
                            bootstrap_records.append(discarded_record)
                            with activation_trace_path.open("a", encoding="utf-8") as trace:
                                trace.write(json.dumps(discarded_record, sort_keys=True) + "\n")
                            bootstrap_future = None
                            bootstrap_discard_response = False
                            bootstrap_next_query = now + 0.025
                            continue
                        response = bootstrap_future.result()
                        try:
                            status = json.loads(response.message)
                        except (AttributeError, json.JSONDecodeError) as error:
                            raise RuntimeError(
                                "worker bootstrap-readiness response was malformed"
                            ) from error
                        if not isinstance(status, dict):
                            raise RuntimeError("worker bootstrap-readiness response was not an object")
                        record = {
                            "event": "worker_input_bootstrap_sample",
                            "phase": "before_initial_amcl_refresh",
                            "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
                            "monotonic_ns": time.monotonic_ns(),
                            "observer_epoch": observer.clock_rewinds,
                            "watchdog_epoch": current_epoch,
                            "service_success": response.success is True,
                            "status": status,
                        }
                        bootstrap_records.append(record)
                        with activation_trace_path.open("a", encoding="utf-8") as trace:
                            trace.write(json.dumps(record, sort_keys=True) + "\n")
                        if (status.get("input_session_active") is False
                                and status.get("reason") not in (None, "input_session_not_activated")):
                            raise RuntimeError(
                                "worker input-session initialization failed: "
                                + str(status.get("reason"))
                            )
                        worker_epoch = status.get("worker_epoch")
                        if (status.get("input_session_active") is True
                                and type(worker_epoch) is not int):
                            raise RuntimeError("worker bootstrap status has no valid epoch")
                        if (worker_epoch is not None and not worker_readiness_epoch_matches(
                                status, observer.clock_rewinds, current_epoch
                        )):
                            raise RuntimeError(
                                "worker-local epoch does not match the fresh simulation epoch"
                            )
                        if worker_input_session_crossed_boundary(status):
                            raise RuntimeError(
                                "worker bootstrap status reports an epoch or localization boundary"
                            )
                        bootstrap_ready = worker_input_bootstrap_ready(
                            status, observer.clock_rewinds, current_epoch,
                            now_monotonic_s=time.monotonic(),
                            max_age_s=MAX_AGE_S,
                        )
                        if bootstrap_ready:
                            bootstrap_stable_since = (
                                now if bootstrap_stable_since is None else bootstrap_stable_since
                            )
                            if now - bootstrap_stable_since >= 0.100:
                                break
                        else:
                            bootstrap_stable_since = None
                        bootstrap_future = None
                        bootstrap_next_query = now + 0.025
                    refresh_external_abort_heartbeat()
                    _wait_for_executor(executor_thread)
                else:
                    raise TimeoutError(
                        "worker did not observe fresh scan, odometry and map goal data, "
                        "with matched localization subscriptions, before the AMCL update"
                    )
                result["worker_input_bootstrap"] = {
                    "ready_before_amcl_refresh": True,
                    "worker_epoch": expected_worker_epoch,
                    "stable_interval_s": 0.100,
                    "sample_count": sum(
                        row.get("event") == "worker_input_bootstrap_sample"
                        for row in bootstrap_records
                    ),
                    "trace_path": str(activation_trace_path),
                    "last_status": bootstrap_records[-1]["status"],
                    "diagnostic_only_not_arm_authorization": True,
                }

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
            if policy_mode:
                if not initial_refresh["success"]:
                    raise RuntimeError("worker input activation requires a fresh AMCL measurement")
                initial_measurement = initial_refresh.get("measurement")
                watchdog = observer.watchdog
                if (not isinstance(initial_measurement, dict)
                        or initial_measurement.get("valid") is not True
                        or watchdog is None or watchdog.state != "zero_only"
                        or not watchdog.wheel_targets_zero
                        or observer.clock_rewinds != watchdog.epoch
                        or initial_measurement.get("epoch") != watchdog.epoch
                        or supervisor_arm_succeeded or gazebo_arm_succeeded):
                    raise RuntimeError(
                        "worker input activation lacks fresh same-epoch localization and "
                        "a disarmed zero-target downstream watchdog"
                    )
                input_readiness_deadline = time.monotonic() + 10.0
                input_readiness_future = None
                input_readiness_next_query = 0.0
                worker_inputs_stable_since = None
                input_readiness_discard_response = False
                worker_input_readiness_records = []
                while time.monotonic() < input_readiness_deadline:
                    current_epoch, inputs_fresh = require_worker_activation_guard(
                        phase="worker_input_localized_readiness",
                        allow_startup_scan_refresh=True,
                    )
                    if current_epoch != expected_worker_epoch:
                        raise RuntimeError("simulation epoch changed while worker inputs became ready")
                    now = time.monotonic()
                    if not inputs_fresh:
                        worker_inputs_stable_since = None
                        if input_readiness_future is not None:
                            input_readiness_discard_response = True
                        input_readiness_next_query = max(input_readiness_next_query, now + 0.025)
                        refresh_external_abort_heartbeat()
                        _wait_for_executor(executor_thread)
                        continue
                    if now - last_goal >= 0.100:
                        observer.publish_goal(*goal_odom)
                        last_goal = now
                    observer.publish_zero_candidate()
                    if (input_readiness_future is None and now >= input_readiness_next_query
                            and worker_readiness_client.service_is_ready()):
                        input_readiness_future = worker_readiness_client.call_async(Trigger.Request())
                    if input_readiness_future is not None and input_readiness_future.done():
                        if input_readiness_discard_response:
                            discarded_record = {
                                "event": "worker_input_readiness_sample_discarded_after_scan_gap",
                                "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
                                "monotonic_ns": time.monotonic_ns(),
                                "reason": "readiness response was in flight during scan_stale",
                            }
                            input_readiness_future.result()
                            worker_input_readiness_records.append(discarded_record)
                            with activation_trace_path.open("a", encoding="utf-8") as trace:
                                trace.write(json.dumps(discarded_record, sort_keys=True) + "\n")
                            input_readiness_future = None
                            input_readiness_discard_response = False
                            input_readiness_next_query = now + 0.025
                            continue
                        response = input_readiness_future.result()
                        try:
                            status = json.loads(response.message)
                        except (AttributeError, json.JSONDecodeError) as error:
                            raise RuntimeError("worker input-readiness response was malformed") from error
                        record = {
                            "event": "worker_input_readiness_sample",
                            "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
                            "monotonic_ns": time.monotonic_ns(),
                            "observer_epoch": observer.clock_rewinds,
                            "watchdog_epoch": current_epoch,
                            "service_success": response.success is True,
                            "status": status,
                        }
                        worker_input_readiness_records.append(record)
                        with activation_trace_path.open("a", encoding="utf-8") as trace:
                            trace.write(json.dumps(record, sort_keys=True) + "\n")
                        if (status.get("input_session_active") is False
                                and status.get("reason") not in (None, "input_session_not_activated")):
                            raise RuntimeError(
                                "worker input-session initialization failed: "
                                + str(status.get("reason"))
                            )
                        worker_epoch = status.get("worker_epoch")
                        if (status.get("input_session_active") is True
                                and type(worker_epoch) is not int):
                            raise RuntimeError("worker input-readiness response has no valid epoch")
                        if (worker_epoch is not None and not worker_readiness_epoch_matches(
                                status, observer.clock_rewinds, current_epoch
                        )):
                            raise RuntimeError(
                                "worker-local epoch does not match the fresh simulation epoch"
                            )
                        if worker_input_session_crossed_boundary(status):
                            raise RuntimeError(
                                "worker input status reports an epoch or localization boundary"
                            )
                        status_checked = status.get("checked_monotonic_s")
                        status_age_s = (
                            time.monotonic() - status_checked
                            if type(status_checked) in (int, float)
                            and math.isfinite(status_checked) else math.inf
                        )
                        ready = bool(response.success is True and status.get("ready") is True
                                     and worker_readiness_epoch_matches(
                                         status, observer.clock_rewinds, current_epoch
                                     )
                                     and 0.0 <= status_age_s <= MAX_AGE_S
                                     and status.get("localization_required") is True
                                     and status.get("has_valid_localization") is True
                                     and status.get("localization_reason") == "valid")
                        if ready:
                            worker_inputs_stable_since = (
                                now if worker_inputs_stable_since is None
                                else worker_inputs_stable_since
                            )
                            if now - worker_inputs_stable_since >= 0.100:
                                break
                        else:
                            worker_inputs_stable_since = None
                            watchdog = observer.watchdog
                            remaining_s = input_readiness_deadline - time.monotonic()
                            if (remaining_s > 0.100
                                    and 0.0 <= status_age_s <= MAX_AGE_S
                                    and watchdog is not None and observer.clock_sim is not None
                                    and worker_amcl_pose_needs_refresh(status, MAX_AGE_S)
                                    and localization_refresh_retry_is_allowed(
                                        localization_required=True,
                                        has_valid_localization=False,
                                        localization_reason="localization_measurement_stale_or_future",
                                        localization_detail="amcl_pose_not_observed",
                                        request_pending=False,
                                        previous_request_acknowledged=last_localization_refresh_acknowledged,
                                        attempts=localization_refresh_attempts,
                                        current_sim_s=observer.clock_sim,
                                        last_request_sim_s=last_localization_refresh_sim_s,
                                        supervisor_armed=supervisor_arm_succeeded,
                                        downstream_armed=gazebo_arm_succeeded,
                                        watchdog_state=watchdog.state,
                                        wheel_targets_zero=watchdog.wheel_targets_zero,
                                        epoch_matches=worker_readiness_epoch_matches(
                                            status, observer.clock_rewinds, watchdog.epoch,
                                        ),
                                        sensor_state_fresh=inputs_fresh,
                                    )):
                                localization_refresh_sequence += 1
                                localization_refresh_attempts += 1
                                result["localization_refresh_attempts"] = localization_refresh_attempts
                                refresh = _request_fresh_amcl_measurement(
                                    observer, executor_thread, localizer_update_client, readiness_client,
                                    trace_path=localization_refresh_trace_path,
                                    boot_id=boot_id, request_id=localization_refresh_sequence,
                                    keepalive=refresh_external_abort_heartbeat,
                                    is_disarmed=lambda: (
                                        not supervisor_arm_succeeded and not gazebo_arm_succeeded
                                    ),
                                    timeout_s=min(1.5, remaining_s),
                                )
                                last_localization_refresh_sim_s = refresh["request_sim_s"]
                                last_localization_refresh_acknowledged = refresh["service_acknowledged"]
                                if refresh["success"]:
                                    last_localization_pose_source_sim_s = refresh["measurement"]["source_sim_s"]
                        input_readiness_future = None
                        input_readiness_next_query = time.monotonic() + 0.025
                    refresh_external_abort_heartbeat()
                    _wait_for_executor(executor_thread)
                else:
                    raise TimeoutError(
                        "worker did not establish fresh current-epoch localized inputs "
                        "within 10 seconds after the verified no-motion AMCL update"
                    )
                result["worker_input_session_readiness"] = {
                    "activated": True,
                    "worker_epoch": expected_worker_epoch,
                    "stable_interval_s": 0.100,
                    "sample_count": sum(
                        row.get("event") == "worker_input_readiness_sample"
                        for row in worker_input_readiness_records
                    ),
                    "trace_path": str(activation_trace_path),
                    "last_status": worker_input_readiness_records[-1]["status"],
                }
        # Any AMCL service ACK is only a trigger result. A timed-out attempt
        # remains disarmed; bounded retries require a recoverable supervisor
        # diagnostic plus fresh sensors, current epoch and zero watchdog targets.
        if policy_mode:
            worker_stable_since = None
            worker_activation_deadline = None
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
                    worker_activation_deadline = None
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
                        if worker_activation_deadline is None:
                            worker_activation_deadline = now + 5.0
                        candidate_rows = tuple(observer.candidate_rows)
                        if any(v < 0.0 or v > policy_max_linear_mps
                               or abs(w) > policy_max_angular_radps
                               for _, _, v, w, _ in candidate_rows):
                            raise RuntimeError(
                                "policy candidate exceeded the bounded qualification caps"
                            )
                        current_watchdog_epoch = (
                            observer.watchdog.epoch if observer.watchdog is not None else None
                        )
                        trace_records = read_complete_policy_trace(worker_trace_path)
                        inference_state = worker_policy_inference_state(
                            trace_records, expected_epoch=current_watchdog_epoch
                        )
                        if inference_state["hard_failure"]:
                            raise RuntimeError(
                                "policy worker reached a fail-closed readiness state before "
                                f"candidate verification: {inference_state}"
                            )
                        if inference_state["state"] == "applied_current_epoch":
                            if worker_inference_deadline is None:
                                decision_monotonic_s = (
                                    inference_state["decision_monotonic_ns"] / 1_000_000_000.0
                                )
                                worker_inference_deadline = max(now, decision_monotonic_s) + 5.0
                            policy_prearm_inference = find_applied_nonzero_candidate(
                                trace_records, candidate_rows,
                                now_wall_s=now, max_age_s=MAX_AGE_S,
                                expected_epoch=current_watchdog_epoch,
                            )
                            if policy_prearm_inference is not None:
                                break
                            if now >= worker_inference_deadline:
                                raise TimeoutError(
                                    "no fresh nonzero candidate correlated with a current-epoch "
                                    "applied policy decision within 5 seconds after inference "
                                    "readiness"
                                )
                        elif worker_inference_deadline is None:
                            if now >= worker_activation_deadline:
                                raise TimeoutError(
                                    "worker did not reach a current-epoch applied policy decision "
                                    "within 5 seconds of stable publisher ownership "
                                    f"(latest worker state: {inference_state})"
                                )
                        elif now >= worker_inference_deadline:
                            raise TimeoutError(
                                "worker stopped providing a current-epoch applied policy "
                                "decision before a fresh nonzero candidate was observed "
                                f"(latest worker state: {inference_state})"
                            )
                else:
                    worker_stable_since = None
                    worker_activation_deadline = None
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
        # Full collection is confined to this verified disarmed phase, before
        # the independent heartbeat lease starts. Later arm readiness is rechecked.
        collection_window.begin_disarmed(
            controls_disarmed=not supervisor_arm_succeeded and not gazebo_arm_succeeded
        )
        if navigation_episode or exercise_external_abort_guard:
            heartbeat_snapshot_path = output / "independent_abort.heartbeat.json"
            if heartbeat_snapshot_path.exists():
                raise FileExistsError("refusing to overwrite heartbeat evidence snapshot")
            heartbeat_runtime_directory = create_live_heartbeat_directory()
            external_abort_heartbeat = Path(heartbeat_runtime_directory.name) / "heartbeat.json"
            result["heartbeat_storage"] = {
                "kind": "private_tmpfs_live_state", "clock": "CLOCK_MONOTONIC",
                "boot_id": boot_id, "runtime_path": str(external_abort_heartbeat),
                "evidence_snapshot": str(heartbeat_snapshot_path),
                "snapshot_exported": False,
            }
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
        # Prepare the exact correlated stop response path while still disarmed.
        # This read-only empty probe cannot arm or latch the watchdog.
        stop_client_executable = (
            Path(get_package_prefix("robot_aplus_simulation")) /
            "lib/robot_aplus_simulation/watchdog_stop_client"
        )
        prepared_stop_client = PreparedStopClient(
            stop_client_executable, STOP_EVENT, output, env
        )
        stop_client_ready_deadline = time.monotonic() + 4.0
        while not prepared_stop_client.ready():
            if time.monotonic() >= stop_client_ready_deadline:
                raise TimeoutError("prepared native stop client readiness timed out")
            refresh_external_abort_heartbeat()
            observer.publish_zero_candidate()
            _wait_for_executor(executor_thread)
        handoff("stop_client_identity_enqueue", receipt_writer.submit,
                output / "gazebo_stop_client_identity.json", {
                    "pid": prepared_stop_client.process.pid,
                    "process_identity": prepared_stop_client.identity,
                    "boot_id": boot_id, "service": STOP_EVENT,
                    "trace_path": str(prepared_stop_client.trace_path),
                    "read_only_probe_completed_before_arm": True,
                    "retry_count": 0,
                })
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
        trusted_localization_publishers = None
        if amcl_goal_assistance_enabled:
            for readiness_record in reversed(readiness_records):
                measurement = readiness_record.get("localization_measurement")
                if (readiness_record.get("has_valid_localization") is True
                        and isinstance(measurement, dict)
                        and measurement.get("valid") is True):
                    map_gid = measurement.get("map_transform_publisher_gid")
                    pose_gid = measurement.get("amcl_pose_publisher_gid")
                    if isinstance(map_gid, str) and isinstance(pose_gid, str):
                        trusted_localization_publishers = (map_gid, pose_gid)
                        break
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
        if (len(owner) != 1 or not is_authorized_endpoint(owner, identity["gid"], final_command_type)
                or not candidate_owner_is_valid(candidate)):
            raise RuntimeError("command ownership changed before explicit supervisor arm")
        if stamped_final_commands:
            native_pid = observer.watchdog.process_id
            verifier_namespace = os.readlink("/proc/self/ns/time")
            clock_namespaces = {
                role: os.readlink(f"/proc/{pid}/ns/time")
                for role, pid in (("supervisor", supervisor.pid), ("watchdog", native_pid))
            }
            if any(namespace != verifier_namespace for namespace in clock_namespaces.values()):
                raise RuntimeError("stamped final commands require a shared monotonic time namespace")
            (output / "command_source_clock_identity.json").write_text(
                json.dumps({"clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
                            "verifier": verifier_namespace, **clock_namespaces,
                            "supervisor_pid": supervisor.pid, "watchdog_pid": native_pid},
                           indent=2) + "\n", encoding="utf-8",
            )
        if nav2_mode and observer.goal_rows:
            raise RuntimeError("Nav2 goal was published before the explicit safety arm sequence")
        if nav2_mode and navigation_episode and any(
            row[4] != 0.0 or row[5] != 0.0 for row in observer.nav2_command_rows
        ):
            raise RuntimeError("Nav2 produced a nonzero candidate before the explicit arm sequence")
        candidate_endpoint_verified = candidate
        if prearm_only:
            if policy_mode:
                require_fresh_policy_prearm_candidate("prearm_only_acceptance")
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
                **({"policy_dds_transport": transport_receipt} if transport_receipt is not None else {}),
                "software_render_threads": software_render_threads,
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
        observer.require_preparation_contacts_clear()
        if policy_mode:
            require_fresh_policy_prearm_candidate("before_supervisor_arm_request")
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
        if prepared_stop_client is None or not prepared_stop_client.ready():
            raise RuntimeError("prepared correlated stop path unavailable before explicit arm")
        if (arm_client_process is None or arm_client_process.poll() is not None
                or arm_client_trigger_path is None or arm_client_trigger_path.exists()
                or not is_current_process(arm_client_process.pid, arm_client_process_expected)):
            raise RuntimeError("pre-warmed native Gazebo arm client identity changed before explicit arm")
        refresh_external_abort_heartbeat()
        if (policy_command_deadline_ns is not None
                and policy_command_deadline_ns - time.monotonic_ns() <= COMMAND_DRAIN_NS):
            raise RuntimeError("policy deadline expired before live arm token publication")
        observer.require_preparation_contacts_clear()
        if policy_mode:
            require_fresh_policy_prearm_candidate("before_native_arm_token")
        def prepare_scheduled_stop(expected_state):
            nonlocal scheduled_stop_ns
            schedule_client = observer.create_client(
                SetParametersAtomically, "/command_safety_supervisor/set_parameters_atomically"
            )
            schedule_delay_s = scheduled_pulse_coordination_delay_s(
                pulse_duration_s, is_qualification=qualify_motion_envelope,
            )
            scheduled_stop_ns = time.monotonic_ns() + round(schedule_delay_s * 1_000_000_000)
            scheduled_start_wall = (
                scheduled_stop_ns / 1e9 - (pulse_duration_s or 0.5)
                - (0.7 if bridge_loss_trial else 0.0)
            )
            supervisor_deadline_ns = scheduled_stop_ns - (700_000_000 if bridge_loss_trial else 0)

            def keep_schedule_zero():
                nonlocal last_goal
                refresh_external_abort_heartbeat()
                now = time.monotonic()
                if now - last_goal >= 0.10:
                    observer.publish_goal(*goal_odom)
                    observer.publish_zero_candidate()
                    last_goal = now
                failures = observer.freshness_failures(allow_leased=True)
                if failures or observer.watchdog is None or observer.watchdog.state != expected_state:
                    raise RuntimeError("scheduled stop preparation lost readiness: " + ",".join(failures))

            ok, _ = _request_gazebo_service(
                SCHEDULE_STOP_SERVICE, "gz.msgs.StringMsg", f'data: "{scheduled_stop_ns}"',
                str(scheduled_stop_ns), env=env, timeout_ms=1000, boot_id=boot_id,
                trace_path=output / "gazebo_service_calls.jsonl",
                executor_thread=executor_thread, refresh_heartbeat=keep_schedule_zero,
            )
            if not ok or not schedule_client.service_is_ready():
                raise RuntimeError("scheduled stop downstream acknowledgement or ROS endpoint missing")
            parameter = Parameter(SCHEDULED_STOP_PARAMETER, value=supervisor_deadline_ns)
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
                "deadline_ns": scheduled_stop_ns, "command_deadline_ns": supervisor_deadline_ns,
                "motion_allowed_wall_s": scheduled_start_wall,
                "confirmed_ns": time.monotonic_ns(), "epoch": observer.watchdog.epoch,
                "supervisor_pid": supervisor.pid, "watchdog_pid": observer.watchdog.process_id,
            }, indent=2), encoding="utf-8")
            return scheduled_start_wall, keep_schedule_zero

        # Schedule RPC setup can stall the simulation before it accepts new commands.
        # Complete the guarded control's two acknowledgements before enabling the native lease.
        if bridge_loss_trial:
            members = [process_identity_snapshot(row["pid"])
                       for row in _process_group_members(launch.pid)
                       if "__node:=" + COMMAND_BRIDGE_NAME in row["command_line"]]
            executable = Path(get_package_prefix("ros_gz_bridge")) / "lib/ros_gz_bridge/parameter_bridge"
            bridge_identity = select_command_bridge(
                members, launch_pid=launch.pid, executable=str(executable.resolve()),
                command_node=COMMAND_BRIDGE_NAME, feedback_pids=set(),
                excluded_pids={observer.watchdog.process_id, supervisor.pid, external_abort.pid},
            )
            bridge_fd = os.pidfd_open(bridge_identity["pid"])
            if not _same_process_is_running(bridge_identity):
                raise RuntimeError("command bridge identity changed before guarded arm")
            write_json_atomic(output / "fault_bridge_identity.json", bridge_identity)
        if guarded_scheduled_rotation:
            scheduled_start_wall, _ = prepare_scheduled_stop("zero_only")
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
            request = SetParametersAtomically.Request(parameters=[Parameter(
                SCHEDULED_SIM_STOP_PARAMETER, value=cutoff_ns).to_parameter_msg()])
            ack_limit = time.monotonic() + 1.0
            while True:
                future = navigation_stop_client.call_async(request)
                while not future.done() and time.monotonic() < ack_limit:
                    refresh_external_abort_heartbeat()
                    _wait_for_executor(executor_thread)
                response = future.result() if future.done() else None
                parameter_result = response.result if response is not None else None
                # The independent observer can see the native lease before the
                # supervisor's next tick acknowledges it. A clear refusal leaves
                # the immutable cutoff unset and motion still inhibited.
                if (parameter_result is None or parameter_result.successful
                        or not parameter_result.reason.endswith("(arm_context_not_ready)")
                        or time.monotonic() >= ack_limit):
                    break
                refresh_external_abort_heartbeat()
                _wait_for_executor(executor_thread)
                current = observer.watchdog
                if (time.monotonic() >= ack_limit or current is None
                        or current.state != "leased" or current.epoch != status.epoch
                        or current.process_id != status.process_id
                        or observer.freshness_failures(allow_leased=True)):
                    break
            observed_watchdog = observer.watchdog
            observed_clock = observer.clock_sim_ns
            ack_checks = {
                "response_accepted": parameter_result is not None and parameter_result.successful,
                "clock_before_cutoff": observed_clock is not None and observed_clock < cutoff_ns,
                "watchdog_leased": observed_watchdog is not None and observed_watchdog.state == "leased",
                "watchdog_epoch_matches": observed_watchdog is not None and observed_watchdog.epoch == status.epoch,
                "watchdog_process_matches": observed_watchdog is not None and observed_watchdog.process_id == status.process_id,
            }
            # Evaluate freshness only after the original response and epoch predicates pass.
            freshness = observer.freshness_failures(allow_leased=True) if all(ack_checks.values()) else None
            ack_checks["feedback_fresh"] = freshness is not None and not any(
                failure != "wheel_target_nonzero" or not policy_mode for failure in freshness
            )
            if not all(ack_checks.values()):
                result["terminal_cutoff_rejection"] = {
                    "requested_monotonic_ns": requested_ns,
                    "checked_monotonic_ns": time.monotonic_ns(),
                    "response_done": future.done(),
                    "response_received": response is not None,
                    "response_reason": getattr(parameter_result, "reason", None),
                    "clock_sim_ns": observed_clock,
                    "cutoff_sim_ns": cutoff_ns,
                    "watchdog_state": getattr(observed_watchdog, "state", None),
                    "watchdog_epoch": getattr(observed_watchdog, "epoch", None),
                    "watchdog_process_id": getattr(observed_watchdog, "process_id", None),
                    "expected_watchdog_epoch": status.epoch,
                    "expected_watchdog_process_id": status.process_id,
                    "checks": ack_checks,
                    "freshness_failures": freshness,
                }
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
            if terminal_drain_zero_only:
                zero_session_observation = ZeroCommandSessionObservation(
                    trace_path, terminal_command_drain,
                )
                # This observes an already explicitly armed ZERO-only fixture.
                # Pending writer coverage never supplies an authorization.
                coverage_deadline = time.monotonic() + MAX_AGE_S
                next_zero_candidate_at = 0.0
                while True:
                    refresh_external_abort_heartbeat()
                    now = time.monotonic()
                    if now >= next_zero_candidate_at:
                        observer.publish_zero_candidate()
                        next_zero_candidate_at = now + 0.02
                    zero_session_observation.poll()
                    coverage_failures = observer.freshness_failures(allow_leased=True)
                    if (coverage_failures or observer.watchdog is None
                            or observer.watchdog.state != "leased"
                            or not observer.watchdog.wheel_targets_zero):
                        raise RuntimeError(
                            "zero-only session trace catch-up lost native readiness: "
                            + ",".join(coverage_failures)
                        )
                    if zero_session_observation.has_initial_evidence:
                        break
                    if time.monotonic() >= coverage_deadline:
                        break
                    if zero_session_observation.has_readable_backlog:
                        executor_thread.require_healthy()
                    else:
                        _wait_for_executor(executor_thread)
                zero_session_observation.require_initial_evidence()
                receipt_writer.submit(
                    output / "supervisor_session_initial_observation.json",
                    zero_session_observation.snapshot(),
                )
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
            if not guarded_scheduled_rotation:
                scheduled_start_wall, keep_schedule_zero = prepare_scheduled_stop("leased")
            while time.monotonic() < scheduled_start_wall:
                if guarded_scheduled_rotation:
                    refresh_external_abort_heartbeat()
                    observer.publish_zero_candidate()
                else:
                    keep_schedule_zero()
                _wait_for_executor(executor_thread)
        if pulse_duration_s > 0.0:
            if bounded_policy_stop:
                pulse_started_wall = policy_deadline_started_ns / 1e9
                pulse_deadline = policy_command_deadline_ns / 1e9
            else:
                pulse_started_wall = (
                    scheduled_start_wall if bridge_loss_trial and scheduled_start_wall is not None
                    else time.monotonic()
                )
                pulse_deadline = (scheduled_stop_ns / 1e9 if scheduled_stop_ns is not None
                                  else pulse_started_wall + pulse_duration_s)
            if bridge_loss_trial:
                fault_window = MotionFaultWindow(
                    boot_id, observer.watchdog.epoch, observer.watchdog.process_id,
                    scheduled_start_wall, scheduled_start_wall + 1.5,
                    early_source_deadline_ns=140_000_000,
                    observation_deadline_wall_s=scheduled_stop_ns / 1e9,
                )
                pulse_deadline = fault_window.deadline_wall_s
            next_candidate = pulse_started_wall
            while time.monotonic() < pulse_deadline:
                refresh_external_abort_heartbeat()
                if bridge_loss_trial and not policy_mode:
                    # Start the already-authorized bounded command as soon as the
                    # scheduled release opens. Waiting for the observer executor
                    # before this first candidate can consume the 900 ms plateau
                    # window under WSL scheduling delays.
                    now = time.monotonic()
                    if next_candidate <= now < pulse_deadline:
                        failures = [failure for failure in observer.freshness_failures(allow_leased=True)
                                    if failure != "wheel_target_nonzero"]
                        if failures or observer.watchdog.state != "leased":
                            raise RuntimeError(
                                "readiness/watchdog failed before bounded rotation candidate: "
                                + ",".join(failures)
                            )
                        observer.publish_zero_candidate(pulse_linear_mps, pulse_angular_radps)
                        next_candidate = now + 0.04
                _wait_for_executor(executor_thread)
                now = time.monotonic()
                if now >= pulse_deadline:
                    break
                if now - last_goal >= 0.10:
                    observer.publish_goal(*goal_odom)
                    last_goal = now
                if bridge_loss_trial:
                    if now > scheduled_start_wall + .9:
                        raise RuntimeError("no fresh joint plateau within 900 ms; bridge retained")
                    fault_window.require_progress(
                        observer.watchdog, observer.freshness_failures(allow_leased=True), now_wall_s=now,
                    )
                    truth, odometry = fault_samples(
                        tuple(observer.watchdog_rows), tuple(observer.odom_rows), boot_id=boot_id,
                        epoch=fault_window.epoch, watchdog_pid=fault_window.watchdog_pid,
                        start_wall_s=scheduled_start_wall - .1,
                    )
                    plateau = plateau_evidence(truth, odometry, now_wall_s=time.monotonic())
                    if plateau is not None:
                        final_owners = _endpoint_rows(observer, "/cmd_vel")
                        owner_valid = (len(final_owners) == 1 and
                                       final_owners[0]["node"] == "command_safety_supervisor")
                        bridge_current = _same_process_is_running(bridge_identity)
                        abort_live = external_abort.poll() is None
                        fault_now = time.monotonic()
                        fault_window.require_injection(
                            fault_now, plateau, has_owner=owner_valid,
                            has_live_abort=abort_live, has_deadline_ack=True,
                            has_pidfd_identity=bridge_current,
                        )
                        fault_window.mark_injection(fault_now)
                        signal.pidfd_send_signal(bridge_fd, signal.SIGSTOP)
                        ack_deadline = fault_now + .05
                        while time.monotonic() < ack_deadline:
                            current = process_identity_snapshot(bridge_identity["pid"])
                            if current["start_ticks"] == bridge_identity["start_ticks"] and current["state"] == "T":
                                fault_window.has_suspension_confirmed = True
                                break
                            refresh_external_abort_heartbeat()
                            time.sleep(.001)
                        if not fault_window.has_suspension_confirmed:
                            raise RuntimeError("bridge suspension not confirmed")
                        handoff("bridge_fault_enqueue", receipt_writer.submit, output / "bridge_fault.json", {
                            "boot_id": boot_id, "origin_wall_s": fault_now, "bridge": bridge_identity,
                            "suspension_confirmed_wall_s": time.monotonic(), "plateau": plateau,
                            "command_deadline_wall_s": fault_window.deadline_wall_s,
                            "observation_deadline_wall_s": fault_window.observation_deadline_wall_s,
                        })
                        break
                if (not policy_mode and not bridge_loss_trial
                        and next_candidate <= time.monotonic() < pulse_deadline):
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
            episode_arm_event = _read_benchmark_arm_event(
                watchdog_trace_path,
                expected_boot_id=boot_id,
                expected_epoch=start_status.epoch,
                expected_process_id=start_status.process_id,
                refresh_heartbeat=refresh_external_abort_heartbeat,
            )
            episode_start_sim_s = episode_arm_event["sim_ns"] / 1_000_000_000.0
            observer.require_preparation_contacts_clear(
                arm_wall_s=episode_arm_event["monotonic_ns"] / 1e9)
            _, initial_watchdog_rows, _, initial_contact_rows = observer.episode_history_snapshot()
            initial_feedback = select_episode_feedback_start(
                initial_watchdog_rows, initial_contact_rows,
                episode_arm_event, expected_boot_id=boot_id,
                expected_epoch=start_status.epoch,
                expected_process_id=start_status.process_id, is_zero_only=terminal_drain_zero_only,
            )
            initial_feedback_failures = episode_current_feedback_failures(
                observer.freshness_failures(allow_leased=True), is_zero_only=terminal_drain_zero_only)
            if initial_feedback_failures:
                raise RuntimeError("current feedback stale at episode initialization: "
                                   + ",".join(initial_feedback_failures))
            receipt_writer.submit(output / "episode_initial_feedback.json", {
                "clock": "CLOCK_MONOTONIC", "boot_id": boot_id,
                "native_arm_monotonic_ns": episode_arm_event["monotonic_ns"],
                "native_arm_sim_ns": episode_arm_event["sim_ns"],
                "watchdog_row_index": initial_feedback.watchdog_row_index,
                "contact_row_index": initial_feedback.contact_row_index,
                "first_observed_status_sim_s": initial_feedback.first_status.simulation_time_s,
                "first_observed_status_source_wall_s": initial_feedback.first_status.source_wall_s,
                "latest_status_sim_s_at_setup": start_status.simulation_time_s,
                "metrics_history_only_not_live_authorization": True,
            })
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
            episode_wall_start = initial_feedback.arm_wall_s
            next_watchdog_row = initial_feedback.watchdog_row_index
            next_contact_row = 0
            next_odometry_row = 0
            episode_feedback_history = EpisodeFeedbackHistory(
                episode_arm_event, expected_boot_id=boot_id, expected_epoch=episode_epoch,
                expected_process_id=watchdog_process_id, timeout_sim_s=episode_timeout_sim_s,
                is_zero_only=terminal_drain_zero_only)
            episode_velocity_history = EpisodeVelocityHistory(
                start_sim_s=episode_start_sim_s, arm_wall_s=episode_wall_start)
            episode_contact_history = EpisodeContactHistory(episode_wall_start)
            zero_checked_commands = 0
            loop_wall_limit = time.monotonic() + 880.0
            def require_episode_progress():
                def measure_progress_check(name, operation):
                    if observer_diagnostics is None:
                        return operation()
                    return observer_diagnostics.measure(
                        "harness_progress_" + name, operation,
                    )

                if measure_progress_check(
                    "policy_worker_liveness",
                    lambda: policy_mode and (worker is None or worker.poll() is not None),
                ):
                    raise RuntimeError("policy worker exited during navigation episode")
                if measure_progress_check(
                    "localization_process_liveness",
                    lambda: uses_localization and (nav2_launch is None or nav2_launch.poll() is not None),
                ):
                    raise RuntimeError("Nav2 bringup exited during navigation episode")
                if nav2_mode:
                    if measure_progress_check(
                        "nav2_rejection_latch",
                        lambda: observer.nav2_command_path_failed,
                    ):
                        raise RuntimeError("Nav2 command adapter rejected an active command")
                    latest_statuses = measure_progress_check(
                        "nav2_latest_action_status",
                        lambda: (observer.nav2_action_status_rows[-1][1]
                                 if observer.nav2_action_status_rows else ()),
                    )
                    if measure_progress_check(
                        "nav2_abort_status",
                        lambda: any(status == 6 for _, status in latest_statuses),
                    ):
                        raise RuntimeError("Nav2 NavigateToPose action entered ABORTED state")
                    if measure_progress_check(
                        "nav2_goal_acceptance",
                        lambda: (observer.nav2_goal_published
                                 and not any(status in {1, 2, 3, 4} for _, status in latest_statuses)
                                 and now - last_goal > 10.0),
                    ):
                        raise TimeoutError("Nav2 did not accept the published goal within 10 wall seconds")
                if measure_progress_check(
                    "candidate_envelope_latch",
                    lambda: observer.candidate_envelope_violation,
                ):
                    raise RuntimeError("policy candidate exceeded the benchmark motion envelope")
                if measure_progress_check(
                    "final_command_envelope_latch",
                    lambda: observer.final_command_envelope_violation,
                ):
                    raise RuntimeError("supervisor output exceeded the benchmark motion envelope")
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
                        episode_terminal_timing = episode_feedback_history.pilot_terminal_timing(
                            deadline_ns=navigation_pilot_deadline_ns,
                            accepted_wall_s=time.monotonic())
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
                    zero_session_observation.poll()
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
                # Snapshot before sampling its validation time. Publishing above
                # can yield while the observer receives the terminal status.
                timeout_status = observer.watchdog
                terminal_timeout = (
                    timeout_status is not None
                    and timeout_status.state == "episode_timeout"
                )
                terminal_timeout_valid = terminal_timeout and watchdog_episode_timeout_is_valid(
                    timeout_status,
                    expected_boot_id=boot_id,
                    expected_epoch=episode_epoch,
                    expected_process_id=watchdog_process_id,
                    episode_start_sim_s=episode_start_sim_s,
                    timeout_sim_s=episode_timeout_sim_s,
                )
                failures = episode_current_feedback_failures(
                    observer.freshness_failures(allow_leased=True), is_zero_only=terminal_drain_zero_only)
                if terminal_timeout and terminal_timeout_valid:
                    failures = [
                        failure for failure in failures
                        if failure != "watchdog_unsafe_state:episode_timeout"
                    ]
                if (failures == ["map_odom_tf_invalid_or_unsynchronized"]
                        and amcl_goal_assistance_enabled
                        and trusted_localization_publishers is not None
                        and readiness_client is not None
                        and readiness_client.service_is_ready()
                        and supervisor.poll() is None
                        and is_current_process(supervisor.pid, expected_process)):
                    crosscheck = {
                        "clock": "CLOCK_MONOTONIC",
                        "requested_monotonic_ns": time.monotonic_ns(),
                        "observer_failure": "map_odom_tf_invalid_or_unsynchronized",
                        "observer_map_receipt_age_ms": (
                            None if not observer.map_odom_history else
                            round((time.monotonic() - observer.map_odom_history[-1].received_wall_s) * 1000.0, 3)
                        ),
                        "supervisor_pid": supervisor.pid,
                    }
                    readiness_future = readiness_client.call_async(Trigger.Request())
                    crosscheck_deadline = time.monotonic() + 0.030
                    while not readiness_future.done() and time.monotonic() < crosscheck_deadline:
                        refresh_external_abort_heartbeat()
                        _wait_for_executor(
                            executor_thread, timeout_s=min(0.005, max(0.0, crosscheck_deadline - time.monotonic()))
                        )
                    runtime_status = None
                    if readiness_future.done():
                        try:
                            readiness_response = readiness_future.result()
                            if readiness_response is not None:
                                runtime_status = json.loads(readiness_response.message)
                                crosscheck["readiness_service_success"] = bool(readiness_response.success)
                        except (RuntimeError, ValueError, TypeError, json.JSONDecodeError) as error:
                            crosscheck["query_error"] = type(error).__name__
                    else:
                        readiness_future.cancel()
                        crosscheck["query_timed_out"] = True
                    if runtime_status is not None:
                        runtime_measurement = runtime_status.get("localization_measurement")
                        crosscheck["runtime_localization_reason"] = runtime_status.get("localization_reason")
                        crosscheck["runtime_localization_valid"] = runtime_status.get("has_valid_localization") is True
                        if isinstance(runtime_measurement, dict):
                            received_ns = runtime_measurement.get("map_transform_received_monotonic_ns")
                            crosscheck["runtime_map_receipt_age_ms"] = (
                                round((time.monotonic_ns() - received_ns) / 1_000_000.0, 3)
                                if type(received_ns) is int else None
                            )
                            crosscheck["runtime_epoch"] = runtime_measurement.get("epoch")
                            crosscheck["runtime_map_publisher_gid"] = runtime_measurement.get(
                                "map_transform_publisher_gid"
                            )
                        if supervisor_localization_measurement_is_current(
                            runtime_status, now_monotonic_ns=time.monotonic_ns(),
                            expected_epoch=episode_epoch, observer_sim_s=(
                                observer.clock_sim if observer.clock_sim is not None else math.nan
                            ), expected_map_publisher_gid=trusted_localization_publishers[0],
                            expected_pose_publisher_gid=trusted_localization_publishers[1],
                            max_future_s=amcl_transform_tolerance_s + 0.000001,
                        ):
                            failures = []
                            crosscheck["decision"] = "runtime_monitor_confirmed_fresh_source"
                        else:
                            crosscheck["decision"] = "runtime_monitor_did_not_confirm_fresh_source"
                    else:
                        crosscheck["decision"] = "runtime_monitor_unavailable"
                    result.setdefault("localization_freshness_crosschecks", []).append(crosscheck)
                if (failures or observer.watchdog is None
                        or observer.watchdog.state not in {"leased", "episode_timeout"}
                        or (terminal_timeout and not terminal_timeout_valid)):
                    raise RuntimeError("readiness/watchdog failed during navigation episode: "
                                       + ",".join(failures))
                if observer_diagnostics is None:
                    require_episode_progress()
                else:
                    observer_diagnostics.measure(
                        "harness_post_freshness_checks", require_episode_progress,
                    )
                # Fresh inputs, owner processes and command limits were checked above.
                # Report that completed progress before the next pose-processing phase;
                # the same strict lease validator rejects any already-missed heartbeat.
                refresh_external_abort_heartbeat(checkpoint_name="validated_navigation_feedback")
                snapshot_wall, rows_snapshot, odometry_snapshot, contact_snapshot = (
                    observer.episode_history_snapshot(watchdog_cursor=next_watchdog_row,
                        odometry_cursor=next_odometry_row, contact_cursor=next_contact_row))
                episode_contact_history.extend(contact_snapshot)
                next_contact_row += len(contact_snapshot)
                episode_velocity_history.extend(odometry_snapshot, first_row_index=next_odometry_row,
                                                snapshot_wall_s=snapshot_wall)
                next_odometry_row += len(odometry_snapshot)
                for receipt_wall, raw in rows_snapshot:
                    if is_navigation_pilot and round(receipt_wall * 1e9) >= navigation_pilot_deadline_ns:
                        break  # Batch captured across the scheduled stop boundary.
                    sample = observe_episode_feedback(monitor=episode_monitor,
                        feedback=episode_feedback_history, velocities=episode_velocity_history,
                        contacts=episode_contact_history, receipt_wall_s=receipt_wall,
                        raw=raw, snapshot_wall_s=snapshot_wall)
                    if sample is None:
                        break  # Leave this row pending until bounded odometry coverage arrives.
                    next_watchdog_row += 1
                    status, update = sample.status, sample.update
                    if status.state == "episode_timeout":
                        episode_native_timeout_observed = True
                        if any((linear != 0.0 or angular != 0.0)
                               for command_wall, linear, angular in observer.final_rows
                               if command_wall >= status.source_wall_s):
                            raise RuntimeError("nonzero final command was observed after downstream episode timeout")
                    episode_update = update
                    episode_samples.append(sample.csv_row())
                    if update.outcome is not None:
                        # Reconcile anything already appended while the batch was processed.
                        terminal_snapshot_wall, _, terminal_odometry, terminal_contacts = observer.episode_history_snapshot(
                            watchdog_cursor=next_watchdog_row, odometry_cursor=next_odometry_row,
                            contact_cursor=next_contact_row)
                        episode_contact_history.extend(terminal_contacts)
                        next_contact_row += len(terminal_contacts)
                        episode_velocity_history.extend(terminal_odometry,
                            first_row_index=next_odometry_row, snapshot_wall_s=terminal_snapshot_wall)
                        next_odometry_row += len(terminal_odometry)
                        episode_contact_history.require_terminal_reconciled(receipt_wall, update.outcome)
                        episode_terminal_timing = EpisodeTerminalTiming(
                            episode_wall_start, receipt_wall, time.monotonic(), status.source_wall_s)
                        episode_outcome = update.outcome
                        break
                if episode_outcome is not None:
                    break
            else:
                raise TimeoutError("navigation episode exceeded 900 wall seconds before its 120 s simulation timeout")
            if episode_update is None or episode_terminal_timing is None:
                raise RuntimeError("navigation episode ended without an accepted terminal outcome")
            terminal_snapshot_wall, _, terminal_odometry, terminal_contacts = observer.episode_history_snapshot(
                watchdog_cursor=next_watchdog_row, odometry_cursor=next_odometry_row,
                contact_cursor=next_contact_row)
            episode_contact_history.extend(terminal_contacts)
            next_contact_row += len(terminal_contacts)
            episode_velocity_history.extend(terminal_odometry,
                first_row_index=next_odometry_row, snapshot_wall_s=terminal_snapshot_wall)
            next_odometry_row += len(terminal_odometry)
            episode_contact_history.require_terminal_reconciled(
                navigation_pilot_deadline_ns / 1e9 if episode_outcome == "pilot_window_elapsed"
                else episode_terminal_timing.observation_wall_s,
                episode_outcome)
            pulse_started_wall = episode_wall_start
        elif localization_loss_qualification:
            localization_fault_result = _qualify_localization_loss(
                observer, executor_thread, supervisor, nav2_launch,
                trace_path=trace_path, output=output, boot_id=boot_id,
                goal_odom=goal_odom, refresh_heartbeat=refresh_external_abort_heartbeat,
            )
        else:
            if amcl_goal_assistance_enabled and scheduled_stop_ns is None:
                zero_session_observation = ArmedZeroCommandSessionObservation(
                    trace_path, boot_id=boot_id, supervisor_pid=supervisor.pid,
                    epoch=readiness_records[-1]["epoch"],
                    post_arm_monotonic_ns=supervisor_arm_ack_ns,
                )
            observe_until = (scheduled_stop_ns / 1e9 if scheduled_stop_ns is not None
                             else time.monotonic() + zero_command_observation_s)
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
                if zero_session_observation is not None:
                    zero_session_observation.poll()
            if zero_session_observation is not None:
                zero_session_observation.poll()
                zero_session_observation.require_initial_evidence()
        if is_navigation_pilot and episode_outcome != "pilot_window_elapsed":
            # A genuine earlier terminal condition stops immediately; its trigger
            # is the actual request, not the unused future operator boundary.
            policy_command_deadline_ns = None
        if bridge_loss_trial:
            if fault_window.fault_wall_s is None:
                raise RuntimeError("bridge fault was not injected")
            while time.monotonic() < fault_window.observation_deadline_wall_s - .05:
                refresh_external_abort_heartbeat()
                now = time.monotonic()
                fault_window.require_progress(
                    observer.watchdog, observer.freshness_failures(allow_leased=True), now_wall_s=now,
                )
                truth, odometry = fault_samples(
                    tuple(observer.watchdog_rows), tuple(observer.odom_rows), boot_id=boot_id,
                    epoch=fault_window.epoch, watchdog_pid=fault_window.watchdog_pid,
                    start_wall_s=scheduled_start_wall - .1,
                )
                fault_completion = fault_window.completed_dwell(truth, odometry, verify_stopping)
                if fault_completion is not None:
                    current = process_identity_snapshot(bridge_identity["pid"])
                    if current["start_ticks"] != bridge_identity["start_ticks"] or current["state"] != "T":
                        raise RuntimeError("command bridge suspension was lost during dwell")
                    break
                _wait_for_executor(executor_thread)
            else:
                raise RuntimeError("bridge loss did not establish a complete physical dwell")
        if (guarded_scheduled_zero or guarded_scheduled_rotation) and not bridge_loss_trial:
            # Let the pre-acknowledged native scheduler establish the first zero
            # observation before the correlated cleanup stop can overwrite attribution.
            native_stop_deadline_ns = scheduled_stop_ns + 850_000_000
            native_trace_path = output / "watchdog.jsonl"
            while time.monotonic_ns() < native_stop_deadline_ns:
                refresh_external_abort_heartbeat()
                if observer.watchdog is not None and observer.watchdog.state not in {
                    "leased", "emergency_stop",
                }:
                    raise RuntimeError("competing native stop during the scheduled rotation")
                with native_trace_path.open(encoding="utf-8") as stream:
                    native_prefix = [json.loads(line) for line in stream if line.endswith("\n")]
                scheduled_latch = next((
                    row for row in native_prefix if row.get("event") == "scheduled_stop_latched"
                    and (row.get("boot_id"), row.get("pid"), row.get("epoch"), row.get("state"))
                    == (boot_id, observer.watchdog.process_id, observer.watchdog.epoch, str(scheduled_stop_ns))
                ), None) if observer.watchdog is not None else None
                if scheduled_latch is not None and any(
                    row.get("event") == "rotation_guard_pose"
                    and row.get("sequence", 0) > scheduled_latch["sequence"]
                    and (row.get("boot_id"), row.get("pid"), row.get("epoch"), row.get("sim_ns"))
                    == (boot_id, scheduled_latch["pid"], scheduled_latch["epoch"], scheduled_latch["sim_ns"])
                    and row.get("wheel_targets_zero") is True for row in native_prefix
                ):
                    break
                _wait_for_executor(executor_thread)
            else:
                raise RuntimeError("native scheduler did not establish wheel zero before cleanup")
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
        if prepared_stop_client is None:
            raise RuntimeError("correlated native stop client was not prepared before arm")
        prepared_stop_client.send(event_id)
        stop_reply_deadline = time.monotonic() + 2.25
        while prepared_stop_client.process.poll() is None:
            refresh_external_abort_heartbeat()
            _wait_for_executor(executor_thread)
            if time.monotonic() >= stop_reply_deadline:
                raise TimeoutError("prepared correlated stop client missed its bounded response")
        stop_response = prepared_stop_client.result()
        if bridge_loss_trial:
            # Native correlated E-stop has acknowledged and latched. Only now can
            # the owned bridge resume and receive normal launch cleanup signals.
            signal.pidfd_send_signal(bridge_fd, signal.SIGCONT)
        handoff("stop_rpc_receipt_enqueue", receipt_writer.submit,
                output / "correlated_stop_response.json", {
                    "event": "gazebo_service_completed",
                    "transport": "gazebo_native_prepared",
                    "event_id": event_id, "clock": "CLOCK_MONOTONIC",
                    "boot_id": boot_id, "caller_pid": os.getpid(),
                    "service_pid": prepared_stop_client.process.pid,
                    "service": STOP_EVENT, "message_type": "gz.msgs.StringMsg",
                    "timeout_ms": 1500, "retry_count": 0,
                    "sent_monotonic_ns": prepared_stop_client.sent_ns,
                    "returncode": prepared_stop_client.process.returncode,
                    "response": stop_response, "success": True,
                })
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
        executor_thread.stop_and_shutdown(timeout_sec=2.0)
        (output / "observer_executor_lifecycle.json").write_text(
            json.dumps(executor_thread.lifecycle_record(), indent=2), encoding="utf-8")
        executor = None
        executor_thread = None
        if navigation_episode:
            # Stop observation may reveal additional contacts; receipt membership stays
            # anchored to the latched terminal boundary, never to report construction.
            terminal_snapshot_wall, _, terminal_odometry, terminal_contacts = observer.episode_history_snapshot(
                watchdog_cursor=next_watchdog_row, odometry_cursor=next_odometry_row,
                contact_cursor=next_contact_row)
            episode_contact_history.extend(terminal_contacts)
            next_contact_row += len(terminal_contacts)
            episode_velocity_history.extend(terminal_odometry,
                first_row_index=next_odometry_row, snapshot_wall_s=terminal_snapshot_wall)
            next_odometry_row += len(terminal_odometry)
            episode_contact_history.require_terminal_reconciled(
                navigation_pilot_deadline_ns / 1e9 if episode_outcome == "pilot_window_elapsed"
                else episode_terminal_timing.observation_wall_s,
                episode_outcome)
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
        with (output / "watchdog.jsonl").open(encoding="utf-8") as stream:
            watchdog_trace_rows = [json.loads(line) for line in stream if line.strip()]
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
        rotation_guard_evidence = None
        bridge_fault_evidence = None
        if bridge_loss_trial:
            with trace_path.open(encoding="utf-8") as stream:
                supervisor_events = [json.loads(line) for line in stream if line.endswith("\n")]
            # The independently identified command bridge remained suspended
            # throughout dwell. Supervisor drain/latch cannot reach the plant.
            isolated_supervisor_events = [
                row for row in supervisor_events
                if row.get("event") not in {"scheduled_stop_latched", "scheduled_stop_drain"}
            ]
            bridge_fault_evidence = verify_fault_attribution(
                fault_window, watchdog_events=watchdog_trace_rows,
                supervisor_events=isolated_supervisor_events,
                completed_wall_s=fault_completion["completed_wall_s"],
                stop_metrics=fault_completion["metrics"], source_deadline_ns=140_000_000,
            )
        if scheduled_stop_ns is not None and not bridge_loss_trial:
            schedule_proof = json.loads((output / "scheduled_stop.json").read_text(encoding="utf-8"))
            if guarded_scheduled_rotation:
                from robot_aplus_rl.motion_fault_qualification import verify_scheduled_rotation_trace
                rotation_guard_evidence = verify_scheduled_rotation_trace(
                    watchdog_trace_rows, schedule_proof,
                )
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
        if bridge_loss_trial:
            terminal_trigger_wall = fault_window.fault_wall_s
            terminal_trigger_source = "command_bridge_loss"
        terminal_timeout_event = None
        if navigation_episode and episode_native_timeout_observed:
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
        if bridge_loss_trial:
            # During the injected outage this ROS topic is upstream of the
            # stopped bridge. Enforce the authorization deadline here and
            # prove effective zero on the native wheel trace.
            authorization_ns = round(fault_window.deadline_wall_s * 1e9)
            if any(row.get("event") == "cmd_vel_publish_call"
                   and row.get("monotonic_ns", 0) >= authorization_ns
                   and (row.get("linear_x") or row.get("angular_z")) for row in supervisor_events):
                raise RuntimeError("bridge-loss trial exceeded the command authorization deadline")
            from robot_aplus_rl.motion_fault_qualification import verify_bridge_loss_wheel_trace
            verify_bridge_loss_wheel_trace(watchdog_trace_rows, bridge_fault_evidence)
        elif (pulse_duration_s > 0.0 or navigation_episode) and nonzero_final_commands_after_terminal:
            raise RuntimeError("nonzero final command was observed after the terminal trigger")
        if terminal_command_drain is not None:
            from robot_aplus_rl.terminal_command_window import (
                read_terminal_supervisor_events, verify_terminal_drain,
            )
            terminal_supervisor_events = read_terminal_supervisor_events(
                trace_path, terminal_command_drain)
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
                if zero_session_observation is not None:
                    zero_session_observation.poll()
                    zero_session_observation.require_terminal_evidence()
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
                   EPISODE_TRAJECTORY_COLUMNS,
                   episode_samples)
        result.update({
            "result": "PASS",
            "amcl_goal_assistance_enabled": amcl_goal_assistance_enabled,
            "zero_command_observation_wall_s": zero_command_observation_s,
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
                "nav2" if nav2_mode else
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
            "supervisor_session_observation": (
                zero_session_observation.snapshot()
                if zero_session_observation is not None else None
            ),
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
                "wall_elapsed_s": episode_terminal_timing.wall_elapsed_s,
                "terminal_receipt_monotonic_s": episode_terminal_timing.observation_wall_s,
                "terminal_accepted_monotonic_s": episode_terminal_timing.accepted_wall_s,
                "terminal_status_source_monotonic_s": episode_terminal_timing.source_wall_s,
                "run_wall_elapsed_s_including_stop_and_reporting": time.monotonic() - episode_wall_start,
                "contact_association": "observed_receipt_order; source contact time and transport completeness unknown",
                "velocity_association": "latest_causal; closed observed prefix; all intervening samples checked",
                "native_timeout_observed": episode_native_timeout_observed,
                "native_arm_to_timeout_wall_s": (
                    (terminal_timeout_event["monotonic_ns"] - episode_arm_event["monotonic_ns"]) / 1e9
                    if terminal_timeout_event is not None else None),
                "contact_first_unexpected_receipt_monotonic_s": (
                    episode_contact_history.first_unexpected_receipt_ns / 1e9
                    if episode_contact_history.first_unexpected_receipt_ns is not None else None),
                "contact_transport_completeness_verified": False,
                "contact_source_time_used": False,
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
            **({"bridge_fault_evidence": bridge_fault_evidence}
               if bridge_fault_evidence is not None else {}),
            **({"rotation_guard_evidence": rotation_guard_evidence}
               if rotation_guard_evidence is not None else {}),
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
            "rendering_backend": rendering_backend,
            "software_render_threads": software_render_threads,
            "command_source_deadline_ns": (
                int(env["ROBOT_APLUS_SOURCE_DEADLINE_NS"]) if stamped_final_commands else None
            ),
            **({"policy_dds_transport": transport_receipt} if transport_receipt is not None else {}),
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
            "policy_prearm_gate_checks": list(policy_prearm_gate_checks),
            "simulation_time_s": observer.clock_sim if observer is not None else None,
            "supervisor_session_observation": (
                zero_session_observation.snapshot()
                if zero_session_observation is not None else None
            ),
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
        if bridge_fd is not None:
            if fault_window is not None and fault_window.fault_wall_s is not None and result.get("result") != "PASS":
                # Termination cannot release a queued actuator command on a failed run.
                try:
                    signal.pidfd_send_signal(bridge_fd, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            os.close(bridge_fd)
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
        if prepared_stop_client is not None:
            try:
                prepared_stop_client.close_pipe_and_log()
                if prepared_stop_client.process.poll() is None:
                    _stop_process_group(
                        prepared_stop_client.process, output / "gazebo_stop_client.cleanup.json"
                    )
            except Exception as exc:
                (output / "gazebo_stop_client.cleanup.error.txt").write_text(
                    repr(exc), encoding="utf-8"
                )
        if worker is not None and worker.poll() is None:
            try:
                _stop_process_group(worker, output / "worker.cleanup.json")
            except Exception as exc:
                (output / "worker.cleanup.error.txt").write_text(repr(exc), encoding="utf-8")
        if worker_log is not None:
            worker_log.close()
        if executor_thread is not None:
            try:
                executor_thread.stop_and_shutdown(timeout_sec=2.0)
            except Exception as exc:
                (output / "observer_executor_shutdown.error.txt").write_text(
                    repr(exc), encoding="utf-8"
                )
                result["observer_executor_shutdown_error"] = repr(exc)
                result["result"] = "FAIL"
                artifact_failure = exc
            (output / "observer_executor_lifecycle.json").write_text(
                json.dumps(executor_thread.lifecycle_record(), indent=2), encoding="utf-8")
        has_live_executor_thread = executor_thread is not None and executor_thread.is_alive()
        if observer is not None and not has_live_executor_thread:
            try:
                _write_csv(output / "contact_events.csv",
                           ("receipt_monotonic_s", "topic", "pair_index", "collision_a",
                            "collision_b", "unexpected_robot_contact"), observer.contact_rows)
                _write_csv(output / "episode_trajectory.csv",
                           EPISODE_TRAJECTORY_COLUMNS,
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
                _write_csv(output / "map_odom_samples.csv",
                           ("receipt_wall_s", "stamp_sim_s", "x_m", "y_m", "yaw_rad", "epoch"),
                           observer.map_odom_rows)
                with (output / "transform_alignment_events.json").open("x", encoding="utf-8") as stream:
                    json.dump({
                        "events": observer.tf_alignment_rows,
                        "fallback_count": observer.tf_alignment_fallback_count,
                        "records_omitted": observer.tf_alignment_records_omitted,
                        "capacity": 256,
                        "persistence": "Memory-only bounded diagnostic events, exported after stop",
                    }, stream, indent=2)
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
        if rclpy.ok() and not has_live_executor_thread:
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
                    simulator_exit_verified = True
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
        if heartbeat_runtime_directory is not None:
            try:
                if external_abort is not None and external_abort.poll() is None:
                    raise RuntimeError("abort monitor still alive before heartbeat-state cleanup")
                if external_abort_heartbeat is not None and external_abort_heartbeat.exists():
                    snapshot = json.loads(external_abort_heartbeat.read_text(encoding="utf-8"))
                    write_json_atomic(output / "independent_abort.heartbeat.json", snapshot)
                    result["heartbeat_storage"]["snapshot_exported"] = True
            except Exception as exc:
                result["result"] = "FAIL"
                result["heartbeat_storage_export_error"] = repr(exc)
                if artifact_failure is None:
                    artifact_failure = exc
            finally:
                heartbeat_runtime_directory.cleanup()
        if collection_window is not None:
            # Never resume cyclic collection while control ownership is live.
            controls_inactive = (
                (not supervisor_arm_succeeded and not gazebo_arm_succeeded
                 or simulator_exit_verified)
                and (supervisor is None or supervisor.poll() is not None)
                and not has_live_executor_thread
            )
            try:
                collection_window.finish(controls_inactive=controls_inactive)
            except Exception as exc:
                result["result"] = "FAIL"
                result["collection_restoration_error"] = repr(exc)
                if artifact_failure is None:
                    artifact_failure = exc
            collection_record = collection_window.record()
            result["collection_window"] = collection_record
            with (output / "control_window_collection.json").open("x", encoding="utf-8") as stream:
                json.dump(collection_record, stream, indent=2)
        if observer_diagnostics is not None:
            if has_live_executor_thread:
                result["observer_timing_export"] = "NOT RUN: executor still active"
                result["result"] = "FAIL"
            else:
                try:
                    observer_diagnostics.close()
                    result["observer_timing_export"] = str(observer_diagnostics.output)
                except Exception as exc:
                    result["result"] = "FAIL"
                    result["observer_timing_export_error"] = repr(exc)
                    if artifact_failure is None:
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


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=DEFAULT_SCENARIO_MANIFEST_PATH)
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
    parser.add_argument("--rendering-backend", choices=("auto", "wsl_d3d12"), default="auto")
    parser.add_argument("--software-render-threads", type=int, choices=(0, 2), default=0)
    parser.add_argument("--prearm-dds-profile-sha256",
                        help="exact installed DDS XML hash for diagnostic disarmed PPO/SAC validation")
    parser.add_argument("--validation-dds-profile-sha256",
                        help="installed DDS XML hash for full matched PPO/SAC validation episodes")
    parser.add_argument("--nav2-params", "--localization-params", dest="nav2_params", type=Path,
                        default=DEFAULT_NAV2_PARAMS_PATH,
                        help="full Nav2 parameters or the frozen AMCL-only localization profile")
    parser.add_argument("--checkpoint", type=Path)
    parser.add_argument("--expected-sha256")
    parser.add_argument("--policy-max-linear-mps", type=float, default=0.02)
    parser.add_argument("--policy-max-angular-radps", type=float, default=0.04)
    parser.add_argument(
        "--policy-goal-approach-tolerance-m", type=float,
        help="stricter policy/supervisor approach target; episode success radius remains manifest-defined",
    )
    parser.add_argument("--benchmark-navigation", action="store_true")
    parser.add_argument("--navigation-episode", action="store_true")
    parser.add_argument("--terminal-drain-zero-only", action="store_true",
                        help="no goal/policy: qualify Nav2 or AMCL zero-only terminal drain through native120s timeout")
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
    parser.add_argument("--zero-command-observation-s", type=float, default=OBSERVE_S,
                        help="1 to 120 wall seconds; expansion requires the AMCL zero-only abort-guard fixture")
    parser.add_argument("--episode-timeout-sim-s", type=float, default=120.0)
    parser.add_argument("--benchmark-plan", type=Path)
    parser.add_argument("--benchmark-entry-id")
    return parser


def main() -> None:
    args = build_parser().parse_args()
    print(json.dumps(run(
        args.manifest, args.scenario_id, args.output,
        pulse_duration_s=args.pulse_duration_s, pulse_linear_mps=args.pulse_linear_mps,
        pulse_angular_radps=args.pulse_angular_radps, algorithm=args.algorithm,
        checkpoint=args.checkpoint, expected_sha256=args.expected_sha256,
        navigation_method=args.navigation_method,
        nav2_params_file=args.nav2_params, nav2_composed=args.nav2_composed,
        retain_nav2_behavior_plugins=args.retain_nav2_behavior_plugins,
        qualification_scan_hz=args.qualification_scan_hz,
        rendering_backend=args.rendering_backend,
        software_render_threads=args.software_render_threads,
        prearm_dds_profile_sha256=args.prearm_dds_profile_sha256,
        validation_dds_profile_sha256=args.validation_dds_profile_sha256,
        policy_max_linear_mps=args.policy_max_linear_mps,
        policy_max_angular_radps=args.policy_max_angular_radps,
        policy_goal_approach_tolerance_m=args.policy_goal_approach_tolerance_m,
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
        zero_command_observation_s=args.zero_command_observation_s,
        terminal_drain_zero_only=args.terminal_drain_zero_only,
        benchmark_plan_path=args.benchmark_plan,
        benchmark_entry_id=args.benchmark_entry_id,
    ), indent=2))


if __name__ == "__main__":
    main()
