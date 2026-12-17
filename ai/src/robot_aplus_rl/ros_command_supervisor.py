"""ROS command process. Owns the final Twist publisher and a steady-clock watchdog."""

from dataclasses import replace
from hashlib import sha256
from pathlib import Path
from time import monotonic, monotonic_ns, thread_time_ns
import os
import json
import math
import sys

from geometry_msgs.msg import Twist, TwistStamped
from std_msgs.msg import String
import rclpy
from rclpy.signals import SignalHandlerOptions
from robot_aplus_rl.ros_shutdown import spin_until_stopped
from robot_aplus_rl.command_owner_identity import process_identity
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.msg import SetParametersResult
from std_srvs.srv import Trigger

from robot_aplus_rl.command_trace import trace_event, trace_close
from robot_aplus_rl.diagnostic_ptrace import authorize_optional_ptracer
from robot_aplus_rl.runtime_timing import RuntimeTimingRecorder
from robot_aplus_rl.command_supervisor import (
    COMMAND_FRAME,
    FINAL_TOPIC,
    POLICY_TOPIC,
    CommandSafetySupervisor,
    PolicyCommand,
    StopReason,
)
from robot_aplus_rl.config import load_env_config
from robot_aplus_rl.offline_control import Velocity
from robot_aplus_rl.scan_observation import ScanMount
from robot_aplus_rl.ros_policy_inputs import RosPolicyInputs, stamp_seconds

SOURCE_DEADLINE_ENV = "ROBOT_APLUS_SOURCE_DEADLINE_NS"
WATCHDOG_PERIOD = 0.05
SCHEDULED_STOP_PARAMETER = "scheduled_stop_monotonic_ns"
SCHEDULED_SIM_STOP_PARAMETER = "scheduled_stop_simulation_ns"
SCHEDULED_SIM_STOP_MAX_LEAD_NS = 120_000_000_000
SCHEDULED_STOP_MAX_LEAD_NS = 3_000_000_000
COMMAND_DRAIN_NS = 50_000_000


class CommandSupervisorNode(Node):
    def __init__(self, *, diagnostics=None) -> None:
        super().__init__("command_safety_supervisor")
        self._runtime_diagnostics = diagnostics
        if any(self.resolve_topic_name(topic) != topic for topic in (POLICY_TOPIC, FINAL_TOPIC)):
            raise ValueError("safety command routes must not be remapped")
        # Resolve first-use logging resources before the watchdog can receive a command.
        logging_started_ns = monotonic_ns()
        self.get_logger().info("command safety supervisor initializing")
        trace_event("startup_logger_ready", elapsed_ns=monotonic_ns() - logging_started_ns)
        safety_goal_topic = self.declare_parameter("safety_goal_topic", "/goal_pose").value
        config = load_env_config()
        benchmark_navigation_enabled = self.declare_parameter(
            "benchmark_navigation_enabled", False
        ).value is True
        policy_goal_approach_tolerance = self.declare_parameter(
            "policy_goal_approach_tolerance_m", config.goal_tolerance
        ).value
        if (type(policy_goal_approach_tolerance) is not float
                or not math.isfinite(policy_goal_approach_tolerance)
                or not 0.0 < policy_goal_approach_tolerance <= config.goal_tolerance):
            raise ValueError("policy goal approach tolerance must be positive and no larger than the task tolerance")
        if (policy_goal_approach_tolerance < config.goal_tolerance
                and (safety_goal_topic != "/goal_pose" or not benchmark_navigation_enabled)):
            raise ValueError(
                "a tighter policy goal approach requires the benchmark policy goal interface"
            )
        goal_tolerance = self.declare_parameter("safety_goal_tolerance_m", config.goal_tolerance).value
        if type(goal_tolerance) is not float or (
            goal_tolerance != config.goal_tolerance
            and (safety_goal_topic != "/policy_safety/goal_pose"
                 or not 0.24 <= goal_tolerance <= config.goal_tolerance)
        ):
            raise ValueError("only the isolated Nav2 safety goal can use the smaller pilot radius")
        self._safety = CommandSafetySupervisor(
            config, goal_approach_tolerance_m=(
                goal_tolerance if safety_goal_topic == "/policy_safety/goal_pose"
                else policy_goal_approach_tolerance
            ),
            mount=ScanMount(is_positive_infinity_no_return=self.declare_parameter("laser_inf_is_no_return", False).value is True),
        )
        self._inputs = RosPolicyInputs(
            self, monitor_gazebo_clock=True, goal_topic=safety_goal_topic
        )
        self._candidate = None
        self._last_reason = None
        self._last_clock_epoch = 0
        self._last_tick_started_at = monotonic()
        self._tick_sequence = 0
        self._publish_sequence = 0
        self._downstream_state = None
        self._downstream_at = None
        self._downstream_status_valid = False
        self._downstream_wheel_targets_zero = None
        self._downstream_epoch = None
        self._downstream_boot_id = None
        self._downstream_pid = None
        self._downstream_status_version = 0
        self._downstream_callback_sequence = 0
        self._downstream_callback_trace_enabled = bool(os.environ.get("ROBOT_APLUS_TRACE_PATH"))
        try:
            self._local_boot_id = Path("/proc/sys/kernel/random/boot_id").read_text(
                encoding="ascii"
            ).strip()
        except OSError:
            self._local_boot_id = None
        self._supervisor_session_active = False
        self._awaiting_downstream_lease = False
        self._candidate_valid_after = None
        self._arm_started_at = None
        self._arm_clock_epoch = None
        self._arm_downstream_identity = None
        self._arm_downstream_epoch = None
        self._arm_status_version = 0
        self._scheduled_stop_ns = 0
        self._requires_simulation_stop = os.getenv("ROBOT_APLUS_REQUIRE_SIMULATION_STOP") == "1"
        self._terminal_cutoff_confirmed = not self._requires_simulation_stop
        self._scheduled_sim_stop_ns = 0
        self._scheduled_sim_stop_epoch = None
        self._scheduled_stop_latched = False
        if os.getenv("ROBOT_APLUS_ENABLE_SCHEDULED_STOP") == "1" or self._requires_simulation_stop:
            self.declare_parameter(SCHEDULED_STOP_PARAMETER, 0)
            self.declare_parameter(SCHEDULED_SIM_STOP_PARAMETER, 0)
            self.add_on_set_parameters_callback(self._set_scheduled_stop)
        source_deadline_setting = os.environ.get(SOURCE_DEADLINE_ENV)
        self._source_stamps_enabled = source_deadline_setting is not None
        try:
            self._source_deadline_ns = (
                int(source_deadline_setting) if source_deadline_setting is not None else 0
            )
        except ValueError as error:
            raise ValueError(f"{SOURCE_DEADLINE_ENV} must be an integer") from error
        if self._source_deadline_ns < 0:
            raise ValueError(f"{SOURCE_DEADLINE_ENV} must not be negative")
        if self._source_stamps_enabled and not self._local_boot_id:
            raise RuntimeError("stamped final commands require the local boot identity")
        final_message = TwistStamped if self._source_stamps_enabled else Twist
        self._publisher = self.create_publisher(final_message, FINAL_TOPIC, 1)
        identity_path = os.environ.get("ROBOT_APLUS_OWNER_IDENTITY")
        if identity_path:
            from robot_aplus_rl.command_owner_identity import publisher_gid, process_identity
            identity = {**process_identity(os.getpid()), "gid": publisher_gid(self._publisher)}
            with open(identity_path, "x", encoding="utf-8") as file:
                json.dump(identity, file)
        self.create_subscription(TwistStamped, POLICY_TOPIC, self._on_candidate, 1)
        self.create_subscription(String, "/policy_safety/stop_request", self._on_stop_request, 10)
        self.create_subscription(
            String, "/model/robot_aplus/command_watchdog/status", self._on_downstream, 10
        )
        self.create_service(Trigger, "/policy_safety/arm", self._arm)
        self.create_service(Trigger, "/policy_safety/arm_readiness", self._arm_readiness)
        if self._requires_simulation_stop:
            self.create_service(Trigger, "/policy_safety/confirm_terminal_cutoff",
                                self._confirm_terminal_cutoff)
        self.create_service(Trigger, "/policy_safety/emergency_stop", self._emergency_stop)
        self.create_timer(WATCHDOG_PERIOD, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _scheduled_stop_context_ready(self) -> bool:
        if (
            not self._supervisor_session_active
            or self._scheduled_stop_latched
            or self._arm_clock_epoch is None
            or not self._has_exclusive_route()
        ):
            return False
        if self._downstream_state == "zero_only":
            if not self._awaiting_downstream_lease or self._downstream_wheel_targets_zero is not True:
                return False
        elif self._downstream_state == "leased":
            if self._awaiting_downstream_lease:
                return False
        else:
            return False
        feedback = self._inputs.snapshot()
        now = monotonic()
        return bool(
            not feedback.has_clock_rewound
            and feedback.clock_epoch == self._arm_clock_epoch
            and self._downstream_ready(now, feedback.epoch_started_at)
        )

    def _set_scheduled_stop(self, parameters: list[Parameter]) -> SetParametersResult:
        for parameter in parameters:
            if parameter.name == SCHEDULED_SIM_STOP_PARAMETER:
                return self._set_simulation_stop(parameters)
            if parameter.name != SCHEDULED_STOP_PARAMETER:
                continue
            deadline = parameter.value
            remaining_ns = deadline - monotonic_ns() if type(deadline) is int else 0
            if (
                len(parameters) != 1 or type(deadline) is not int
                or self._scheduled_stop_ns != 0 or self._scheduled_sim_stop_ns != 0
                or not COMMAND_DRAIN_NS < remaining_ns <= SCHEDULED_STOP_MAX_LEAD_NS
                or not self._scheduled_stop_context_ready()
            ):
                return SetParametersResult(
                    successful=False,
                    reason="scheduled stop requires a fresh, explicitly armed command session",
                )
            self._scheduled_stop_ns = deadline
            trace_event(
                "scheduled_stop_accepted", deadline_ns=deadline,
                downstream_state=self._downstream_state,
                awaiting_downstream_lease=self._awaiting_downstream_lease,
                watchdog_epoch=self._downstream_epoch,
                watchdog_pid=self._downstream_pid,
            )
        return SetParametersResult(successful=True)

    def _simulation_stop_clock_valid(self, feedback) -> bool:
        return bool(
            type(feedback.sim_time_ns) is int and feedback.sim_time_ns >= 0
            and feedback.sim_time is not None and math.isfinite(feedback.sim_time)
            and round(feedback.sim_time * 1_000_000_000) == feedback.sim_time_ns
            and not feedback.has_clock_rewound
            and feedback.clock_epoch == self._arm_clock_epoch
            and feedback.clock_publisher_count == 1
            and feedback.clock_advanced_at is not None
            and math.isfinite(feedback.clock_advanced_at)
            and 0.0 <= monotonic() - feedback.clock_advanced_at <= 0.300
        )

    def _set_simulation_stop(self, parameters: list[Parameter]) -> SetParametersResult:
        deadline = parameters[0].value
        feedback = self._inputs.snapshot()
        rejection = None
        if len(parameters) != 1 or type(deadline) is not int:
            rejection = "invalid_parameter"
        elif self._scheduled_stop_ns != 0 or self._scheduled_sim_stop_ns != 0:
            rejection = "cutoff_already_scheduled"
        elif not self._scheduled_stop_context_ready():
            rejection = "arm_context_not_ready"
        elif not self._simulation_stop_clock_valid(feedback):
            rejection = "clock_invalid"
        elif not self._safety.can_schedule_terminal_stop(monotonic(), feedback):
            rejection = "safety_feedback_invalid"
        elif not 0 < deadline - feedback.sim_time_ns <= SCHEDULED_SIM_STOP_MAX_LEAD_NS:
            rejection = "deadline_outside_window"

        if rejection is not None:
            trace_event(
                "scheduled_simulation_stop_rejected", reason=rejection,
                simulation_deadline_ns=deadline if type(deadline) is int else None,
                simulation_time_ns=feedback.sim_time_ns, epoch=feedback.clock_epoch,
            )
            return SetParametersResult(
                successful=False,
                reason=f"simulation stop requires a fresh active epoch and one immutable future cutoff ({rejection})",
            )
        self._candidate = None
        self._candidate_valid_after = monotonic()
        self._scheduled_sim_stop_ns = deadline
        self._scheduled_sim_stop_epoch = feedback.clock_epoch
        trace_event("scheduled_simulation_stop_accepted", simulation_deadline_ns=deadline,
                    simulation_time_ns=feedback.sim_time_ns, epoch=feedback.clock_epoch)
        return SetParametersResult(successful=True)

    def _confirm_terminal_cutoff(self, _request, response):
        feedback = self._inputs.snapshot()
        response.success = bool(
            self._requires_simulation_stop and not self._terminal_cutoff_confirmed
            and self._scheduled_sim_stop_ns > 0
            and self._scheduled_stop_context_ready()
            and self._simulation_stop_clock_valid(feedback)
            and self._safety.can_schedule_terminal_stop(monotonic(), feedback)
            and feedback.sim_time_ns < self._scheduled_sim_stop_ns
        )
        if response.success:
            self._candidate = None
            self._candidate_valid_after = monotonic()
            self._terminal_cutoff_confirmed = True
            trace_event("terminal_cutoff_confirmed",
                        simulation_deadline_ns=self._scheduled_sim_stop_ns,
                        simulation_time_ns=feedback.sim_time_ns, epoch=feedback.clock_epoch)
            response.message = json.dumps({
                "simulation_deadline_ns": self._scheduled_sim_stop_ns,
                "clock_epoch": feedback.clock_epoch,
                "boot_id": self._local_boot_id, "supervisor_pid": os.getpid(),
            })
        return response

    def _on_candidate(self, message: TwistStamped) -> None:
        if self._requires_simulation_stop and not self._terminal_cutoff_confirmed:
            self._candidate = None
            trace_event("candidate_rejected_terminal_cutoff_pending")
            return
        if self._scheduled_stop_latched:
            self._candidate = None
            trace_event("candidate_rejected_after_scheduled_stop")
            return
        if self._awaiting_downstream_lease:
            self._candidate = None
            trace_event("candidate_rejected_downstream_arm_pending")
            return
        twist = message.twist
        if message.header.frame_id != COMMAND_FRAME or any(
            value != 0.0 for value in (twist.linear.y, twist.linear.z, twist.angular.x, twist.angular.y)
        ):
            self._candidate = None
            return
        created_at = stamp_seconds(message.header.stamp)
        if self._candidate_valid_after is not None and created_at <= self._candidate_valid_after:
            self._candidate = None
            trace_event("candidate_rejected_before_lease_ack", created_at=created_at,
                        valid_after=self._candidate_valid_after)
            return
        self._candidate = PolicyCommand(
            Velocity(twist.linear.x, twist.angular.z), created_at
        )

    def _on_downstream(self, message: String) -> None:
        if not self._downstream_callback_trace_enabled:
            self._process_downstream_status(message)
            return

        self._downstream_callback_sequence += 1
        callback_sequence = self._downstream_callback_sequence
        callback_started_ns = monotonic_ns()
        callback_thread_cpu_started_ns = thread_time_ns()
        callback_succeeded = False
        try:
            self._process_downstream_status(message)
            callback_succeeded = True
        finally:
            callback_finished_ns = monotonic_ns()
            callback_thread_cpu_finished_ns = thread_time_ns()
            trace_event(
                "downstream_callback_timing",
                callback_sequence=callback_sequence,
                callback_started_monotonic_ns=callback_started_ns,
                callback_finished_monotonic_ns=callback_finished_ns,
                callback_elapsed_ns=callback_finished_ns - callback_started_ns,
                callback_thread_cpu_elapsed_ns=(
                    callback_thread_cpu_finished_ns - callback_thread_cpu_started_ns
                ),
                status_version=self._downstream_status_version,
                source_wall=self._downstream_at,
                watchdog_epoch=self._downstream_epoch,
                watchdog_pid=self._downstream_pid,
                status_state=self._downstream_state,
                successful=callback_succeeded,
            )

    def _process_downstream_status(self, message: String) -> None:
        tokens = message.data.split()
        self._downstream_state = tokens[0] if tokens else ""
        values = {}
        for token in tokens[1:]:
            if "=" in token:
                key, value = token.split("=", 1)
                values.setdefault(key, []).append(value)

        def single_value(name):
            entries = values.get(name, [])
            return entries[0] if len(entries) == 1 else None

        try:
            wall_value = single_value("wall")
            parsed_wall = float(wall_value) if wall_value is not None else None
            self._downstream_at = (
                parsed_wall if parsed_wall is not None and math.isfinite(parsed_wall) else None
            )
            epoch_value = single_value("epoch")
            pid_value = single_value("pid")
            self._downstream_epoch = int(epoch_value) if epoch_value is not None else None
            self._downstream_pid = int(pid_value) if pid_value is not None else None
        except (TypeError, ValueError, OverflowError):
            self._downstream_at = None
            self._downstream_epoch = None
            self._downstream_pid = None
        self._downstream_boot_id = single_value("boot")
        wheel_value = single_value("wheel_targets_zero")
        self._downstream_wheel_targets_zero = (
            True if wheel_value == "true" else False if wheel_value == "false" else None
        )
        self._downstream_status_version += 1
        self._downstream_status_valid = bool(
            self._local_boot_id
            and self._downstream_boot_id == self._local_boot_id
            and self._downstream_at is not None
            and self._downstream_epoch is not None and self._downstream_epoch >= 0
            and self._downstream_pid is not None and self._downstream_pid > 0
            and self._downstream_wheel_targets_zero is not None
        )
        trace_event(
            "downstream_status",
            state=self._downstream_state,
            source_wall=self._downstream_at,
            epoch=self._downstream_epoch,
            boot_id=self._downstream_boot_id,
            pid=self._downstream_pid,
            wheel_targets_zero=self._downstream_wheel_targets_zero,
            valid=self._downstream_status_valid,
            status_version=self._downstream_status_version,
        )

        state_is_usable = self._downstream_state in ("zero_only", "leased")
        session_identity_changed = self._supervisor_session_active and (
            not self._downstream_status_valid
            or self._arm_downstream_identity is None
            or self._downstream_pid != self._arm_downstream_identity["pid"]
            or self._downstream_boot_id != self._arm_downstream_identity["boot"]
            or self._downstream_epoch != self._arm_downstream_epoch
            or (not self._awaiting_downstream_lease and self._downstream_state != "leased")
            or (
                self._awaiting_downstream_lease
                and self._downstream_state in ("zero_only", "leased")
                and self._downstream_wheel_targets_zero is not True
            )
        )
        if not state_is_usable or not self._downstream_status_valid or session_identity_changed:
            self._candidate = None
            self._clear_arm_session()
            self._publish(self._safety.downstream_stop().velocity)

    def _downstream_process_identity(self):
        if not self._downstream_status_valid or self._downstream_pid is None:
            return None
        try:
            identity = process_identity(self._downstream_pid)
        except (OSError, ValueError, IndexError):
            return None
        if identity.get("boot") != self._downstream_boot_id:
            return None
        return identity

    def _on_stop_request(self, message: String) -> None:
        event_id = message.data
        if not event_id or len(event_id) > 64:
            return
        detected_at = monotonic()
        trace_event("stop_request_detected", event_id=event_id)
        self._candidate = None
        self._publish(self._safety.emergency_stop().velocity)
        self._clear_arm_session()
        zero_published_at = monotonic()
        self.get_logger().info(f"stop_event={event_id} stage=supervisor_detected wall={detected_at:.9f}")
        self.get_logger().info(
            f"stop_event={event_id} stage=zero_published wall={zero_published_at:.9f}"
        )

    def _downstream_ready(self, now: float, epoch_started_at: float) -> bool:
        if not (
            self._downstream_state in ("zero_only", "leased")
            and self._downstream_status_valid
            and self._downstream_at is not None
            and self._downstream_at >= epoch_started_at
            and 0.0 <= now - self._downstream_at <= 0.3
            and (self._downstream_state != "zero_only"
                 or self._downstream_wheel_targets_zero is True)
        ):
            return False
        if not self._supervisor_session_active:
            return True
        if (
            self._arm_downstream_identity is None
            or self._downstream_pid != self._arm_downstream_identity["pid"]
            or self._downstream_boot_id != self._arm_downstream_identity["boot"]
            or self._downstream_epoch != self._arm_downstream_epoch
        ):
            return False
        return self._awaiting_downstream_lease or self._downstream_state == "leased"

    def _downstream_arm_acknowledged(self, now, feedback) -> bool:
        identity = self._arm_downstream_identity
        return bool(
            self._supervisor_session_active
            and self._awaiting_downstream_lease
            and identity is not None
            and self._downstream_status_version > self._arm_status_version
            and self._downstream_state == "leased"
            and self._downstream_wheel_targets_zero is True
            and self._downstream_at is not None
            and self._arm_started_at is not None
            and self._downstream_at >= self._arm_started_at
            and self._downstream_epoch == self._arm_downstream_epoch
            and feedback.clock_epoch == self._arm_clock_epoch
            and self._downstream_ready(now, feedback.epoch_started_at)
            and self._downstream_process_identity() == identity
        )

    def _clear_arm_session(self) -> None:
        self._supervisor_session_active = False
        self._awaiting_downstream_lease = False
        self._candidate_valid_after = None
        self._arm_started_at = None
        self._arm_clock_epoch = None
        self._arm_downstream_identity = None
        self._arm_downstream_epoch = None
        self._arm_status_version = 0

    def _has_exclusive_route(self, final_publisher_count: int | None = None) -> bool:
        if final_publisher_count is None:
            final_publisher_count = self.count_publishers(FINAL_TOPIC)
        return final_publisher_count == 1 and self.count_publishers(POLICY_TOPIC) == 1

    def _runtime_arm_ready(self, now, feedback):
        return (
            self._has_exclusive_route()
            and self._downstream_state == "zero_only"
            and self._downstream_wheel_targets_zero is True
            and self._downstream_ready(now, feedback.epoch_started_at)
            and self._downstream_process_identity() is not None
        )

    def _arm_readiness(self, _request, response):
        feedback = self._inputs.snapshot()
        now = monotonic()
        response.success = self._runtime_arm_ready(now, feedback) and self._safety.can_arm(now, feedback)
        localization_measurement = None
        if feedback.is_localization_required:
            provider = getattr(self._inputs, "localization_measurement_readiness", None)
            if callable(provider):
                try:
                    candidate = provider()
                    if isinstance(candidate, dict):
                        localization_measurement = candidate
                except Exception as error:
                    # Diagnostic only: never changes the supervisor's fail-closed decision.
                    localization_measurement = {
                        "valid": False,
                        "diagnostic_error": type(error).__name__,
                    }
        response.message = json.dumps({
            "epoch": feedback.clock_epoch,
            "clock_publishers": feedback.clock_publisher_count,
            "ros_clock_publishers": feedback.ros_clock_publisher_count,
            "gazebo_clock_publishers": feedback.gazebo_clock_publisher_count,
            "localization_required": feedback.is_localization_required,
            "has_valid_localization": feedback.has_valid_localization,
            "localization_reason": feedback.localization_reason,
            "localization_measurement": localization_measurement,
            "localization_subscriptions": (
                self._inputs.localization_subscription_readiness()
                if feedback.is_localization_required else None
            ),
        })
        return response

    def _arm(self, _request, response):
        self._candidate = None
        self._publish(Velocity())
        feedback = self._inputs.snapshot()
        now = monotonic()
        ready = not self._scheduled_stop_latched and self._runtime_arm_ready(now, feedback)
        identity = self._downstream_process_identity() if ready else None
        response.success = bool(
            ready and identity is not None and self._safety.arm(now, feedback)
        )
        if response.success:
            self._supervisor_session_active = True
            self._awaiting_downstream_lease = True
            self._candidate_valid_after = None
            self._arm_started_at = now
            self._arm_clock_epoch = feedback.clock_epoch
            self._arm_downstream_identity = identity
            self._arm_downstream_epoch = self._downstream_epoch
            self._arm_status_version = self._downstream_status_version
            trace_event(
                "downstream_lease_wait_started",
                supervisor_epoch=self._arm_clock_epoch,
                watchdog_epoch=self._arm_downstream_epoch,
                watchdog_pid=identity["pid"],
                watchdog_start_ticks=identity["start_ticks"],
                status_version=self._arm_status_version,
            )
        self.get_logger().info(
            f"arm_transition wall={now:.9f} epoch={feedback.clock_epoch} "
            f"sim={feedback.sim_time} clock_publishers={feedback.clock_publisher_count} "
            f"clock_pending={feedback.has_clock_rewound} has_inputs={feedback.inputs is not None} "
            f"has_tf={feedback.has_tf} downstream={self._downstream_state} "
            f"accepted={response.success}"
        )
        trace_event("arm_transition", accepted=response.success, epoch=feedback.clock_epoch,
                    sim_time=feedback.sim_time, downstream=self._downstream_state,
                    status_wall=self._downstream_at, epoch_started_at=feedback.epoch_started_at)
        response.message = "armed; waiting for fresh inputs and command" if response.success else "arm refused"
        return response

    def _emergency_stop(self, _request, response):
        self._publish(self._safety.emergency_stop().velocity)
        self._candidate = None
        self._clear_arm_session()
        response.success = True
        response.message = "emergency stop latched until supervisor restart"
        return response

    def _measure_operation(self, name, operation, *args, **kwargs):
        diagnostics = getattr(self, "_runtime_diagnostics", None)
        if diagnostics is None:
            return operation(*args, **kwargs)
        return diagnostics.measure(name, operation, *args, **kwargs)

    def _tick(self) -> None:
        started_at = monotonic()
        tick_gap = started_at - self._last_tick_started_at
        self._tick_sequence += 1
        trace_event("timer_start", sequence=self._tick_sequence, timer_period_s=WATCHDOG_PERIOD,
                    since_prior_s=tick_gap, node="command_safety_supervisor")
        self._last_tick_started_at = started_at
        feedback = self._measure_operation("input_snapshot", self._inputs.snapshot)
        now = monotonic()
        snapshot_duration = now - started_at
        if tick_gap > 0.15 or snapshot_duration > 0.10:
            # Synchronous ROS logging stalled a measured control tick for
            # 350 ms. Keep this diagnostic on the existing asynchronous trace.
            self._measure_operation(
                "health_warning_trace", trace_event, "supervisor_health",
                evaluated_at=now, tick_gap_ms=tick_gap * 1000.0,
                snapshot_ms=snapshot_duration * 1000.0, epoch=feedback.clock_epoch,
            )
        if feedback.clock_epoch != self._last_clock_epoch:
            self.get_logger().info(
                f"clock_epoch_transition wall={now:.9f} old={self._last_clock_epoch} "
                f"new={feedback.clock_epoch} sim={feedback.sim_time}"
            )
            self._candidate = None
            self._last_clock_epoch = feedback.clock_epoch
        # Expiry uses the current monotonic clock, including any diagnostic delay.
        now = monotonic()
        final_publisher_count = None
        if self._measure_operation(
                "downstream_readiness", self._downstream_ready, now, feedback.epoch_started_at):
            if self._awaiting_downstream_lease:
                if self._downstream_arm_acknowledged(now, feedback):
                    self._awaiting_downstream_lease = False
                    self._candidate_valid_after = now
                    self._candidate = None
                    trace_event(
                        "downstream_lease_acknowledged",
                        candidate_valid_after=self._candidate_valid_after,
                        supervisor_epoch=feedback.clock_epoch,
                        watchdog_epoch=self._downstream_epoch,
                        watchdog_pid=self._downstream_pid,
                        status_wall=self._downstream_at,
                        wheel_targets_zero=self._downstream_wheel_targets_zero,
                    )
                else:
                    self._candidate = None
            command = None if self._awaiting_downstream_lease else self._candidate
            final_publisher_count = self._measure_operation(
                "final_owner_graph_count", self.count_publishers, FINAL_TOPIC)
            has_exclusive_route = self._measure_operation(
                "exclusive_route_check", self._has_exclusive_route, final_publisher_count)
            decision = self._measure_operation(
                "safety_tick", self._safety.tick,
                now, command, feedback, has_exclusive_route=has_exclusive_route,
            )
        else:
            self._candidate = None
            decision = self._safety.downstream_stop()
        if decision.reason in (
            StopReason.ROUTING_CONFLICT, StopReason.DOWNSTREAM_STOP,
            StopReason.CLOCK_FAULT, StopReason.TIMER_OVERRUN, StopReason.LOCALIZATION_FAULT,
        ):
            if self._supervisor_session_active:
                # Preserve the cause before clearing the arm epoch. Otherwise a
                # subsequent terminal guard can report clock_valid=false solely
                # because the original downstream fault already disarmed us.
                trace_event(
                    "supervisor_session_invalidated", reason=decision.reason,
                    evaluated_at=now, arm_clock_epoch=self._arm_clock_epoch,
                    epoch=feedback.clock_epoch, sim_time=feedback.sim_time,
                    clock_advanced_at=feedback.clock_advanced_at,
                    downstream_state=self._downstream_state,
                    downstream_source_at=self._downstream_at,
                    downstream_source_age_s=(
                        now - self._downstream_at
                        if self._downstream_at is not None else None
                    ),
                    watchdog_pid=self._downstream_pid,
                    watchdog_epoch=self._downstream_epoch,
                )
            self._clear_arm_session()
        self._measure_operation("publish_decision", self._publish, decision.velocity,
                                feedback=feedback, timer_sequence=self._tick_sequence,
                                publisher_count=final_publisher_count)
        inputs = feedback.inputs
        trace_event('supervisor_decision', sequence=self._tick_sequence,
                    evaluated_at=now, reason=decision.reason,
                    has_arm_authorization=self._safety.has_arm_authorization,
                    has_active_arm_session=self._supervisor_session_active,
                    candidate_created_at=self._candidate.created_at if self._candidate else None,
                    has_tf=feedback.has_tf, epoch=feedback.clock_epoch,
                    localization_required=feedback.is_localization_required,
                    has_valid_localization=feedback.has_valid_localization,
                    localization_reason=feedback.localization_reason,
                    sim_time=feedback.sim_time,
                    clock_publisher_count=feedback.clock_publisher_count,
                    ros_clock_publisher_count=feedback.ros_clock_publisher_count,
                    gazebo_clock_publisher_count=feedback.gazebo_clock_publisher_count,
                    scan_received_at=inputs.scan_stamp.received_at if inputs else None,
                    scan_sim_time=inputs.scan_stamp.sim_time if inputs else None,
                    pose_received_at=inputs.pose_stamp.received_at if inputs else None,
                    pose_sim_time=inputs.pose_stamp.sim_time if inputs else None,
                    downstream_state=self._downstream_state,
                    downstream_source_at=self._downstream_at,
                    output_linear=decision.velocity.linear,
                    output_angular=decision.velocity.angular)
        trace_event("timer_end", sequence=self._tick_sequence,
                    duration_s=monotonic()-started_at, reason=decision.reason,
                    epoch=feedback.clock_epoch, sim_time=feedback.sim_time)
        if decision.reason != self._last_reason:
            self._measure_operation(
                "safety_reason_log", self.get_logger().info,
                f"command_safety_reason={decision.reason}",
            )
            self._last_reason = decision.reason

    def _publish(self, velocity: Velocity, *, feedback=None, timer_sequence=None,
                 publisher_count: int | None = None) -> None:
        if publisher_count is None:
            publisher_count = self._measure_operation(
                "final_owner_graph_count", self.count_publishers, FINAL_TOPIC)
        if self._requires_simulation_stop and not self._terminal_cutoff_confirmed:
            velocity = Velocity()
        if self._scheduled_sim_stop_ns:
            if not self._scheduled_stop_latched:
                feedback = self._inputs.snapshot() if feedback is None else feedback
                clock_valid = (
                    self._simulation_stop_clock_valid(feedback)
                    and feedback.clock_epoch == self._scheduled_sim_stop_epoch
                )
                if not clock_valid or feedback.sim_time_ns >= self._scheduled_sim_stop_ns:
                    self._scheduled_stop_latched = True
                    self._candidate = None
                    self._safety.emergency_stop()
                    trace_event("scheduled_simulation_stop_latched",
                                simulation_deadline_ns=self._scheduled_sim_stop_ns,
                                simulation_time_ns=feedback.sim_time_ns,
                                epoch=feedback.clock_epoch, clock_valid=clock_valid)
            if self._scheduled_stop_latched:
                velocity = Velocity()
        if self._scheduled_stop_ns:
            remaining_ns = self._scheduled_stop_ns - monotonic_ns()
            if remaining_ns <= 0:
                if not self._scheduled_stop_latched:
                    self._scheduled_stop_latched = True
                    self._candidate = None
                    self._safety.emergency_stop()
                    trace_event("scheduled_stop_latched", deadline_ns=self._scheduled_stop_ns)
                velocity = Velocity()
            elif remaining_ns <= COMMAND_DRAIN_NS and (velocity.linear or velocity.angular):
                trace_event("scheduled_stop_drain", deadline_ns=self._scheduled_stop_ns)
                return
        if self._source_stamps_enabled:
            message = TwistStamped()
            message.header.frame_id = f"monotonic:{self._local_boot_id}:{os.getpid()}"
            stamp_ns = monotonic_ns()
            message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
            twist = message.twist
        else:
            message = twist = Twist()
        twist.linear.x = velocity.linear
        twist.angular.z = velocity.angular
        self._publish_sequence += 1
        fields = {"sequence": self._publish_sequence, "timer_sequence": timer_sequence,
                  "node": "command_safety_supervisor", "publisher_count": publisher_count,
                  "linear_x": velocity.linear, "angular_z": velocity.angular}
        if self._source_stamps_enabled:
            fields["source_stamp_monotonic_ns"] = stamp_ns
        trace_event("cmd_vel_publish_call", **fields)
        publish_started_ns = monotonic_ns()
        publish_cpu_started_ns = thread_time_ns()
        self._publisher.publish(message)
        publish_cpu_finished_ns = thread_time_ns()
        publish_finished_ns = monotonic_ns()
        trace_event("cmd_vel_publish_return", **fields,
                    publish_started_ns=publish_started_ns,
                    publish_finished_ns=publish_finished_ns,
                    publish_cpu_started_ns=publish_cpu_started_ns,
                    publish_cpu_finished_ns=publish_cpu_finished_ns)


def main() -> None:
    ptracer_identity = authorize_optional_ptracer()
    if ptracer_identity is not None:
        trace_event("diagnostic_ptracer_authorized", **ptracer_identity)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    if os.environ.get("ROBOT_APLUS_TRACE_PATH"):
        supervisor_source = Path(__file__).resolve()
        shutdown_source = Path(spin_until_stopped.__code__.co_filename).resolve()
        ptrace_source = Path(authorize_optional_ptracer.__code__.co_filename).resolve()
        trace_event(
            "runtime_source_provenance",
            interpreter=sys.executable,
            supervisor_source_path=str(supervisor_source),
            supervisor_source_sha256=sha256(supervisor_source.read_bytes()).hexdigest(),
            shutdown_helper_path=str(shutdown_source),
            shutdown_helper_sha256=sha256(shutdown_source.read_bytes()).hexdigest(),
            diagnostic_ptrace_source_path=str(ptrace_source),
            diagnostic_ptrace_source_sha256=sha256(ptrace_source.read_bytes()).hexdigest(),
        )
    node = None
    diagnostics = RuntimeTimingRecorder.from_environment()
    is_interrupted = False
    try:
        node = CommandSupervisorNode(diagnostics=diagnostics) if diagnostics is not None else CommandSupervisorNode()
        try:
            if diagnostics is None:
                spin_until_stopped(node)
            else:
                spin_until_stopped(node, diagnostics=diagnostics)
        except KeyboardInterrupt:
            is_interrupted = True
    finally:
        try:
            if node is not None:
                try:
                    node._candidate = None
                    node._safety.emergency_stop()
                    # SIGINT may close the ROS context asynchronously. Controlled
                    # motion stops use the correlated stop API before teardown;
                    # process loss retains the independent downstream watchdog.
                    if not is_interrupted and rclpy.ok():
                        node._publish(Velocity())
                finally:
                    try:
                        node._inputs.close()
                    finally:
                        node.destroy_node()
        finally:
            try:
                trace_event("supervisor_shutdown", is_interrupted=is_interrupted,
                            has_node=node is not None)
            finally:
                try:
                    trace_close()
                finally:
                    try:
                        if diagnostics is not None:
                            diagnostics.close()
                    finally:
                        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
