"""ROS policy process. Writes only stamped candidates to the private policy topic."""

import argparse
from dataclasses import replace
import json
import math
import os
from time import monotonic, monotonic_ns

if __name__ == "__main__":
    # Initialize Gazebo's native transport before importing the ML stack.
    # The checkpoint still loads using the original NumPy 2 environment.
    from importlib import import_module

    import_module("gz.transport13")

from geometry_msgs.msg import TwistStamped
from std_srvs.srv import Trigger
import rclpy
from rclpy.signals import SignalHandlerOptions
from robot_aplus_rl.ros_shutdown import spin_until_stopped
from robot_aplus_rl.command_trace import trace_close, trace_event, trace_visibility_barrier
from rclpy.clock import Clock, ClockType
from rclpy.node import Node

from robot_aplus_rl.command_supervisor import COMMAND_FRAME, POLICY_TOPIC
from robot_aplus_rl.config import load_env_config
from robot_aplus_rl.offline_control import ControlLimits, OfflinePolicyAdapter, Velocity
from robot_aplus_rl.policy_runtime import PolicyRuntime, PolicyType
from robot_aplus_rl.scan_observation import ScanMount
from robot_aplus_rl.ros_policy_inputs import RosPolicyInputs


def assess_input_readiness(
    feedback,
    localization_subscriptions: dict,
    localization_measurement: dict | None,
    *,
    now_monotonic_s: float,
    max_age_s: float,
) -> dict:
    """Describe current worker inputs; endpoint matching alone is not readiness."""
    failures = []
    if (type(now_monotonic_s) not in (int, float) or not math.isfinite(now_monotonic_s)
            or type(max_age_s) not in (int, float) or not math.isfinite(max_age_s)
            or max_age_s <= 0.0):
        raise ValueError("worker readiness requires finite monotonic time and positive max age")

    def age(received_at: object, label: str) -> float | None:
        if (type(received_at) not in (int, float) or not math.isfinite(received_at)):
            failures.append(f"{label}_receipt_invalid")
            return None
        result = now_monotonic_s - float(received_at)
        if result < 0.0 or result > max_age_s:
            failures.append(f"{label}_stale_or_future")
            return result
        return result

    def age_ns(received_ns: object, label: str) -> float | None:
        if type(received_ns) is not int or received_ns <= 0:
            failures.append(f"{label}_receipt_invalid")
            return None
        return age(received_ns / 1_000_000_000.0, label)

    epoch = getattr(feedback, "clock_epoch", None)
    if type(epoch) is not int or epoch < 0:
        failures.append("worker_epoch_invalid")
    if getattr(feedback, "has_clock_rewound", True) is not False:
        failures.append("worker_clock_recovery_pending")
    if getattr(feedback, "clock_publisher_count", None) != 1:
        failures.append("worker_clock_topology_unverified")
    if getattr(feedback, "ros_clock_publisher_count", None) != 1:
        failures.append("worker_ros_clock_topology_unverified")
    if getattr(feedback, "gazebo_clock_publisher_count", None) != 1:
        failures.append("worker_gazebo_clock_topology_unverified")
    sim_time = getattr(feedback, "sim_time", None)
    if (type(sim_time) not in (int, float) or not math.isfinite(sim_time) or sim_time < 0.0):
        failures.append("worker_sim_time_invalid")
    clock_age = age(getattr(feedback, "clock_advanced_at", None), "worker_clock")

    inputs = getattr(feedback, "inputs", None)
    input_ages = {"scan": None, "odometry": None}
    input_sources = None
    if inputs is None:
        failures.append("worker_inputs_unavailable")
    else:
        scan_stamp = getattr(inputs, "scan_stamp", None)
        pose_stamp = getattr(inputs, "pose_stamp", None)
        input_ages = {
            "scan": age(getattr(scan_stamp, "received_at", None), "worker_scan"),
            "odometry": age(getattr(pose_stamp, "received_at", None), "worker_odometry"),
        }
        input_sources = {
            "scan_sim_time_s": getattr(scan_stamp, "sim_time", None),
            "scan_received_monotonic_s": getattr(scan_stamp, "received_at", None),
            "odometry_sim_time_s": getattr(pose_stamp, "sim_time", None),
            "odometry_received_monotonic_s": getattr(pose_stamp, "received_at", None),
        }

    localization_required = getattr(feedback, "is_localization_required", False) is True
    localization_valid = getattr(feedback, "has_valid_localization", False) is True
    localization_reason = getattr(feedback, "localization_reason", None)
    localization_ages = {"map_transform": None, "amcl_pose": None}
    if localization_required:
        if localization_subscriptions.get("has_matched_subscriptions") is not True:
            failures.append("worker_localization_subscriptions_unmatched")
        if not localization_valid or localization_reason != "valid":
            failures.append("worker_localization_invalid")
        if not isinstance(localization_measurement, dict):
            failures.append("worker_localization_measurement_unavailable")
        else:
            if localization_measurement.get("valid") is not True:
                failures.append("worker_localization_measurement_invalid")
            if type(epoch) is int and localization_measurement.get("epoch") != epoch:
                failures.append("worker_localization_epoch_mismatch")
            localization_ages = {
                "map_transform": age_ns(
                    localization_measurement.get("map_transform_received_monotonic_ns"),
                    "worker_map_transform",
                ),
                "amcl_pose": age_ns(
                    localization_measurement.get("amcl_pose_received_monotonic_ns"),
                    "worker_amcl_pose",
                ),
            }
            if not localization_measurement.get("map_transform_publisher_gid"):
                failures.append("worker_map_transform_identity_missing")
            pose_gid = localization_measurement.get("amcl_pose_publisher_gid")
            if (not pose_gid
                    or localization_subscriptions.get("observed_pose_publisher_gid") != pose_gid):
                failures.append("worker_amcl_pose_identity_mismatch")

    return {
        "ready": not failures,
        "failures": failures,
        "worker_epoch": epoch,
        "sim_time_s": sim_time,
        "clock_age_s": clock_age,
        "clock_publisher_count": getattr(feedback, "clock_publisher_count", None),
        "ros_clock_publisher_count": getattr(feedback, "ros_clock_publisher_count", None),
        "gazebo_clock_publisher_count": getattr(feedback, "gazebo_clock_publisher_count", None),
        "has_clock_rewound": getattr(feedback, "has_clock_rewound", None),
        "has_valid_inputs": inputs is not None,
        "input_ages_s": input_ages,
        "input_sources": input_sources,
        "localization_required": localization_required,
        "has_valid_localization": localization_valid,
        "localization_reason": localization_reason,
        "localization_ages_s": localization_ages,
        "localization_measurement": localization_measurement,
        "localization_subscriptions": localization_subscriptions,
        "checked_monotonic_s": now_monotonic_s,
        "max_age_s": max_age_s,
        "diagnostic_only_not_arm_authorization": True,
    }


class PolicyWorkerNode(Node):
    def __init__(self, policy: PolicyRuntime) -> None:
        super().__init__("policy_worker")
        if self.resolve_topic_name(POLICY_TOPIC) != POLICY_TOPIC:
            raise ValueError("policy output must remain on its private topic")
        config = load_env_config()
        linear_cap = float(self.declare_parameter("qualification_max_linear_mps", 0.0).value)
        angular_cap = float(self.declare_parameter("qualification_max_angular_radps", 0.0).value)
        benchmark_navigation_enabled = self.declare_parameter(
            "benchmark_navigation_enabled", False
        ).value is True
        defer_policy_input_session = self.declare_parameter(
            "defer_policy_input_session", False
        ).value
        if type(defer_policy_input_session) is not bool:
            raise ValueError("defer_policy_input_session must be a boolean")
        goal_approach_tolerance_m = self.declare_parameter(
            "policy_goal_approach_tolerance_m", config.goal_tolerance
        ).value
        if (type(goal_approach_tolerance_m) is not float
                or not math.isfinite(goal_approach_tolerance_m)
                or not 0.0 < goal_approach_tolerance_m <= config.goal_tolerance):
            raise ValueError("policy goal approach tolerance must be positive and no larger than the task tolerance")
        if goal_approach_tolerance_m < config.goal_tolerance and not benchmark_navigation_enabled:
            raise ValueError("a tighter policy goal approach requires explicit benchmark navigation mode")
        if (linear_cap == 0.0) != (angular_cap == 0.0):
            raise ValueError("qualification linear and angular caps must be set together")
        limits = ControlLimits()
        if benchmark_navigation_enabled and linear_cap == 0.0:
            raise ValueError("benchmark navigation requires explicit policy velocity caps")
        if linear_cap != 0.0:
            max_linear_cap = 0.25 if benchmark_navigation_enabled else 0.03
            max_angular_cap = 0.7 if benchmark_navigation_enabled else 0.08
            if not (0.0 < linear_cap <= max_linear_cap
                    and 0.0 < angular_cap <= max_angular_cap):
                envelope = "DiffDrive" if benchmark_navigation_enabled else "qualification"
                raise ValueError(f"policy caps exceed the {envelope} safety envelope")
            limits = replace(limits, max_linear_velocity=linear_cap,
                             max_angular_velocity=angular_cap)
        self._defer_policy_input_session = defer_policy_input_session
        self._input_activation_requested = False
        self._input_activation_started = False
        self._input_activation_error = None
        self._config_dt = config.dt
        self._inputs = (None if defer_policy_input_session else
                        RosPolicyInputs(self, monitor_gazebo_clock=True))
        self._adapter = OfflinePolicyAdapter(
            policy, config, limits=limits,
            mount=ScanMount(is_positive_infinity_no_return=self.declare_parameter("laser_inf_is_no_return", False).value is True),
            goal_approach_tolerance_m=goal_approach_tolerance_m,
        )
        self._limits = limits
        self._goal_approach_tolerance_m = goal_approach_tolerance_m
        self._publisher = self.create_publisher(TwistStamped, POLICY_TOPIC, 1)
        identity_path = os.environ.get("ROBOT_APLUS_WORKER_IDENTITY")
        if identity_path:
            from robot_aplus_rl.command_owner_identity import process_identity, publisher_gid
            identity = {**process_identity(os.getpid()), "gid": publisher_gid(self._publisher)}
            with open(identity_path, "x", encoding="utf-8") as file:
                json.dump(identity, file)
        self._last_policy_tick = None
        self.create_service(Trigger, "/policy_worker/input_readiness", self._input_readiness)
        self.create_service(
            Trigger, "/policy_worker/trace_barrier", self._trace_barrier
        )
        if self._defer_policy_input_session:
            self.create_service(
                Trigger, "/policy_worker/activate_inputs", self._activate_inputs
            )
        self._clock_epoch = 0
        self._last_reason = None
        if self._defer_policy_input_session:
            self._timer = None
            self._activation_timer = self.create_timer(
                config.dt, self._activate_deferred_input_session,
                clock=Clock(clock_type=ClockType.STEADY_TIME),
            )
        else:
            self._activation_timer = None
            self._timer = self.create_timer(
                config.dt, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME)
            )

    def _input_readiness(self, _request, response):
        if self._inputs is None:
            status = {
                "ready": False,
                "input_session_active": False,
                "reason": (self._input_activation_error or "input_session_not_activated"),
                "diagnostic_only_not_arm_authorization": True,
            }
        else:
            feedback = self._inputs.snapshot()
            subscriptions = self._inputs.localization_subscription_readiness()
            measurement = self._inputs.localization_measurement_readiness()
            status = assess_input_readiness(
                feedback, subscriptions, measurement,
                now_monotonic_s=monotonic(),
                max_age_s=self._limits.max_sample_age,
            )
            status["input_session_active"] = True
            status["input_delivery"] = self._inputs.input_delivery_readiness()
        response.success = status["ready"] is True
        response.message = json.dumps(status, sort_keys=True)
        return response

    def _trace_barrier(self, _request, response):
        latest_tick = self._last_policy_tick
        if latest_tick is None:
            response.success = False
            response.message = json.dumps({
                "queued": False, "reason": "no_policy_tick_available",
            }, sort_keys=True)
            return response
        barrier_id = trace_visibility_barrier(
            through_tick_started_monotonic_ns=latest_tick["tick_started_monotonic_ns"]
        )
        response.success = barrier_id is not None
        response.message = json.dumps({
            "queued": barrier_id is not None,
            "barrier_id": barrier_id,
            "latest_policy_tick": latest_tick,
        }, sort_keys=True)
        return response

    def _activate_inputs(self, _request, response):
        if not self._defer_policy_input_session:
            response.success = False
            response.message = json.dumps({"accepted": False, "reason": "activation_not_deferred"})
            return response
        if self._input_activation_requested or self._input_activation_started or self._inputs is not None:
            response.success = False
            response.message = json.dumps({"accepted": False, "reason": "activation_is_one_shot"})
            return response
        self._input_activation_requested = True
        trace_event("policy_input_session_activation_requested", clock="CLOCK_MONOTONIC")
        response.success = True
        response.message = json.dumps({"accepted": True, "input_session_active": False})
        return response

    def _activate_deferred_input_session(self) -> None:
        if (not self._input_activation_requested or self._input_activation_started
                or self._inputs is not None):
            return
        self._input_activation_started = True
        trace_event("policy_input_session_activation_started", clock="CLOCK_MONOTONIC")
        try:
            self._inputs = RosPolicyInputs(self, monitor_gazebo_clock=True)
        except Exception as error:
            self._input_activation_error = f"{type(error).__name__}: {error}"
            self._activation_timer.cancel()
            trace_event(
                "policy_input_session_activation_failed",
                error_type=type(error).__name__, error=str(error)[:512],
                clock="CLOCK_MONOTONIC",
            )
            return
        self._activation_timer.cancel()
        trace_event("policy_input_session_activation_completed", clock="CLOCK_MONOTONIC")
        self._timer = self.create_timer(
            self._config_dt, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )

    def _tick(self) -> None:
        started_at = monotonic_ns()
        feedback = self._inputs.snapshot()
        if feedback.clock_epoch != self._clock_epoch:
            self._adapter.reset_epoch()
            self._clock_epoch = feedback.clock_epoch
            velocity = Velocity()
            reason = "clock_rewound"
        elif feedback.clock_publisher_count is not None and feedback.clock_publisher_count != 1:
            velocity = Velocity()
            topology_unverified = (
                feedback.ros_clock_publisher_count == 1
                and feedback.gazebo_clock_publisher_count is None
            )
            reason = (
                "clock_topology_unverified"
                if topology_unverified else "clock_source_conflict"
            )
        elif feedback.has_clock_rewound:
            velocity = Velocity()
            reason = "clock_recovery_pending"
        else:
            decision = self._adapter.tick(
                feedback.inputs, sim_time=feedback.sim_time, monotonic_time=started_at / 1e9
            )
            velocity = decision.velocity
            reason = decision.reason
        inputs = feedback.inputs
        trace_event(
            "policy_feedback_decision", reason=reason,
            tick_started_monotonic_ns=started_at,
            clock_publisher_count=feedback.clock_publisher_count,
            ros_clock_publisher_count=feedback.ros_clock_publisher_count,
            gazebo_clock_publisher_count=feedback.gazebo_clock_publisher_count,
            has_clock_rewound=feedback.has_clock_rewound,
            clock_epoch=feedback.clock_epoch, sim_time=feedback.sim_time,
            clock_advanced_at=feedback.clock_advanced_at,
            has_inputs=inputs is not None, has_tf=feedback.has_tf,
            localization_required=feedback.is_localization_required,
            has_valid_localization=feedback.has_valid_localization,
            localization_reason=feedback.localization_reason,
            policy_goal_approach_tolerance_m=self._goal_approach_tolerance_m,
            scan_received_at=inputs.scan_stamp.received_at if inputs else None,
            scan_sim_time=inputs.scan_stamp.sim_time if inputs else None,
            pose_received_at=inputs.pose_stamp.received_at if inputs else None,
            pose_sim_time=inputs.pose_stamp.sim_time if inputs else None,
        )
        if reason != self._last_reason:
            self.get_logger().info(f"policy_worker_reason={reason}")
            self._last_reason = reason
        message = TwistStamped()
        message.header.frame_id = COMMAND_FRAME
        # The private topic uses same-host monotonic time, captured before inference.
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(started_at, 1_000_000_000)
        message.twist.linear.x = velocity.linear
        message.twist.angular.z = velocity.angular
        trace_event("policy_candidate", tick_started_monotonic_ns=started_at,
                    clock_epoch=feedback.clock_epoch, decision_reason=reason,
                    linear_x=velocity.linear, angular_z=velocity.angular,
                    frame_id=message.header.frame_id,
                    candidate_created_at=started_at / 1e9)
        self._last_policy_tick = {
            "tick_started_monotonic_ns": started_at,
            "reason": reason,
            "clock_epoch": feedback.clock_epoch,
            "linear_x": velocity.linear,
            "angular_z": velocity.angular,
        }
        self._publisher.publish(message)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--algorithm", type=PolicyType, choices=list(PolicyType), required=True)
    parser.add_argument("--checkpoint", required=True)
    parser.add_argument("--expected-sha256", required=True)
    args, ros_args = parser.parse_known_args()
    policy = PolicyRuntime.load(args.checkpoint, args.algorithm, expected_sha256=args.expected_sha256)
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = PolicyWorkerNode(policy)
        try:
            spin_until_stopped(node)
        except KeyboardInterrupt:
            # The harness requests SIGINT after downstream stop. This is an
            # expected shutdown; unexpected executor errors still propagate.
            pass
        finally:
            try:
                if node._inputs is not None:
                    node._inputs.close()
            finally:
                node.destroy_node()
    finally:
        try:
            trace_close()
        finally:
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
