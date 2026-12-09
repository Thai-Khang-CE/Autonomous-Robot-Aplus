"""ROS policy process. Writes only stamped candidates to the private policy topic."""

import argparse
from dataclasses import replace
import json
import os
from time import monotonic_ns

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
from robot_aplus_rl.command_trace import trace_close, trace_event
from rclpy.clock import Clock, ClockType
from rclpy.node import Node

from robot_aplus_rl.command_supervisor import COMMAND_FRAME, POLICY_TOPIC
from robot_aplus_rl.config import load_env_config
from robot_aplus_rl.offline_control import ControlLimits, OfflinePolicyAdapter, Velocity
from robot_aplus_rl.policy_runtime import PolicyRuntime, PolicyType
from robot_aplus_rl.scan_observation import ScanMount
from robot_aplus_rl.ros_policy_inputs import RosPolicyInputs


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
        self._inputs = RosPolicyInputs(self, monitor_gazebo_clock=True)
        self._adapter = OfflinePolicyAdapter(
            policy, config, limits=limits,
            mount=ScanMount(is_positive_infinity_no_return=self.declare_parameter("laser_inf_is_no_return", False).value is True)
        )
        self._publisher = self.create_publisher(TwistStamped, POLICY_TOPIC, 1)
        identity_path = os.environ.get("ROBOT_APLUS_WORKER_IDENTITY")
        if identity_path:
            from robot_aplus_rl.command_owner_identity import process_identity, publisher_gid
            identity = {**process_identity(os.getpid()), "gid": publisher_gid(self._publisher)}
            with open(identity_path, "x", encoding="utf-8") as file:
                json.dump(identity, file)
        self.create_service(Trigger, "/policy_worker/input_readiness", self._input_readiness)
        self._clock_epoch = 0
        self._last_reason = None
        self.create_timer(config.dt, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _input_readiness(self, _request, response):
        feedback = self._inputs.snapshot()
        subscriptions = self._inputs.localization_subscription_readiness()
        response.success = subscriptions["has_matched_subscriptions"]
        response.message = json.dumps({
            "epoch": feedback.clock_epoch,
            "localization_required": feedback.is_localization_required,
            "has_valid_localization": feedback.has_valid_localization,
            "localization_reason": feedback.localization_reason,
            "localization_subscriptions": subscriptions,
            "diagnostic_only_not_arm_authorization": True,
        })
        return response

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
                    linear_x=velocity.linear, angular_z=velocity.angular,
                    frame_id=message.header.frame_id,
                    candidate_created_at=started_at / 1e9)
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
