"""ROS policy process. Writes only stamped candidates to the private policy topic."""

import argparse
from dataclasses import replace
from time import monotonic_ns

from geometry_msgs.msg import TwistStamped
import rclpy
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
        if (linear_cap == 0.0) != (angular_cap == 0.0):
            raise ValueError("qualification linear and angular caps must be set together")
        limits = ControlLimits()
        if linear_cap != 0.0:
            if not (0.0 < linear_cap <= 0.03 and 0.0 < angular_cap <= 0.08):
                raise ValueError("qualification caps exceed the simulator envelope")
            limits = replace(limits, max_linear_velocity=linear_cap,
                             max_angular_velocity=angular_cap)
        self._inputs = RosPolicyInputs(self, monitor_gazebo_clock=True)
        self._adapter = OfflinePolicyAdapter(
            policy, config, limits=limits,
            mount=ScanMount(is_positive_infinity_no_return=self.declare_parameter("laser_inf_is_no_return", False).value is True)
        )
        self._publisher = self.create_publisher(TwistStamped, POLICY_TOPIC, 1)
        self._clock_epoch = 0
        self._last_reason = None
        self.create_timer(config.dt, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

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
            reason = "clock_source_conflict"
        elif feedback.has_clock_rewound:
            velocity = Velocity()
            reason = "clock_recovery_pending"
        else:
            decision = self._adapter.tick(
                feedback.inputs, sim_time=feedback.sim_time, monotonic_time=started_at / 1e9
            )
            velocity = decision.velocity
            reason = decision.reason
        if reason != self._last_reason:
            self.get_logger().info(f"policy_worker_reason={reason}")
            self._last_reason = reason
        message = TwistStamped()
        message.header.frame_id = COMMAND_FRAME
        # The private topic uses same-host monotonic time, captured before inference.
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(started_at, 1_000_000_000)
        message.twist.linear.x = velocity.linear
        message.twist.angular.z = velocity.angular
        self._publisher.publish(message)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--algorithm", type=PolicyType, choices=list(PolicyType), required=True)
    parser.add_argument("--checkpoint", required=True)
    parser.add_argument("--expected-sha256", required=True)
    args, ros_args = parser.parse_known_args()
    policy = PolicyRuntime.load(args.checkpoint, args.algorithm, expected_sha256=args.expected_sha256)
    rclpy.init(args=ros_args)
    try:
        node = PolicyWorkerNode(policy)
        try:
            rclpy.spin(node)
        finally:
            node._inputs.close()
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
