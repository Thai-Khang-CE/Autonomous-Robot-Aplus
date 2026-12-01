"""ROS policy process. Writes only stamped candidates to the private policy topic."""

import argparse
from time import monotonic_ns

from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node

from robot_aplus_rl.command_supervisor import COMMAND_FRAME, POLICY_TOPIC
from robot_aplus_rl.config import load_env_config
from robot_aplus_rl.offline_control import OfflinePolicyAdapter, Velocity
from robot_aplus_rl.policy_runtime import PolicyRuntime, PolicyType
from robot_aplus_rl.scan_observation import ScanMount
from robot_aplus_rl.ros_policy_inputs import RosPolicyInputs


class PolicyWorkerNode(Node):
    def __init__(self, policy: PolicyRuntime) -> None:
        super().__init__("policy_worker")
        if self.resolve_topic_name(POLICY_TOPIC) != POLICY_TOPIC:
            raise ValueError("policy output must remain on its private topic")
        config = load_env_config()
        self._inputs = RosPolicyInputs(self)
        self._adapter = OfflinePolicyAdapter(
            policy, config, mount=ScanMount(is_positive_infinity_no_return=self.declare_parameter("laser_inf_is_no_return", False).value is True)
        )
        self._publisher = self.create_publisher(TwistStamped, POLICY_TOPIC, 1)
        self.create_timer(config.dt, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _tick(self) -> None:
        started_at = monotonic_ns()
        feedback = self._inputs.snapshot()
        if feedback.has_clock_rewound:
            velocity = Velocity()
        else:
            velocity = self._adapter.tick(
                feedback.inputs, sim_time=feedback.sim_time, monotonic_time=started_at / 1e9
            ).velocity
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
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
