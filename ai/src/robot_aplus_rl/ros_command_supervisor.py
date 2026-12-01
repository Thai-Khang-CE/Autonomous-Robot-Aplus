"""ROS command process. Owns the final Twist publisher and a steady-clock watchdog."""

from time import monotonic

from geometry_msgs.msg import Twist, TwistStamped
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_srvs.srv import Trigger

from robot_aplus_rl.command_supervisor import (
    COMMAND_FRAME,
    FINAL_TOPIC,
    POLICY_TOPIC,
    CommandSafetySupervisor,
    PolicyCommand,
)
from robot_aplus_rl.config import load_env_config
from robot_aplus_rl.offline_control import Velocity
from robot_aplus_rl.ros_policy_inputs import RosPolicyInputs, stamp_seconds

WATCHDOG_PERIOD = 0.05


class CommandSupervisorNode(Node):
    def __init__(self) -> None:
        super().__init__("command_safety_supervisor")
        if any(self.resolve_topic_name(topic) != topic for topic in (POLICY_TOPIC, FINAL_TOPIC)):
            raise ValueError("safety command routes must not be remapped")
        self._safety = CommandSafetySupervisor(load_env_config())
        self._inputs = RosPolicyInputs(self)
        self._candidate = None
        self._publisher = self.create_publisher(Twist, FINAL_TOPIC, 1)
        self.create_subscription(TwistStamped, POLICY_TOPIC, self._on_candidate, 1)
        self.create_service(Trigger, "/policy_safety/arm", self._arm)
        self.create_service(Trigger, "/policy_safety/emergency_stop", self._emergency_stop)
        self.create_timer(WATCHDOG_PERIOD, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _on_candidate(self, message: TwistStamped) -> None:
        twist = message.twist
        if message.header.frame_id != COMMAND_FRAME or any(
            value != 0.0 for value in (twist.linear.y, twist.linear.z, twist.angular.x, twist.angular.y)
        ):
            self._candidate = None
            return
        self._candidate = PolicyCommand(
            Velocity(twist.linear.x, twist.angular.z), stamp_seconds(message.header.stamp)
        )

    def _has_exclusive_route(self) -> bool:
        return self.count_publishers(FINAL_TOPIC) == 1 and self.count_publishers(POLICY_TOPIC) == 1

    def _arm(self, _request, response):
        self._candidate = None
        self._publish(Velocity())
        response.success = self._has_exclusive_route() and self._safety.arm(monotonic())
        response.message = "armed; waiting for fresh inputs and command" if response.success else "arm refused"
        return response

    def _emergency_stop(self, _request, response):
        self._publish(self._safety.emergency_stop().velocity)
        self._candidate = None
        response.success = True
        response.message = "emergency stop latched until supervisor restart"
        return response

    def _tick(self) -> None:
        feedback = self._inputs.snapshot()
        decision = self._safety.tick(
            monotonic(), self._candidate, feedback, has_exclusive_route=self._has_exclusive_route()
        )
        self._publish(decision.velocity)

    def _publish(self, velocity: Velocity) -> None:
        message = Twist()
        message.linear.x = velocity.linear
        message.angular.z = velocity.angular
        self._publisher.publish(message)


def main() -> None:
    rclpy.init()
    try:
        node = CommandSupervisorNode()
        try:
            rclpy.spin(node)
        finally:
            if rclpy.ok():
                node._publish(Velocity())
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
