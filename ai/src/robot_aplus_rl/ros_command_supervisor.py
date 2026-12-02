"""ROS command process. Owns the final Twist publisher and a steady-clock watchdog."""

from time import monotonic

from geometry_msgs.msg import Twist, TwistStamped
from std_msgs.msg import String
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
from robot_aplus_rl.scan_observation import ScanMount
from robot_aplus_rl.ros_policy_inputs import RosPolicyInputs, stamp_seconds

WATCHDOG_PERIOD = 0.05


class CommandSupervisorNode(Node):
    def __init__(self) -> None:
        super().__init__("command_safety_supervisor")
        if any(self.resolve_topic_name(topic) != topic for topic in (POLICY_TOPIC, FINAL_TOPIC)):
            raise ValueError("safety command routes must not be remapped")
        self._safety = CommandSafetySupervisor(
            load_env_config(), mount=ScanMount(is_positive_infinity_no_return=self.declare_parameter("laser_inf_is_no_return", False).value is True)
        )
        self._inputs = RosPolicyInputs(self, monitor_gazebo_clock=True)
        self._candidate = None
        self._last_reason = None
        self._last_clock_epoch = 0
        self._last_tick_started_at = monotonic()
        self._downstream_state = None
        self._downstream_at = None
        self._publisher = self.create_publisher(Twist, FINAL_TOPIC, 1)
        self.create_subscription(TwistStamped, POLICY_TOPIC, self._on_candidate, 1)
        self.create_subscription(String, "/policy_safety/stop_request", self._on_stop_request, 10)
        self.create_subscription(
            String, "/model/robot_aplus/command_watchdog/status", self._on_downstream, 10
        )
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

    def _on_downstream(self, message: String) -> None:
        self._downstream_state = message.data.split(" ", 1)[0]
        self._downstream_at = monotonic()
        if self._downstream_state not in ("zero_only", "leased"):
            self._candidate = None
            self._publish(self._safety.downstream_stop().velocity)

    def _on_stop_request(self, message: String) -> None:
        event_id = message.data
        if not event_id or len(event_id) > 64:
            return
        detected_at = monotonic()
        self.get_logger().info(f"stop_event={event_id} stage=supervisor_detected wall={detected_at:.9f}")
        self._publish(self._safety.emergency_stop().velocity)
        self._candidate = None
        self.get_logger().info(
            f"stop_event={event_id} stage=zero_published wall={monotonic():.9f}"
        )

    def _downstream_ready(self, now: float) -> bool:
        return (
            self._downstream_state in ("zero_only", "leased")
            and self._downstream_at is not None
            and 0.0 <= now - self._downstream_at <= 0.3
        )

    def _has_exclusive_route(self) -> bool:
        return self.count_publishers(FINAL_TOPIC) == 1 and self.count_publishers(POLICY_TOPIC) == 1

    def _arm(self, _request, response):
        self._candidate = None
        self._publish(Velocity())
        now = monotonic()
        feedback = self._inputs.snapshot()
        response.success = (
            self._has_exclusive_route()
            and self._downstream_state == "zero_only"
            and self._downstream_ready(now)
            and self._safety.arm(now, feedback)
        )
        self.get_logger().info(
            f"arm_transition wall={now:.9f} epoch={feedback.clock_epoch} "
            f"sim={feedback.sim_time} clock_publishers={feedback.clock_publisher_count} "
            f"clock_pending={feedback.has_clock_rewound} has_inputs={feedback.inputs is not None} "
            f"has_tf={feedback.has_tf} downstream={self._downstream_state} "
            f"accepted={response.success}"
        )
        response.message = "armed; waiting for fresh inputs and command" if response.success else "arm refused"
        return response

    def _emergency_stop(self, _request, response):
        self._publish(self._safety.emergency_stop().velocity)
        self._candidate = None
        response.success = True
        response.message = "emergency stop latched until supervisor restart"
        return response

    def _tick(self) -> None:
        started_at = monotonic()
        tick_gap = started_at - self._last_tick_started_at
        self._last_tick_started_at = started_at
        feedback = self._inputs.snapshot()
        now = monotonic()
        snapshot_duration = now - started_at
        if tick_gap > 0.15 or snapshot_duration > 0.10:
            self.get_logger().warning(
                f"supervisor_health wall={now:.9f} tick_gap_ms={tick_gap * 1000:.3f} "
                f"snapshot_ms={snapshot_duration * 1000:.3f} epoch={feedback.clock_epoch}"
            )
        if feedback.clock_epoch != self._last_clock_epoch:
            self.get_logger().info(
                f"clock_epoch_transition wall={now:.9f} old={self._last_clock_epoch} "
                f"new={feedback.clock_epoch} sim={feedback.sim_time}"
            )
            self._candidate = None
            self._last_clock_epoch = feedback.clock_epoch
        if self._downstream_ready(now):
            decision = self._safety.tick(
                now, self._candidate, feedback, has_exclusive_route=self._has_exclusive_route()
            )
        else:
            self._candidate = None
            decision = self._safety.downstream_stop()
        self._publish(decision.velocity)
        if decision.reason != self._last_reason:
            self.get_logger().info(f"command_safety_reason={decision.reason}")
            self._last_reason = decision.reason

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
            node._inputs.close()
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
