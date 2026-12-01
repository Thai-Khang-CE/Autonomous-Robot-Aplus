from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

pytest.importorskip("rclpy")
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.clock import ClockType
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import LookupException

from robot_aplus_rl import ros_command_supervisor, ros_policy_worker
from robot_aplus_rl.command_supervisor import COMMAND_FRAME, FINAL_TOPIC, POLICY_TOPIC
from robot_aplus_rl.ros_policy_inputs import RosPolicyInputs
from test_command_supervisor import make_feedback


@pytest.fixture
def fake_ros(monkeypatch):
    publishers, subscriptions, timers = {}, {}, {}
    feedback = Mock()
    monkeypatch.setattr(Node, "__init__", lambda self, name: setattr(self, "_test_name", name))
    monkeypatch.setattr(Node, "resolve_topic_name", lambda self, topic: topic)

    def add_publisher(node, kind, topic, qos):
        publisher = Mock()
        publishers[node._test_name] = topic, kind, publisher
        return publisher

    def add_subscription(node, kind, topic, callback, qos):
        subscriptions[node._test_name, topic] = kind, callback

    monkeypatch.setattr(Node, "create_publisher", add_publisher)
    monkeypatch.setattr(Node, "create_subscription", add_subscription)
    monkeypatch.setattr(Node, "create_service", lambda *_: None)
    monkeypatch.setattr(Node, "create_timer",
                        lambda node, period, callback, *, clock: timers.update({
                            node._test_name: (period, clock.clock_type)
                        }))
    monkeypatch.setattr(Node, "count_publishers", lambda self, topic: 1)
    monkeypatch.setattr(ros_command_supervisor, "RosPolicyInputs", lambda _: feedback)
    monkeypatch.setattr(ros_policy_worker, "RosPolicyInputs", lambda _: feedback)
    return SimpleNamespace(publishers=publishers, subscriptions=subscriptions, timers=timers,
                           feedback=feedback)


def test_routes_and_estop_with_fake_transport(fake_ros, monkeypatch):
    policy = Mock()
    policy.predict.return_value = np.array([1.0, 0.0], dtype=np.float32)
    supervisor = ros_command_supervisor.CommandSupervisorNode()
    worker = ros_policy_worker.PolicyWorkerNode(policy)
    worker_topic, worker_kind, worker_sink = fake_ros.publishers["policy_worker"]
    final_topic, final_kind, final_sink = fake_ros.publishers["command_safety_supervisor"]
    assert (worker_topic, worker_kind) == ("/cmd_vel_policy", TwistStamped)
    assert (final_topic, final_kind) == ("/cmd_vel", Twist)
    assert fake_ros.subscriptions["command_safety_supervisor", POLICY_TOPIC][0] is TwistStamped
    assert fake_ros.timers["command_safety_supervisor"] == (0.05, ClockType.STEADY_TIME)
    assert fake_ros.timers["policy_worker"] == (0.2, ClockType.STEADY_TIME)

    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.0)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.0, 1.0)
    assert supervisor._arm(Trigger.Request(), Trigger.Response()).success
    monkeypatch.setattr(ros_policy_worker, "monotonic_ns", lambda: 10_000_000_000)
    worker._tick()
    fake_ros.feedback.snapshot.return_value = make_feedback(10.2, 1.2)
    monkeypatch.setattr(ros_policy_worker, "monotonic_ns", lambda: 10_200_000_000)
    worker._tick()
    candidate = worker_sink.publish.call_args.args[0]
    assert candidate.header.frame_id == COMMAND_FRAME
    assert (candidate.header.stamp.sec, candidate.header.stamp.nanosec) == (10, 200_000_000)
    assert candidate.twist.linear.x > 0
    supervisor._on_candidate(candidate)
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.22)
    supervisor._tick()
    assert final_sink.publish.call_args.args[0].linear.x > 0
    assert supervisor._emergency_stop(Trigger.Request(), Trigger.Response()).success
    assert final_sink.publish.call_args.args[0].linear.x == 0
    assert not supervisor._arm(Trigger.Request(), Trigger.Response()).success
    supervisor._on_candidate(candidate)
    supervisor._tick()
    assert final_sink.publish.call_args.args[0] == Twist()


def test_policy_cannot_be_remapped_to_the_final_topic(fake_ros, monkeypatch):
    monkeypatch.setattr(Node, "resolve_topic_name", lambda self, topic: FINAL_TOPIC)
    with pytest.raises(ValueError, match="private topic"):
        ros_policy_worker.PolicyWorkerNode(Mock())
    with pytest.raises(ValueError, match="must not be remapped"):
        ros_command_supervisor.CommandSupervisorNode()
    assert fake_ros.publishers == {}



def test_wrong_frame_and_non_planar_candidate_are_discarded(fake_ros):
    supervisor = ros_command_supervisor.CommandSupervisorNode()
    message = TwistStamped()
    message.header.frame_id = COMMAND_FRAME
    message.twist.linear.x = 0.1
    supervisor._on_candidate(message)
    assert supervisor._candidate.velocity.linear == 0.1
    message.header.frame_id = "odom"
    supervisor._on_candidate(message)
    assert supervisor._candidate is None
    message.header.frame_id = COMMAND_FRAME
    message.twist.linear.y = float("nan")
    supervisor._on_candidate(message)
    assert supervisor._candidate is None


def test_missing_transform_and_translated_lidar_fail_without_a_tf_wait():
    scan = LaserScan()
    scan.header.frame_id = "lidar_link"
    scan.header.stamp.sec = 1
    odom = Odometry()
    odom.header.frame_id = "odom"
    odom.child_frame_id = "base_footprint"
    odom.header.stamp.sec = 1
    odom.pose.pose.orientation.w = 1.0
    goal = PoseStamped()
    goal.header.frame_id = "odom"
    source = object.__new__(RosPolicyInputs)
    source._on_scan(scan)
    source._on_odom(odom)
    source._on_goal(goal)
    source._tf = Mock()
    source._tf.lookup_transform.side_effect = LookupException("missing frame")
    assert source._sample() == (None, False)
    assert len(source._tf.lookup_transform.call_args.args) == 3

    source._tf.lookup_transform.side_effect = None
    transform = TransformStamped()
    transform.transform.rotation.w = 1.0
    transform.transform.translation.x = 0.15
    source._tf.lookup_transform.return_value = transform
    assert source._sample() == (None, False)
