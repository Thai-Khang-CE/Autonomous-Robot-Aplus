from collections import deque
from dataclasses import replace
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
from std_msgs.msg import String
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
    monkeypatch.setattr(Node, "declare_parameter", lambda self, name, value: SimpleNamespace(value=value))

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
    monkeypatch.setattr(Node, "get_logger", lambda self: Mock())
    monkeypatch.setattr(Node, "count_publishers", lambda self, topic: 1)
    monkeypatch.setattr(ros_command_supervisor, "RosPolicyInputs", lambda _, **kwargs: feedback)
    monkeypatch.setattr(ros_policy_worker, "RosPolicyInputs", lambda _, **kwargs: feedback)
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
    supervisor._on_downstream(String(data="zero_only wheel_targets_zero=true"))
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
    supervisor._on_downstream(String(data="leased wheel_targets_zero=false"))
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
    source._odom = deque(maxlen=8)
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


def test_latest_odometry_waiting_for_tf_does_not_invalidate_paired_sample():
    scan = LaserScan()
    scan.header.frame_id = "lidar_link"
    scan.header.stamp.sec = 1
    scan.header.stamp.nanosec = 100_000_000
    goal = PoseStamped()
    goal.header.frame_id = "odom"
    source = object.__new__(RosPolicyInputs)
    source._odom = deque(maxlen=8)
    source._on_scan(scan)
    source._on_goal(goal)
    for delta in (100_000_000, 120_000_000):
        odom = Odometry()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_footprint"
        odom.header.stamp.sec = 1
        odom.header.stamp.nanosec = delta
        odom.pose.pose.orientation.w = 1.0
        source._on_odom(odom)
    identity = TransformStamped()
    identity.transform.rotation.w = 1.0
    source._tf = Mock()

    def lookup(target, frame, stamp):
        if target == "odom" and stamp.nanoseconds == 1_120_000_000:
            raise LookupException("newest TF has not arrived")
        return identity

    source._tf.lookup_transform.side_effect = lookup
    inputs, has_tf = source._sample()
    assert has_tf
    assert inputs.pose_stamp.sim_time == pytest.approx(1.1)



@pytest.mark.parametrize("state", ("paused", "simulator_stalled", "expired"))
def test_downstream_fault_latches_supervisor_until_fresh_rearm(fake_ros, monkeypatch, state):
    supervisor = ros_command_supervisor.CommandSupervisorNode()
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.0)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.0, 1.0)
    supervisor._on_downstream(String(data="zero_only wheel_targets_zero=true"))
    assert supervisor._arm(Trigger.Request(), Trigger.Response()).success
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.1)
    supervisor._on_downstream(String(data=f"{state} wheel_targets_zero=true"))
    assert supervisor._candidate is None
    assert not supervisor._arm(Trigger.Request(), Trigger.Response()).success
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.2)
    supervisor._on_downstream(String(data="leased wheel_targets_zero=false"))
    candidate = TwistStamped()
    candidate.header.frame_id = COMMAND_FRAME
    candidate.header.stamp.sec = 10
    candidate.header.stamp.nanosec = 190_000_000
    candidate.twist.linear.x = 0.02
    supervisor._on_candidate(candidate)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.2, 1.2)
    supervisor._tick()
    assert fake_ros.publishers["command_safety_supervisor"][2].publish.call_args.args[0] == Twist()
    assert not supervisor._arm(Trigger.Request(), Trigger.Response()).success


def test_missing_downstream_status_blocks_arm_and_disarms_active_session(fake_ros, monkeypatch):
    supervisor = ros_command_supervisor.CommandSupervisorNode()
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.0)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.0, 1.0)
    assert not supervisor._arm(Trigger.Request(), Trigger.Response()).success
    supervisor._on_downstream(String(data="zero_only wheel_targets_zero=true"))
    assert supervisor._arm(Trigger.Request(), Trigger.Response()).success
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.4)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.4, 1.4)
    supervisor._tick()
    assert fake_ros.publishers["command_safety_supervisor"][2].publish.call_args.args[0] == Twist()
    supervisor._on_downstream(String(data="zero_only wheel_targets_zero=true"))
    assert supervisor._arm(Trigger.Request(), Trigger.Response()).success


def test_policy_worker_qualification_caps_are_explicit_and_bounded(fake_ros, monkeypatch):
    values = {
        "qualification_max_linear_mps": 0.02,
        "qualification_max_angular_radps": 0.04,
    }
    monkeypatch.setattr(Node, "declare_parameter",
                        lambda self, name, default: SimpleNamespace(value=values.get(name, default)))
    policy = Mock()
    policy.predict.return_value = np.array([1.0, -1.0], dtype=np.float32)
    worker = ros_policy_worker.PolicyWorkerNode(policy)
    assert worker._adapter._limits.max_linear_velocity == 0.02
    assert worker._adapter._limits.max_angular_velocity == 0.04
    fake_ros.feedback.snapshot.return_value = make_feedback(10.0, 1.0)
    monkeypatch.setattr(ros_policy_worker, "monotonic_ns", lambda: 10_000_000_000)
    worker._tick()
    fake_ros.feedback.snapshot.return_value = make_feedback(10.2, 1.2)
    monkeypatch.setattr(ros_policy_worker, "monotonic_ns", lambda: 10_200_000_000)
    worker._tick()
    candidate = fake_ros.publishers["policy_worker"][2].publish.call_args.args[0]
    assert 0 < candidate.twist.linear.x <= 0.02
    assert -0.04 <= candidate.twist.angular.z < 0


@pytest.mark.parametrize("linear, angular", [(0.02, 0.0), (0.031, 0.04), (0.02, 0.081)])
def test_policy_worker_rejects_incomplete_or_unsafe_qualification_caps(
    fake_ros, monkeypatch, linear, angular
):
    values = {"qualification_max_linear_mps": linear,
              "qualification_max_angular_radps": angular}
    monkeypatch.setattr(Node, "declare_parameter",
                        lambda self, name, default: SimpleNamespace(value=values.get(name, default)))
    with pytest.raises(ValueError, match="qualification"):
        ros_policy_worker.PolicyWorkerNode(Mock())


def test_correlated_stop_request_latches_zero_despite_blocked_policy(fake_ros, monkeypatch):
    supervisor = ros_command_supervisor.CommandSupervisorNode()
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 42.0)
    candidate = TwistStamped()
    candidate.header.frame_id = COMMAND_FRAME
    candidate.twist.linear.x = 0.02
    supervisor._on_candidate(candidate)
    callback = fake_ros.subscriptions["command_safety_supervisor",
                                      "/policy_safety/stop_request"][1]
    callback(String(data="trial-stop-42"))
    final = fake_ros.publishers["command_safety_supervisor"][2]
    assert final.publish.call_args.args[0] == Twist()
    assert supervisor._candidate is None
    assert supervisor._safety._is_emergency_stopped
    supervisor._tick()
    assert final.publish.call_args.args[0] == Twist()


def test_empty_stop_event_does_not_change_supervisor_state(fake_ros):
    supervisor = ros_command_supervisor.CommandSupervisorNode()
    callback = fake_ros.subscriptions["command_safety_supervisor",
                                      "/policy_safety/stop_request"][1]
    callback(String(data=""))
    assert not supervisor._safety._is_emergency_stopped


def test_worker_clock_epoch_reset_requires_new_inputs(fake_ros, monkeypatch):
    policy = Mock()
    policy.predict.return_value = np.array([1.0, 0.0], dtype=np.float32)
    worker = ros_policy_worker.PolicyWorkerNode(policy)
    publisher = fake_ros.publishers["policy_worker"][2]
    for wall, sim in ((10.0, 1.0), (10.2, 1.2)):
        fake_ros.feedback.snapshot.return_value = make_feedback(wall, sim)
        monkeypatch.setattr(ros_policy_worker, "monotonic_ns", lambda t=wall: int(t * 1e9))
        worker._tick()
    assert publisher.publish.call_args.args[0].twist.linear.x > 0
    fake_ros.feedback.snapshot.return_value = replace(
        make_feedback(10.4, 0.01), clock_epoch=1, has_clock_rewound=True
    )
    monkeypatch.setattr(ros_policy_worker, "monotonic_ns", lambda: 10_400_000_000)
    worker._tick()
    assert publisher.publish.call_args.args[0].twist == Twist()
    assert worker._adapter._clock is None
    fake_ros.feedback.snapshot.return_value = replace(
        make_feedback(10.6, 0.2), clock_epoch=1, inputs=None
    )
    monkeypatch.setattr(ros_policy_worker, "monotonic_ns", lambda: 10_600_000_000)
    worker._tick()
    assert publisher.publish.call_args.args[0].twist == Twist()
    assert policy.predict.call_count == 1


def test_worker_duplicate_clock_sources_force_zero(fake_ros, monkeypatch):
    worker = ros_policy_worker.PolicyWorkerNode(Mock())
    publisher = fake_ros.publishers["policy_worker"][2]
    fake_ros.feedback.snapshot.return_value = replace(
        make_feedback(10.0, 1.0), clock_publisher_count=2
    )
    monkeypatch.setattr(ros_policy_worker, "monotonic_ns", lambda: 10_000_000_000)
    worker._tick()
    assert publisher.publish.call_args.args[0].twist == Twist()
    assert worker._last_reason == "clock_source_conflict"


def test_supervisor_discards_candidate_and_arm_on_epoch_change(fake_ros, monkeypatch):
    supervisor = ros_command_supervisor.CommandSupervisorNode()
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.0)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.0, 1.0)
    supervisor._on_downstream(String(data="zero_only wheel_targets_zero=true"))
    assert supervisor._arm(Trigger.Request(), Trigger.Response()).success
    candidate = TwistStamped()
    candidate.header.frame_id = COMMAND_FRAME
    candidate.header.stamp.sec = 10
    candidate.twist.linear.x = 0.02
    supervisor._on_candidate(candidate)
    assert supervisor._candidate is not None
    fake_ros.feedback.snapshot.return_value = replace(
        make_feedback(10.1, 0.0), clock_epoch=1, has_clock_rewound=True,
        inputs=None,
    )
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.1)
    supervisor._tick()
    assert supervisor._candidate is None
    assert supervisor._safety._armed_at is None
    assert fake_ros.publishers["command_safety_supervisor"][2].publish.call_args.args[0] == Twist()
