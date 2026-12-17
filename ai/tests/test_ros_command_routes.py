from collections import deque
import os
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
from robot_aplus_rl.command_owner_identity import process_identity
from robot_aplus_rl.ros_policy_inputs import RosPolicyInputs
from test_command_supervisor import make_feedback


def watchdog_status(state, wall=None, *, wheel_targets_zero=True, epoch=0, pid=None, boot=None):
    process = process_identity(os.getpid())
    pid = process["pid"] if pid is None else pid
    boot = process["boot"] if boot is None else boot
    wheel = "true" if wheel_targets_zero else "false"
    fields = f"{state} wheel_targets_zero={wheel} sim=1.0 boot={boot} epoch={epoch} pid={pid}"
    return fields if wall is None else f"{fields} wall={wall}"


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
    monkeypatch.setattr(Node, "add_on_set_parameters_callback", lambda *_: None)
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


@pytest.mark.parametrize("lidar_return, can_arm", [(np.inf, True), (np.nan, False), (-np.inf, False), (0.04, False)])
def test_gazebo_no_return_handling_preserves_scan_safety(fake_ros, monkeypatch, lidar_return, can_arm):
    monkeypatch.setattr(
        Node, "declare_parameter",
        lambda self, name, default: SimpleNamespace(
            value=True if name == "laser_inf_is_no_return" else default,
        ),
    )
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.0)
    supervisor = ros_command_supervisor.CommandSupervisorNode()
    feedback = make_feedback(10.0)
    inputs = feedback.inputs
    scan = replace(inputs.scan, ranges=(lidar_return, *inputs.scan.ranges[1:]))
    fake_ros.feedback.snapshot.return_value = replace(feedback, inputs=replace(inputs, scan=scan))
    supervisor._on_downstream(String(data=watchdog_status("zero_only", 10.000)))
    assert supervisor._arm_readiness(Trigger.Request(), Trigger.Response()).success is can_arm
    assert supervisor._arm(Trigger.Request(), Trigger.Response()).success is can_arm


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
    supervisor._on_downstream(String(data=watchdog_status("zero_only", ros_command_supervisor.monotonic())))
    assert supervisor._arm(Trigger.Request(), Trigger.Response()).success
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.1)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.1, 1.1)
    supervisor._on_downstream(String(data=watchdog_status("leased", 10.1)))
    supervisor._tick()
    assert final_sink.publish.call_args.args[0] == Twist()
    assert not supervisor._awaiting_downstream_lease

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
    supervisor._on_downstream(String(data=watchdog_status(
        "leased", 10.22, wheel_targets_zero=False
    )))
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
    source._sim_time = 1.2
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
    source._sim_time = 1.2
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

    source._tf.lookup_transform.side_effect = None
    source._tf.lookup_transform.return_value = identity
    source._sim_time = 1.119
    inputs, has_tf = source._sample()
    assert has_tf and inputs.pose_stamp == source._odom[0][1]
    source._sim_time = 1.12
    inputs, has_tf = source._sample()
    assert has_tf and inputs.pose_stamp == source._odom[1][1]
    source._sim_time = 1.099
    assert source._sample() == (None, False)




@pytest.mark.parametrize("state", ("paused", "simulator_stalled", "expired"))
def test_downstream_fault_latches_supervisor_until_fresh_rearm(fake_ros, monkeypatch, state):
    supervisor = ros_command_supervisor.CommandSupervisorNode()
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.0)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.0, 1.0)
    supervisor._on_downstream(String(data=watchdog_status("zero_only", ros_command_supervisor.monotonic())))
    assert supervisor._arm(Trigger.Request(), Trigger.Response()).success
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.1)
    supervisor._on_downstream(String(data=f"{state} wheel_targets_zero=true"))
    assert supervisor._candidate is None
    assert not supervisor._arm(Trigger.Request(), Trigger.Response()).success
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.2)
    supervisor._on_downstream(String(data=f"leased wheel_targets_zero=false wall={ros_command_supervisor.monotonic()}"))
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


def test_arm_holds_zero_until_fresh_downstream_lease_ack(fake_ros, monkeypatch):
    node = ros_command_supervisor.CommandSupervisorNode()
    output = fake_ros.publishers["command_safety_supervisor"][2]
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.0)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.0, 1.0)
    node._on_downstream(String(data=watchdog_status("zero_only", 10.0)))
    assert node._arm(Trigger.Request(), Trigger.Response()).success

    candidate = TwistStamped()
    candidate.header.frame_id = COMMAND_FRAME
    candidate.header.stamp.sec = 10
    candidate.header.stamp.nanosec = 10_000_000
    candidate.twist.linear.x = 0.02
    node._on_candidate(candidate)
    assert node._candidate is None

    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.05)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.05, 1.05)
    node._tick()
    assert output.publish.call_args.args[0] == Twist()
    assert node._awaiting_downstream_lease

    node._on_downstream(String(data=watchdog_status(
        "leased", 10.06, wheel_targets_zero=True
    )))
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.07)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.07, 1.07)
    node._tick()
    assert output.publish.call_args.args[0] == Twist()
    assert not node._awaiting_downstream_lease

    candidate.header.stamp.nanosec = 80_000_000
    node._on_candidate(candidate)
    assert node._candidate is not None
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.09)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.09, 1.09)
    node._tick()
    assert output.publish.call_args.args[0].linear.x > 0


def test_downstream_arm_ack_requires_zero_targets_and_same_epoch(fake_ros, monkeypatch):
    node = ros_command_supervisor.CommandSupervisorNode()
    output = fake_ros.publishers["command_safety_supervisor"][2]
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.0)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.0, 1.0)
    node._on_downstream(String(data=watchdog_status("zero_only", 10.0)))
    assert node._arm(Trigger.Request(), Trigger.Response()).success

    node._on_downstream(String(data=watchdog_status(
        "leased", 10.01, wheel_targets_zero=False
    )))
    assert node._safety._armed_at is None
    assert not node._supervisor_session_active
    assert output.publish.call_args.args[0] == Twist()

    node = ros_command_supervisor.CommandSupervisorNode()
    node._on_downstream(String(data=watchdog_status("zero_only", 10.0)))
    assert node._arm(Trigger.Request(), Trigger.Response()).success
    node._on_downstream(String(data=watchdog_status("leased", 10.01, epoch=1)))
    assert node._safety._armed_at is None
    assert output.publish.call_args.args[0] == Twist()


def test_missing_downstream_status_blocks_arm_and_disarms_active_session(fake_ros, monkeypatch):
    supervisor = ros_command_supervisor.CommandSupervisorNode()
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.0)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.0, 1.0)
    assert not supervisor._arm(Trigger.Request(), Trigger.Response()).success
    supervisor._on_downstream(String(data=watchdog_status("zero_only", ros_command_supervisor.monotonic())))
    assert supervisor._arm(Trigger.Request(), Trigger.Response()).success
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.4)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.4, 1.4)
    supervisor._tick()
    assert fake_ros.publishers["command_safety_supervisor"][2].publish.call_args.args[0] == Twist()
    supervisor._on_downstream(String(data=watchdog_status("zero_only", ros_command_supervisor.monotonic())))
    assert supervisor._arm(Trigger.Request(), Trigger.Response()).success


def test_policy_worker_benchmark_caps_require_explicit_benchmark_mode(fake_ros, monkeypatch):
    values = {
        "qualification_max_linear_mps": 0.05,
        "qualification_max_angular_radps": 0.1,
        "benchmark_navigation_enabled": True,
    }
    monkeypatch.setattr(Node, "declare_parameter",
                        lambda self, name, default: SimpleNamespace(value=values.get(name, default)))
    worker = ros_policy_worker.PolicyWorkerNode(Mock())
    assert worker._adapter._limits.max_linear_velocity == 0.05
    assert worker._adapter._limits.max_angular_velocity == 0.1
    assert worker._adapter._limits.max_linear_acceleration == 0.12
    assert worker._adapter._limits.max_angular_acceleration == 0.6


@pytest.mark.parametrize("linear, angular", [(0.251, 0.1), (0.05, 0.701)])
def test_policy_worker_benchmark_caps_cannot_exceed_diffdrive_limits(
    fake_ros, monkeypatch, linear, angular
):
    values = {
        "qualification_max_linear_mps": linear,
        "qualification_max_angular_radps": angular,
        "benchmark_navigation_enabled": True,
    }
    monkeypatch.setattr(Node, "declare_parameter",
                        lambda self, name, default: SimpleNamespace(value=values.get(name, default)))
    with pytest.raises(ValueError, match="DiffDrive safety envelope"):
        ros_policy_worker.PolicyWorkerNode(Mock())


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


def test_worker_waits_fail_closed_for_unobserved_gazebo_topology(fake_ros, monkeypatch):
    worker = ros_policy_worker.PolicyWorkerNode(Mock())
    publisher = fake_ros.publishers["policy_worker"][2]
    fake_ros.feedback.snapshot.return_value = replace(
        make_feedback(10.0, 1.0), clock_publisher_count=0,
        ros_clock_publisher_count=1, gazebo_clock_publisher_count=None,
    )
    monkeypatch.setattr(ros_policy_worker, "monotonic_ns", lambda: 10_000_000_000)
    worker._tick()
    assert publisher.publish.call_args.args[0].twist == Twist()
    assert worker._last_reason == "clock_topology_unverified"


def test_supervisor_discards_candidate_and_arm_on_epoch_change(fake_ros, monkeypatch):
    supervisor = ros_command_supervisor.CommandSupervisorNode()
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.0)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.0, 1.0)
    supervisor._on_downstream(String(data=watchdog_status("zero_only", ros_command_supervisor.monotonic())))
    assert supervisor._arm(Trigger.Request(), Trigger.Response()).success
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.01)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.01, 1.01)
    supervisor._on_downstream(String(data=watchdog_status("leased", 10.01)))
    supervisor._tick()
    candidate = TwistStamped()
    candidate.header.frame_id = COMMAND_FRAME
    candidate.header.stamp.sec = 10
    candidate.header.stamp.nanosec = 20_000_000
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


@pytest.mark.parametrize(
    "status",
    [
        watchdog_status("zero_only", 10.0, boot="different-boot"),
        watchdog_status("zero_only", 10.0, pid=1_073_741_824),
        "zero_only wheel_targets_zero=true sim=1.0 wall=10.0 "
        f"boot={process_identity(os.getpid())['boot']} epoch=0",
        "zero_only wheel_targets_zero=true sim=1.0 "
        f"boot={process_identity(os.getpid())['boot']} epoch=0 "
        f"pid={os.getpid()} wall=10.0 wall=10.0",
    ],
)
def test_invalid_downstream_identity_metadata_blocks_arm(fake_ros, monkeypatch, status):
    node = ros_command_supervisor.CommandSupervisorNode()
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.0)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.0, 1.0)
    node._on_downstream(String(data=status))
    assert not node._arm_readiness(Trigger.Request(), Trigger.Response()).success
    assert not node._arm(Trigger.Request(), Trigger.Response()).success
    assert not node._supervisor_session_active


def test_delayed_ready_status_cannot_authorize_arm(fake_ros, monkeypatch):
    supervisor = ros_command_supervisor.CommandSupervisorNode()
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.0)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.0, 1.0)
    supervisor._on_downstream(String(data=watchdog_status("zero_only", 9.600000)))
    assert not supervisor._arm(Trigger.Request(), Trigger.Response()).success


@pytest.mark.parametrize("stamp", ["wall=9.95", "wall=10.01", "wall=nan", "", "wall=10 wall=10"])
def test_ready_status_requires_epoch_and_valid_source_time(fake_ros, monkeypatch, stamp):
    supervisor = ros_command_supervisor.CommandSupervisorNode()
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.0)
    fake_ros.feedback.snapshot.return_value = replace(
        make_feedback(10.0, 1.0), clock_epoch=1, epoch_started_at=9.98
    )
    supervisor._on_downstream(String(data=watchdog_status("zero_only") + " " + stamp))
    assert not supervisor._arm(Trigger.Request(), Trigger.Response()).success
    supervisor._on_downstream(String(data=watchdog_status("zero_only", 9.99)))
    assert supervisor._arm(Trigger.Request(), Trigger.Response()).success


def test_correlated_stop_publishes_zero_before_synchronous_logging(fake_ros, monkeypatch):
    supervisor = ros_command_supervisor.CommandSupervisorNode()
    final_sink = fake_ros.publishers["command_safety_supervisor"][2]
    supervisor._candidate = object()
    logger = Mock()
    logger.info.side_effect = RuntimeError("diagnostic sink unavailable")
    monkeypatch.setattr(Node, "get_logger", lambda self: logger)

    with pytest.raises(RuntimeError, match="diagnostic sink unavailable"):
        supervisor._on_stop_request(String(data="test-stop"))

    final_sink.publish.assert_called_once_with(Twist())
    assert supervisor._candidate is None



def test_scheduled_stop_blocks_late_publish_and_cannot_be_extended(fake_ros, monkeypatch):
    from rclpy.parameter import Parameter
    from robot_aplus_rl.offline_control import Velocity

    now = 10.0
    now_ns = 10_000_000_000
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: now)
    monkeypatch.setattr(ros_command_supervisor, "monotonic_ns", lambda: now_ns)
    fake_ros.feedback.snapshot.return_value = make_feedback(now, 1.0)
    node = ros_command_supervisor.CommandSupervisorNode()
    _, _, output = fake_ros.publishers["command_safety_supervisor"]
    param = ros_command_supervisor.SCHEDULED_STOP_PARAMETER
    deadline_ns = 11_000_000_000

    def schedule(value):
        return node._set_scheduled_stop([Parameter(param, value=value)]).successful

    node._on_downstream(String(data=watchdog_status("zero_only", now)))
    assert not schedule(deadline_ns)
    assert node._arm(Trigger.Request(), Trigger.Response()).success
    now = 10.1
    now_ns = 10_100_000_000
    fake_ros.feedback.snapshot.return_value = make_feedback(now, 1.1)
    node._on_downstream(String(data=watchdog_status("leased", now)))
    node._tick()
    assert not node._awaiting_downstream_lease

    assert not schedule(now_ns - 1)
    assert not schedule(now_ns + 3_000_000_001)
    assert not schedule(str(deadline_ns))
    assert schedule(deadline_ns)
    assert not schedule(deadline_ns + 1)
    node._publish(Velocity(0.02, 0.0))
    assert output.publish.call_args.args[0].linear.x == 0.02

    now_ns = deadline_ns - ros_command_supervisor.COMMAND_DRAIN_NS
    node._publish(Velocity(0.02, 0.0))
    assert output.publish.call_count == 3

    now_ns = deadline_ns
    node._publish(Velocity(0.02, 0.0))
    assert output.publish.call_args.args[0] == Twist()
    assert node._scheduled_stop_latched
    assert not schedule(deadline_ns + 500_000_000)
    node._publish(Velocity(0.02, 0.0))
    assert output.publish.call_args.args[0] == Twist()


def test_policy_deadline_is_armed_before_downstream_lease_and_never_releases_motion(fake_ros, monkeypatch):
    from rclpy.parameter import Parameter
    from robot_aplus_rl.command_supervisor import PolicyCommand
    from robot_aplus_rl.offline_control import Velocity

    now = 10.0
    now_ns = 10_000_000_000
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: now)
    monkeypatch.setattr(ros_command_supervisor, "monotonic_ns", lambda: now_ns)
    fake_ros.feedback.snapshot.return_value = make_feedback(now, 1.0)
    node = ros_command_supervisor.CommandSupervisorNode()
    _, _, output = fake_ros.publishers["command_safety_supervisor"]
    node._on_downstream(String(data=watchdog_status("zero_only", now)))
    parameter = ros_command_supervisor.SCHEDULED_STOP_PARAMETER
    deadline_ns = 10_500_000_000
    request = lambda: node._set_scheduled_stop([Parameter(parameter, value=deadline_ns)])

    assert not request().successful
    assert node._arm(Trigger.Request(), Trigger.Response()).success
    assert node._awaiting_downstream_lease
    assert request().successful
    assert node._scheduled_stop_ns == deadline_ns

    node._candidate = PolicyCommand(Velocity(0.02, 0.0), 10.1)
    now_ns = deadline_ns
    node._publish(Velocity(0.02, 0.0))
    assert node._scheduled_stop_latched
    assert node._candidate is None
    assert output.publish.call_args.args[0] == Twist()

    now = 10.6
    fake_ros.feedback.snapshot.return_value = make_feedback(now, 1.6)
    node._on_downstream(String(data=watchdog_status("leased", now)))
    node._tick()
    assert not node._awaiting_downstream_lease
    assert output.publish.call_args.args[0] == Twist()

    late_candidate = TwistStamped()
    late_candidate.header.frame_id = COMMAND_FRAME
    late_candidate.header.stamp.sec = 10
    late_candidate.header.stamp.nanosec = 700_000_000
    late_candidate.twist.linear.x = 0.02
    now = 10.7
    fake_ros.feedback.snapshot.return_value = make_feedback(now, 1.7)
    node._on_downstream(String(data=watchdog_status("leased", now)))
    node._on_candidate(late_candidate)
    node._tick()
    assert output.publish.call_args.args[0] == Twist()
    assert not node._arm(Trigger.Request(), Trigger.Response()).success


def test_scheduled_stop_rejects_expired_downstream_status(fake_ros, monkeypatch):
    from rclpy.parameter import Parameter

    now = 10.0
    now_ns = 10_000_000_000
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: now)
    monkeypatch.setattr(ros_command_supervisor, "monotonic_ns", lambda: now_ns)
    fake_ros.feedback.snapshot.return_value = make_feedback(now, 1.0)
    node = ros_command_supervisor.CommandSupervisorNode()
    node._on_downstream(String(data=watchdog_status("zero_only", now)))
    assert node._arm(Trigger.Request(), Trigger.Response()).success

    now = 10.31
    now_ns = 10_310_000_000
    fake_ros.feedback.snapshot.return_value = make_feedback(now, 1.31)
    request = Parameter(
        ros_command_supervisor.SCHEDULED_STOP_PARAMETER,
        value=now_ns + 500_000_000,
    )
    assert not node._set_scheduled_stop([request]).successful


def test_readiness_does_not_arm_before_supervisor_owns_clock_evidence(fake_ros, monkeypatch):
    node = ros_command_supervisor.CommandSupervisorNode()
    _, _, output = fake_ros.publishers["command_safety_supervisor"]
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.0)
    node._on_downstream(String(data=watchdog_status("zero_only", 9.99)))
    feedback = make_feedback(10.0, 1.0)
    fake_ros.feedback.snapshot.return_value = replace(feedback, clock_publisher_count=0)
    assert not node._arm_readiness(Trigger.Request(), Trigger.Response()).success
    fake_ros.feedback.snapshot.return_value = replace(feedback, clock_publisher_count=1)
    assert node._arm_readiness(Trigger.Request(), Trigger.Response()).success
    assert node._arm_readiness(Trigger.Request(), Trigger.Response()).success
    output.publish.assert_not_called()
    fake_ros.feedback.snapshot.return_value = replace(feedback, clock_publisher_count=0)
    assert not node._arm(Trigger.Request(), Trigger.Response()).success
    fake_ros.feedback.snapshot.return_value = replace(feedback, clock_publisher_count=1)
    assert node._arm(Trigger.Request(), Trigger.Response()).success


def test_pilot_goal_margin_requires_nav2_safety_goal(fake_ros, monkeypatch):
    goal_topic = "/goal_pose"

    def parameters(node, name, default):
        values = {"safety_goal_topic": goal_topic, "safety_goal_tolerance_m": 0.24}
        return SimpleNamespace(value=values.get(name, default))

    monkeypatch.setattr(Node, "declare_parameter", parameters)
    with pytest.raises(ValueError, match="isolated Nav2 safety goal"):
        ros_command_supervisor.CommandSupervisorNode()
    goal_topic = "/policy_safety/goal_pose"
    node = ros_command_supervisor.CommandSupervisorNode()
    assert node._safety._goal_tolerance == 0.24


@pytest.mark.parametrize("created_nanoseconds", [25_000_000, 50_000_000])
def test_candidate_created_before_lease_ack_cannot_be_replayed_after_ack(fake_ros, monkeypatch, created_nanoseconds):
    node = ros_command_supervisor.CommandSupervisorNode()
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.0)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.0, 1.0)
    node._on_downstream(String(data=watchdog_status("zero_only", 10.0)))
    assert node._arm(Trigger.Request(), Trigger.Response()).success
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.05)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.05, 1.05)
    node._on_downstream(String(data=watchdog_status("leased", 10.05)))
    node._tick()
    assert not node._awaiting_downstream_lease
    candidate = TwistStamped()
    candidate.header.frame_id = COMMAND_FRAME
    candidate.header.stamp.sec = 10
    candidate.header.stamp.nanosec = created_nanoseconds
    candidate.twist.linear.x = 0.02
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.10)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.10, 1.10)
    node._on_downstream(String(data=watchdog_status("leased", 10.10)))
    node._on_candidate(candidate)
    node._tick()
    output = fake_ros.publishers["command_safety_supervisor"][2]
    assert output.publish.call_args.args[0] == Twist()
    # A newly created command after the acknowledgement may proceed.
    candidate.header.stamp.nanosec = 110_000_000
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.15)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.15, 1.15)
    node._on_downstream(String(data=watchdog_status("leased", 10.15)))
    node._on_candidate(candidate)
    node._tick()
    assert output.publish.call_args.args[0].linear.x > 0.0


def test_arm_readiness_exposes_supervisor_localization_source_snapshot(fake_ros, monkeypatch):
    import json
    node = ros_command_supervisor.CommandSupervisorNode()
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.0)
    feedback = replace(
        make_feedback(10.0, 1.0),
        is_localization_required=True,
        has_valid_localization=True,
        localization_reason="valid",
    )
    fake_ros.feedback.snapshot.return_value = feedback
    sample = {
        "valid": True, "epoch": 0, "amcl_pose_source_sim_ns": 1_000_000_000,
    }
    fake_ros.feedback.localization_measurement_readiness.return_value = sample
    fake_ros.feedback.localization_subscription_readiness.return_value = {
        "has_matched_subscriptions": True,
    }
    response = node._arm_readiness(Trigger.Request(), Trigger.Response())
    assert response.success is False
    payload = json.loads(response.message)
    assert payload["localization_measurement"] == sample
    assert payload["has_valid_localization"] is True


@pytest.mark.parametrize("offset_ns, stops", [(-1, False), (0, True), (1, True)])
def test_simulation_cutoff_is_exact_epoch_bound_and_cannot_rearm(fake_ros, monkeypatch, offset_ns, stops):
    from rclpy.parameter import Parameter
    from robot_aplus_rl.offline_control import Velocity
    clock = SimpleNamespace(wall=10.0)
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: clock.wall)
    fake_ros.feedback.snapshot.return_value = replace(make_feedback(10.0, 1.0), clock_publisher_count=1, sim_time_ns=1_000_000_000)
    node = ros_command_supervisor.CommandSupervisorNode()
    output = fake_ros.publishers["command_safety_supervisor"][2]
    node._on_downstream(String(data=watchdog_status("zero_only", 10.0)))
    assert node._arm(Trigger.Request(), Trigger.Response()).success
    clock.wall = 10.1
    fake_ros.feedback.snapshot.return_value = replace(make_feedback(10.1, 1.1), clock_publisher_count=1, sim_time_ns=1_100_000_000)
    node._on_downstream(String(data=watchdog_status("leased", 10.1)))
    node._tick()
    parameter = ros_command_supervisor.SCHEDULED_SIM_STOP_PARAMETER
    request = lambda value: node._set_scheduled_stop([Parameter(parameter, value=value)])
    assert request(2_000_000_000).successful
    assert not request(3_000_000_000).successful
    sim_ns = 2_000_000_000 + offset_ns
    feedback = replace(make_feedback(10.1, sim_ns / 1e9), clock_publisher_count=1, sim_time_ns=sim_ns)
    fake_ros.feedback.snapshot.return_value = feedback
    node._publish(Velocity(.02, .03), feedback=feedback)
    message = output.publish.call_args.args[0]
    assert (message == Twist()) is stops
    if stops:
        candidate = TwistStamped()
        candidate.header.frame_id = COMMAND_FRAME
        candidate.twist.linear.x = .02
        node._on_candidate(candidate)
        assert node._candidate is None
        node._publish(Velocity(.02, .03), feedback=feedback)
        assert output.publish.call_args.args[0] == Twist()
        assert not node._arm(Trigger.Request(), Trigger.Response()).success


@pytest.mark.parametrize("fault", ["epoch", "rewind", "stale", "missing_integer", "inconsistent_integer"])
def test_simulation_cutoff_clock_fault_latches_zero_without_auto_rearm(fake_ros, monkeypatch, fault):
    from rclpy.parameter import Parameter
    from robot_aplus_rl.offline_control import Velocity
    clock = SimpleNamespace(wall=10.0)
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: clock.wall)
    fake_ros.feedback.snapshot.return_value = replace(make_feedback(10.0, 1.0), clock_publisher_count=1, sim_time_ns=1_000_000_000)
    node = ros_command_supervisor.CommandSupervisorNode()
    node._on_downstream(String(data=watchdog_status("zero_only", 10.0)))
    assert node._arm(Trigger.Request(), Trigger.Response()).success
    clock.wall = 10.1
    live = replace(make_feedback(10.1, 1.1), clock_publisher_count=1, sim_time_ns=1_100_000_000)
    fake_ros.feedback.snapshot.return_value = live
    node._on_downstream(String(data=watchdog_status("leased", 10.1)))
    node._tick()
    assert node._set_scheduled_stop([Parameter(
        ros_command_supervisor.SCHEDULED_SIM_STOP_PARAMETER, value=2_000_000_000)]).successful
    if fault == "epoch": broken = replace(live, clock_epoch=1)
    elif fault == "rewind": broken = replace(live, has_clock_rewound=True)
    elif fault == "missing_integer": broken = replace(live, sim_time_ns=None)
    elif fault == "inconsistent_integer": broken = replace(live, sim_time_ns=1_200_000_000)
    else: broken = replace(live, clock_advanced_at=9.0)
    node._publish(Velocity(.02, 0.), feedback=broken)
    assert node._scheduled_stop_latched and node._candidate is None
    output = fake_ros.publishers["command_safety_supervisor"][2]
    assert output.publish.call_args.args[0] == Twist()
    node._publish(Velocity(.02, 0.), feedback=live)
    assert output.publish.call_args.args[0] == Twist()


def test_stale_downstream_invalidation_preserves_cause_before_terminal_clock_rejection(fake_ros, monkeypatch):
    from rclpy.parameter import Parameter

    clock = SimpleNamespace(wall=10.0)
    recorded = []
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: clock.wall)
    monkeypatch.setattr(
        ros_command_supervisor, "trace_event",
        lambda event, **fields: recorded.append({"event": event, **fields}),
    )
    fake_ros.feedback.snapshot.return_value = replace(
        make_feedback(10.0, 1.0), clock_publisher_count=1, sim_time_ns=1_000_000_000,
    )
    node = ros_command_supervisor.CommandSupervisorNode()
    node._on_downstream(String(data=watchdog_status("zero_only", 10.0)))
    assert node._arm(Trigger.Request(), Trigger.Response()).success
    clock.wall = 10.1
    fake_ros.feedback.snapshot.return_value = replace(
        make_feedback(10.1, 1.1), clock_publisher_count=1, sim_time_ns=1_100_000_000,
    )
    node._on_downstream(String(data=watchdog_status("leased", 10.1)))
    node._tick()
    assert not node._awaiting_downstream_lease
    assert node._set_scheduled_stop([Parameter(
        ros_command_supervisor.SCHEDULED_SIM_STOP_PARAMETER, value=2_000_000_000,
    )]).successful

    # Reproduce the observed causal boundary with fresh clock/sensors but an
    # old locally held native status. An independent observer cannot renew it.
    clock.wall = 10.454117468
    fake_ros.feedback.snapshot.return_value = replace(
        make_feedback(clock.wall, 1.3), clock_publisher_count=1, sim_time_ns=1_300_000_000,
    )
    node._tick()
    invalidations = [r for r in recorded if r["event"] == "supervisor_session_invalidated"]
    assert len(invalidations) == 1
    invalidation = invalidations[0]
    assert invalidation["reason"] == "downstream_stop"
    assert invalidation["arm_clock_epoch"] == invalidation["epoch"] == 0
    assert invalidation["clock_advanced_at"] == clock.wall
    assert invalidation["downstream_source_age_s"] == pytest.approx(0.354117468)
    latch = next(r for r in recorded if r["event"] == "scheduled_simulation_stop_latched")
    assert recorded.index(invalidation) < recorded.index(latch)
    assert latch["clock_valid"] is False
    assert latch["simulation_time_ns"] < latch["simulation_deadline_ns"]
    assert node._arm_clock_epoch is None
    assert not node._supervisor_session_active
    assert fake_ros.publishers["command_safety_supervisor"][2].publish.call_args.args[0] == Twist()

    # A later fresh status does not reopen the permanently stopped session.
    node._on_downstream(String(data=watchdog_status("leased", clock.wall)))
    node._tick()
    assert not node._arm(Trigger.Request(), Trigger.Response()).success
    assert sum(r["event"] == "supervisor_session_invalidated" for r in recorded) == 1


def test_pending_simulation_cutoff_blocks_motion_until_atomic_commit(fake_ros, monkeypatch):
    from rclpy.parameter import Parameter
    from robot_aplus_rl.offline_control import Velocity
    monkeypatch.setenv("ROBOT_APLUS_REQUIRE_SIMULATION_STOP", "1")
    clock = SimpleNamespace(wall=10.0)
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: clock.wall)
    fake_ros.feedback.snapshot.return_value = replace(
        make_feedback(10.0, 1.0), clock_publisher_count=1, sim_time_ns=1_000_000_000)
    node = ros_command_supervisor.CommandSupervisorNode()
    output = fake_ros.publishers["command_safety_supervisor"][2]
    node._on_downstream(String(data=watchdog_status("zero_only", 10.0)))
    assert node._arm(Trigger.Request(), Trigger.Response()).success
    clock.wall = 10.1
    live = replace(make_feedback(10.1, 1.1), clock_publisher_count=1, sim_time_ns=1_100_000_000)
    fake_ros.feedback.snapshot.return_value = live
    node._on_downstream(String(data=watchdog_status("leased", 10.1)))
    node._tick()
    message = TwistStamped()
    message.header.frame_id = COMMAND_FRAME
    message.header.stamp.sec = 10
    message.header.stamp.nanosec = 50_000_000
    message.twist.linear.x = .02
    node._on_candidate(message)
    assert node._candidate is None
    node._publish(Velocity(.02, .0), feedback=live)
    assert output.publish.call_args.args[0] == Twist()
    assert not node._confirm_terminal_cutoff(Trigger.Request(), Trigger.Response()).success
    for value in [True, 1_100_000_000, 121_100_000_001]:
        assert not node._set_scheduled_stop([Parameter(
            ros_command_supervisor.SCHEDULED_SIM_STOP_PARAMETER, value=value)]).successful
    assert node._set_scheduled_stop([Parameter(
        ros_command_supervisor.SCHEDULED_SIM_STOP_PARAMETER, value=2_000_000_000)]).successful
    node._publish(Velocity(.02, .0), feedback=live)
    assert output.publish.call_args.args[0] == Twist()  # Installed, but ACK not confirmed.
    response = node._confirm_terminal_cutoff(Trigger.Request(), Trigger.Response())
    assert response.success
    assert not node._confirm_terminal_cutoff(Trigger.Request(), Trigger.Response()).success
    node._on_candidate(message)  # Queued command created before guard acceptance.
    assert node._candidate is None
    message.header.stamp.nanosec = 120_000_000
    node._on_candidate(message)
    assert node._candidate is not None
    node._publish(Velocity(.02, .0), feedback=live)
    assert output.publish.call_args.args[0].linear.x == .02

def test_downstream_callback_timing_is_recorded_when_opted_in(fake_ros, monkeypatch):
    events = []
    monkeypatch.setenv("ROBOT_APLUS_TRACE_PATH", "/tmp/robot_aplus_callback_timing.jsonl")
    monkeypatch.setattr(
        ros_command_supervisor,
        "trace_event",
        lambda event, **fields: events.append({"event": event, **fields}),
    )
    node = ros_command_supervisor.CommandSupervisorNode()
    status_wall = ros_command_supervisor.monotonic()
    node._on_downstream(String(data=watchdog_status("zero_only", status_wall)))

    timing_events = [event for event in events if event["event"] == "downstream_callback_timing"]
    assert len(timing_events) == 1
    timing = timing_events[0]
    assert timing["callback_sequence"] == 1
    assert timing["callback_elapsed_ns"] >= 0
    assert timing["callback_thread_cpu_elapsed_ns"] >= 0
    assert timing["status_version"] == 1
    assert timing["source_wall"] == pytest.approx(status_wall)
    assert timing["successful"] is True


def test_downstream_callback_timing_records_failure_without_swallowing_it(fake_ros, monkeypatch):
    events = []
    monkeypatch.setenv("ROBOT_APLUS_TRACE_PATH", "/tmp/robot_aplus_callback_timing_failure.jsonl")
    monkeypatch.setattr(
        ros_command_supervisor,
        "trace_event",
        lambda event, **fields: events.append({"event": event, **fields}),
    )
    node = ros_command_supervisor.CommandSupervisorNode()

    def fail_processing(_message):
        raise RuntimeError("injected status processing failure")

    monkeypatch.setattr(node, "_process_downstream_status", fail_processing)
    with pytest.raises(RuntimeError, match="injected status processing failure"):
        node._on_downstream(String(data="zero_only"))
    timing_events = [event for event in events if event["event"] == "downstream_callback_timing"]
    assert len(timing_events) == 1
    assert timing_events[0]["successful"] is False
    assert timing_events[0]["callback_sequence"] == 1


def test_stamped_final_route_carries_same_boot_monotonic_source(fake_ros, monkeypatch):
    monkeypatch.setenv(ros_command_supervisor.SOURCE_DEADLINE_ENV, "0")
    node = ros_command_supervisor.CommandSupervisorNode()
    topic, kind, publisher = fake_ros.publishers[node._test_name]
    assert topic == FINAL_TOPIC
    assert kind is TwistStamped
    node._publish(ros_command_supervisor.Velocity())
    message = publisher.publish.call_args.args[0]
    assert message.header.frame_id == f"monotonic:{process_identity(os.getpid())['boot']}:{os.getpid()}"
    assert message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec > 0
    assert message.twist.linear.x == message.twist.angular.z == 0.0


def test_periodic_route_check_reuses_live_final_publisher_count(fake_ros, monkeypatch):
    node = ros_command_supervisor.CommandSupervisorNode()
    monkeypatch.setattr(ros_command_supervisor, "monotonic", lambda: 10.0)
    fake_ros.feedback.snapshot.return_value = make_feedback(10.0, 1.0)
    node._on_downstream(String(data=watchdog_status("zero_only", 10.0)))
    assert node._arm(Trigger.Request(), Trigger.Response()).success
    node._on_downstream(String(data=watchdog_status("leased", 10.0)))

    calls = Mock(side_effect=lambda topic: 2 if topic == FINAL_TOPIC else 1)
    trace = Mock()
    monkeypatch.setattr(node, "count_publishers", calls)
    monkeypatch.setattr(ros_command_supervisor, "trace_event", trace)
    node._tick()
    assert calls.call_count == 1
    calls.assert_called_once_with(FINAL_TOPIC)
    assert not node._supervisor_session_active
    assert fake_ros.publishers[node._test_name][2].publish.call_args.args[0] == Twist()
    publish_call, = [entry for entry in trace.call_args_list if entry.args == ("cmd_vel_publish_call",)]
    assert publish_call.kwargs["publisher_count"] == 2
