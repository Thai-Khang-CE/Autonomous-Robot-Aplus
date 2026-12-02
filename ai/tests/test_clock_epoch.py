"""Clock epochs must stop output and discard all data from the prior simulation."""

from dataclasses import replace
from time import monotonic
from unittest.mock import Mock

import pytest

pytest.importorskip("rclpy")
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from robot_aplus_rl import ros_policy_inputs
from robot_aplus_rl.command_supervisor import (
    CommandSafetySupervisor, PolicyCommand, StopReason,
)
from robot_aplus_rl.config import load_env_config
from robot_aplus_rl.offline_control import Velocity
from test_command_supervisor import make_feedback


def clock(sec, nanosec=0):
    message = Clock()
    message.clock.sec = sec
    message.clock.nanosec = nanosec
    return message


@pytest.fixture
def source(monkeypatch):
    tf = Mock()
    monkeypatch.setattr(ros_policy_inputs, "Buffer", lambda: tf)
    monkeypatch.setattr(ros_policy_inputs, "TransformListener", lambda *_: Mock())
    node = Mock()
    node.count_publishers.return_value = 1
    inputs = ros_policy_inputs.RosPolicyInputs(node)
    return inputs, node, tf


def test_startup_waits_for_three_advancing_clock_messages(source):
    inputs, node, _ = source
    assert inputs.snapshot().has_clock_rewound
    inputs._on_clock(clock(0, 1_000_000))
    inputs._on_clock(clock(0, 2_000_000))
    assert inputs.snapshot().has_clock_rewound
    inputs._on_clock(clock(0, 3_000_000))
    feedback = inputs.snapshot()
    assert not feedback.has_clock_rewound
    assert feedback.clock_epoch == 0
    assert feedback.clock_publisher_count == 1
    assert feedback.inputs is None
    assert node.count_publishers.called


def test_backward_jump_invalidates_sensor_goal_tf_and_requires_new_epoch(source):
    inputs, _, tf = source
    for value in (1, 2, 3):
        inputs._on_clock(clock(value))
    scan = LaserScan()
    scan.header.stamp.sec = 3
    odom = Odometry()
    odom.header.stamp.sec = 3
    inputs._on_scan(scan)
    inputs._on_odom(odom)
    inputs._on_goal(PoseStamped())
    inputs._on_clock(clock(0, 1_000_000))
    fault = inputs.snapshot()
    assert fault.clock_epoch == 1
    assert fault.has_clock_rewound
    assert fault.inputs is None
    assert inputs._scan is None and not inputs._odom and inputs._goal is None
    tf.clear.assert_called_once()
    inputs._on_clock(clock(0, 2_000_000))
    inputs._on_clock(clock(0, 3_000_000))
    recovered = inputs.snapshot()
    assert not recovered.has_clock_rewound
    assert recovered.clock_epoch == 1
    assert recovered.inputs is None  # old scan, TF and goal cannot re-arm


@pytest.mark.parametrize("invalid", [clock(-1), clock(1, 1_000_000_000)])
def test_invalid_clock_starts_new_epoch_without_unsafe_time(source, invalid):
    inputs, _, tf = source
    for value in (1, 2, 3):
        inputs._on_clock(clock(value))
    inputs._on_clock(invalid)
    feedback = inputs.snapshot()
    assert feedback.clock_epoch == 1
    assert feedback.has_clock_rewound
    assert feedback.sim_time is None
    assert feedback.clock_advanced_at is None
    tf.clear.assert_called_once()


def test_duplicate_clock_publisher_blocks_arm_and_disarms_active_session(source):
    inputs, node, _ = source
    for value in (1, 2, 3):
        inputs._on_clock(clock(value))
    node.count_publishers.return_value = 2
    assert inputs.snapshot().clock_publisher_count == 2
    safety = CommandSafetySupervisor(load_env_config())
    ready = make_feedback(10.0, 1.0)
    assert not safety.arm(10.0, replace(ready, clock_publisher_count=2))
    assert safety.arm(10.0, replace(ready, clock_publisher_count=1))
    decision = safety.tick(
        10.1, PolicyCommand(Velocity(0.02, 0.01), 10.1),
        replace(make_feedback(10.1, 1.1), clock_publisher_count=2),
        has_exclusive_route=True,
    )
    assert decision.reason == StopReason.CLOCK_FAULT
    assert decision.velocity == Velocity()


def test_pause_requires_advancing_clock_and_reset_requires_rearm():
    safety = CommandSafetySupervisor(load_env_config())
    assert safety.arm(10.0, make_feedback(10.0, 1.0))
    safety.tick(10.1, None, make_feedback(10.1, 1.1), has_exclusive_route=True)
    paused = replace(make_feedback(10.35, 1.1), clock_advanced_at=10.0)
    decision = safety.tick(10.35, None, paused, has_exclusive_route=True)
    assert decision.reason == StopReason.CLOCK_FAULT
    assert decision.velocity == Velocity()
    assert safety.arm(10.5, replace(make_feedback(10.5, 0.1),
                                     clock_epoch=1, has_clock_rewound=True)) is False
    assert safety.arm(10.6, replace(make_feedback(10.6, 0.2),
                                     clock_epoch=1)) is True
    changed = safety.tick(
        10.7, PolicyCommand(Velocity(0.02, 0.0), 10.7),
        replace(make_feedback(10.7, 0.3), clock_epoch=2),
        has_exclusive_route=True,
    )
    assert changed.reason == StopReason.CLOCK_FAULT
    assert changed.velocity == Velocity()


def test_watchdog_reset_opens_epoch_even_if_ros_clock_misses_zero(source):
    inputs, _, tf = source
    for value in (1, 2, 3):
        inputs._on_clock(clock(value))
    inputs._on_scan(LaserScan())
    inputs._on_goal(PoseStamped())
    inputs._on_downstream_status(String(data="reset wheel_targets_zero=true"))
    assert inputs.snapshot().clock_epoch == 1
    assert inputs.snapshot().has_clock_rewound
    assert inputs._scan is None and inputs._goal is None
    tf.clear.assert_called_once()
    inputs._on_downstream_status(String(data="reset wheel_targets_zero=true"))
    assert inputs.snapshot().clock_epoch == 1
    for value in (4, 5, 6):
        inputs._on_clock(clock(value))
    assert inputs.snapshot().has_clock_rewound  # downstream reset latch is still active
    inputs._on_downstream_status(String(data="zero_only wheel_targets_zero=true"))
    assert not inputs.snapshot().has_clock_rewound
    assert inputs.snapshot().inputs is None  # fresh scan, odom, goal and TF still needed


def test_direct_gazebo_reset_invalidates_epoch_when_ros_bridge_misses_jump(source):
    inputs, node, tf = source
    gazebo = Mock()
    gazebo.topic_info.return_value = ([object()], [])
    inputs._gazebo = gazebo
    inputs._gazebo_clock_publishers = 1
    inputs._gazebo_topology_checked_at = monotonic()
    for value in (1, 2, 3):
        inputs._on_clock(clock(value))
    inputs._on_scan(LaserScan())
    from types import SimpleNamespace
    inputs._on_gazebo_clock(SimpleNamespace(sim=SimpleNamespace(sec=3, nsec=0)))
    assert not inputs.snapshot().has_clock_rewound
    inputs._on_gazebo_clock(SimpleNamespace(sim=SimpleNamespace(sec=0, nsec=0)))
    feedback = inputs.snapshot()
    assert feedback.clock_epoch == 1
    assert feedback.has_clock_rewound
    assert feedback.inputs is None
    assert inputs._scan is None
    tf.clear.assert_called_once()
    # ROS clock can keep advancing; old sensor state is still discarded.
    for value in (4, 5, 6):
        inputs._on_clock(clock(value))
    assert inputs.snapshot().clock_epoch == 1
    assert inputs.snapshot().inputs is None
    node.count_publishers.assert_called_with('/clock')


def test_direct_gazebo_clock_stale_and_duplicate_sources_block_arm(source):
    inputs, _, _ = source
    gazebo = Mock()
    gazebo.topic_info.return_value = ([object(), object()], [])
    inputs._gazebo = gazebo
    inputs._gazebo_clock_publishers = 2
    inputs._gazebo_topology_checked_at = monotonic()
    for value in (1, 2, 3):
        inputs._on_clock(clock(value))
    assert inputs.snapshot().clock_publisher_count == 0
    inputs._gazebo_clock_publishers = 1
    assert inputs.snapshot().clock_publisher_count == 1
    inputs._gazebo_topology_checked_at = 1.0
    assert inputs.snapshot().clock_publisher_count == 0
    inputs._gazebo_topology_checked_at = monotonic()
    inputs._gazebo_clock_received_at = 1.0
    assert inputs.snapshot().has_clock_rewound
    from types import SimpleNamespace
    inputs._on_gazebo_clock(SimpleNamespace(sim=SimpleNamespace(sec=3, nsec=0)))
    assert not inputs.snapshot().has_clock_rewound
    gazebo.topic_info.assert_not_called()  # supervisor tick reads only cached topology


def test_isolated_gazebo_topology_updates_cache_and_ignores_invalid_lines(source):
    from io import StringIO
    inputs, _, _ = source
    process = Mock()
    process.stdout = StringIO(f"invalid\n{monotonic():.9f} 1\n")
    inputs._gazebo_topology_process = process
    inputs._read_gazebo_topology()
    assert inputs._gazebo_clock_publishers == 1
    assert monotonic() - inputs._gazebo_topology_checked_at < 0.1
