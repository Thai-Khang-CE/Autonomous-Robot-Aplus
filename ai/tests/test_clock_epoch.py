"""Clock epochs must stop output and discard all data from the prior simulation."""

from dataclasses import replace
from io import StringIO
import json
from time import monotonic, monotonic_ns
from unittest.mock import Mock

import pytest

pytest.importorskip("rclpy")
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from robot_aplus_rl import command_trace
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


def test_close_marks_clock_monitor_closing_before_localization_probe_close(source):
    inputs, _, _ = source
    observed = []

    class Probe:
        def close(self):
            observed.append(inputs._gazebo_clock_monitor_closing)

    inputs._localization_probe = Probe()
    inputs.close()

    assert observed == [True]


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


def test_epoch_invalidation_trace_records_monotonic_reason_and_observed_clock_reset_state(
    source, monkeypatch,
):
    inputs, _, _ = source
    queue = command_trace._TraceQueue(8)
    monkeypatch.setattr(command_trace, "_PATH", "/unused/epoch-invalidation-test")
    monkeypatch.setattr(command_trace, "_QUEUE", queue)
    monkeypatch.setattr(command_trace, "_DROPPED", 0)
    monkeypatch.setattr(ros_policy_inputs, "trace_event", command_trace.trace_event)

    inputs._clock_epoch = 4
    inputs._sim_time = 3.0
    inputs._sim_time_ns = 3_000_000_000
    inputs._reset_status_seen = False
    inputs._on_clock(clock(2, 500_000_000))

    record = queue.get()
    assert record["event"] == "policy_input_epoch_invalidated"
    assert record["clock"] == "CLOCK_MONOTONIC"
    assert type(record["monotonic_ns"]) is int and record["monotonic_ns"] > 0
    assert record["reason"] == "ros_clock_backward_sample"
    assert record["source"] == "ros_clock_backward_sample"
    assert record["previous_worker_epoch"] == 4
    assert record["next_worker_epoch"] == 5
    assert record["previous_ros_sim_time_ns"] == 3_000_000_000
    assert record["incoming_ros_sim_time_ns"] == 2_500_000_000
    assert record["watchdog_reset_status_seen"] is False

    inputs._clock_recovery_pending = False
    inputs._reset_status_seen = False
    inputs._sim_time_ns = 2_500_000_000
    inputs._on_downstream_status(String(data="reset epoch=5 sim=0"))
    reset_record = queue.get()
    assert reset_record["event"] == "policy_input_epoch_invalidated"
    assert reset_record["reason"] == "downstream_watchdog_reset_status"
    assert reset_record["previous_worker_epoch"] == 5
    assert reset_record["next_worker_epoch"] == 6
    assert reset_record["previous_ros_sim_time_ns"] == 2_500_000_000
    assert reset_record["watchdog_reset_status_seen"] is False
    assert reset_record["status_prefix"] == "reset epoch=5 sim=0"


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


def _clock_status(inputs, *, sequence, epoch, sim_ns, valid=True):
    now_ns = monotonic_ns()
    inputs._record_gazebo_clock_status({
        "sequence": sequence,
        "epoch": epoch,
        "received_monotonic_ns": now_ns,
        "emitted_monotonic_ns": now_ns,
        "valid": valid,
        "sim_time_ns": sim_ns if valid else None,
    })


def _enable_clock_monitor(inputs):
    inputs._monitor_gazebo_clock = True
    process = Mock()
    process.poll.return_value = None
    inputs._gazebo_clock_monitor_process = process


def test_isolated_gazebo_reset_invalidates_epoch_when_ros_bridge_misses_jump(source):
    inputs, node, tf = source
    _enable_clock_monitor(inputs)
    inputs._gazebo_clock_publishers = 1
    inputs._gazebo_topology_checked_at = monotonic()
    for value in (1, 2, 3):
        inputs._on_clock(clock(value))
    inputs._on_scan(LaserScan())
    _clock_status(inputs, sequence=1, epoch=0, sim_ns=3_000_000_000)
    assert not inputs.snapshot().has_clock_rewound
    _clock_status(inputs, sequence=2, epoch=1, sim_ns=0)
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
    node.count_publishers.assert_called_with("/clock")


def test_isolated_gazebo_clock_stale_and_duplicate_sources_block_arm(source):
    inputs, _, _ = source
    _enable_clock_monitor(inputs)
    inputs._gazebo_clock_publishers = 2
    inputs._gazebo_topology_checked_at = monotonic()
    for value in (1, 2, 3):
        inputs._on_clock(clock(value))
    assert inputs.snapshot().clock_publisher_count == 0
    inputs._gazebo_clock_publishers = 1
    inputs._gazebo_topology_checked_at = 1.0
    assert inputs.snapshot().clock_publisher_count == 0
    inputs._gazebo_topology_checked_at = monotonic()
    _clock_status(inputs, sequence=1, epoch=0, sim_ns=3_000_000_000)
    assert inputs.snapshot().clock_publisher_count == 1
    inputs._gazebo_clock_received_ns = 1
    assert inputs.snapshot().has_clock_rewound


def test_clock_monitor_stream_fresh_status_then_process_exit_fails_closed(source):
    inputs, _, _ = source
    _enable_clock_monitor(inputs)
    process = inputs._gazebo_clock_monitor_process
    process.pid = 4242
    inputs._gazebo_clock_boot_id = "boot-test"
    now_ns = monotonic_ns()
    process.stdout = StringIO(json.dumps({
        "schema": 1,
        "clock_type": "CLOCK_MONOTONIC",
        "boot_id": "boot-test",
        "pid": 4242,
        "sequence": 1,
        "epoch": 0,
        "received_monotonic_ns": now_ns,
        "emitted_monotonic_ns": now_ns,
        "valid": True,
        "sim_time_ns": 2_000_000_000,
    }) + "\n")
    inputs._gazebo_clock_monitor_closing = True
    inputs._read_gazebo_clock_status()
    assert inputs._gazebo_clock_sequence == 1
    assert inputs._gazebo_last_sim_time_ns == 2_000_000_000
    assert inputs._gazebo_clock_monitor_fault is None
    assert inputs._apply_gazebo_clock_events()
    process.poll.return_value = 1
    assert not inputs._apply_gazebo_clock_events()
    assert inputs._gazebo_clock_monitor_fault == "clock_monitor_process_exited"
    assert inputs._clock_epoch == 1


def test_clock_monitor_malformed_status_latches_a_fail_closed_fault(source):
    inputs, _, _ = source
    _enable_clock_monitor(inputs)
    process = inputs._gazebo_clock_monitor_process
    process.pid = 4242
    inputs._gazebo_clock_boot_id = "boot-test"
    process.stdout = StringIO("not-json\n")
    inputs._gazebo_clock_monitor_closing = True
    inputs._read_gazebo_clock_status()
    assert inputs._gazebo_clock_monitor_fault.startswith("clock_monitor_status_invalid:")
    assert not inputs._apply_gazebo_clock_events()
    assert inputs._clock_epoch == 1


def test_isolated_gazebo_topology_updates_cache_and_ignores_invalid_lines(source):
    from io import StringIO
    inputs, _, _ = source
    process = Mock()
    process.stdout = StringIO(f"invalid\n{monotonic():.9f} 1\n")
    inputs._gazebo_topology_process = process
    inputs._read_gazebo_topology()
    assert inputs._gazebo_clock_publishers == 1
    assert monotonic() - inputs._gazebo_topology_checked_at < 0.1
