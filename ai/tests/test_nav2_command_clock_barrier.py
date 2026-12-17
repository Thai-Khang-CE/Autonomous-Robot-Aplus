"""Replay delivery order through the real Stage C observer methods."""

from collections import deque
from pathlib import Path
import sys
from unittest.mock import Mock

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("gz.transport13")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from geometry_msgs.msg import TwistStamped
from rosgraph_msgs.msg import Clock
from verify_navigation_safety import ReadinessObserver


class ObserverFixture:
    _on_clock = ReadinessObserver._on_clock
    _on_nav2_command = ReadinessObserver._on_nav2_command
    _nav2_rejection = ReadinessObserver._nav2_rejection
    _resolve_pending_nav2_command = ReadinessObserver._resolve_pending_nav2_command
    _record_nav2_command = ReadinessObserver._record_nav2_command
    _finish_nav2_command = ReadinessObserver._finish_nav2_command

    def __init__(self):
        self.clock_sim_ns = 32_654_000_000
        self.clock_sim = self.clock_previous = 32.654
        self.clock_received = 10.0
        self.clock_count = 1
        self.clock_rewinds = 0
        self.clock_epoch_started_sim_ns = 0
        self.clock_rows = []
        self.map_odom_history = deque(maxlen=32)
        self.watchdog_epoch = 0
        self.nav2_command_sequence = 0
        self.nav2_command_rows = []
        self.nav2_pending_command = None
        self.nav2_command_path_failed = False
        self.nav2_goal_published = True
        self.nav2_supervisor_armed = True
        self.nav2_downstream_armed = True
        self.nav2_post_arm_inputs_fresh = True
        self.max_command_linear_mps = 0.02
        self.max_command_angular_radps = 0.04
        self.stop_requests = Mock()
        self.publish_candidate = Mock()


@pytest.mark.parametrize("continuation", ["clock_arrives", "clock_rewind", "timeout"])
def test_observer_clock_barrier_replays_pilot_delivery_order(continuation, monkeypatch):
    now = 10.0
    monkeypatch.setattr("verify_stage_c_navigation_prearm.time.monotonic", lambda: now)
    observer = ObserverFixture()
    message = TwistStamped()
    message.header.frame_id = "base_link"
    message.header.stamp.sec = 32
    message.header.stamp.nanosec = 660_000_000
    message.twist.linear.x = 0.006101296748965979
    message.twist.angular.z = -0.014686651527881622
    observer._on_nav2_command(message)
    observer.publish_candidate.assert_not_called()
    assert observer.nav2_command_rows[-1][6] == "deferred"
    now = 10.013
    if continuation == "timeout":
        now = 10.051
        observer._resolve_pending_nav2_command()
    else:
        clock = Clock()
        clock.clock.sec = 32 if continuation == "clock_arrives" else 31
        clock.clock.nanosec = 660_000_000
        observer._on_clock(clock)
    assert observer.nav2_pending_command is None
    if continuation == "clock_arrives":
        observer.publish_candidate.assert_called_once_with(message.twist.linear.x, message.twist.angular.z)
        observer.stop_requests.publish.assert_not_called()
        assert observer.nav2_command_rows[-1][6] == "accepted"
    else:
        observer.publish_candidate.assert_not_called()
        observer.stop_requests.publish.assert_called_once()
        assert observer.nav2_command_rows[-1][6] == "rejected"
