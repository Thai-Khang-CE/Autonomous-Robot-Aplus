"""Offline checks for the two-component stopping evidence contract."""

from pathlib import Path
import sys

import pytest

pytest.importorskip("rclpy")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from qualify_gazebo_stop import envelope_stopping_metrics


@pytest.mark.parametrize("mode, linear, angular", [
    ("reverse_yaw", 0.0, -0.05),
    ("arc", 0.02, 0.04),
])
def test_envelope_requires_real_motion_and_both_streams_to_settle(mode, linear, angular):
    truth = [
        (0.88, 0.90, 0.01, 0.0, "leased", False, angular * 0.10),
        (0.90, 0.95, 0.01 + linear * 0.02, 0.0, "leased", False,
         angular * 0.12),
    ]
    odom = [(0.90, 0.97, truth[-1][2], 0.0, linear, truth[-1][6], angular)]
    for sim, wall in ((0.92, 1.10), (0.96, 1.16), (1.04, 1.24), (1.14, 1.34)):
        truth.append((sim, wall, truth[-1][2], 0.0, "expired", True, truth[-1][6]))
        odom.append((sim, wall, truth[-1][2], 0.0, 0.0, truth[-1][6], 0.0))
    result = envelope_stopping_metrics(truth, odom, 1.0, mode)
    assert result["stop_odom_wall_s"] == pytest.approx(0.10)
    assert result["final_odom_mps"] == 0
    assert result["final_odom_radps"] == 0

    invalid = odom.copy()
    invalid[0] = (0.90, 0.97, truth[1][2], 0.0, 0.0, truth[1][6], -angular)
    with pytest.raises(AssertionError, match="required pre-fault components"):
        envelope_stopping_metrics(truth, invalid, 1.0, mode)


def test_envelope_rejects_unsettled_yaw_even_if_translation_is_still():
    truth = [(0.88, 0.90, 0.01, 0.0, "leased", False, -0.005),
             (0.90, 0.95, 0.01, 0.0, "leased", False, -0.006)]
    odom = [(0.90, 0.97, 0.01, 0.0, 0.0, -0.006, -0.05)]
    for sim, wall in ((0.92, 1.10), (0.96, 1.16), (1.04, 1.24), (1.14, 1.34)):
        truth.append((sim, wall, 0.01, 0.0, "expired", True, -0.006))
        odom.append((sim, wall, 0.01, 0.0, 0.0, -0.006, -0.02))
    with pytest.raises(AssertionError, match="both linear and angular motion"):
        envelope_stopping_metrics(truth, odom, 1.0, "reverse_yaw")


def test_status_parser_accepts_correlated_event_and_historical_format(tmp_path):
    from qualify_gazebo_stop import ground_truth
    path = tmp_path / "watchdog.log"
    path.write_text(
        'data: "leased wheel_targets_zero=false sim=1.000000 wall=42.000000 '
        'x=0.001000 y=0.000000 yaw=0.002000"\n'
        'data: "emergency_stop wheel_targets_zero=true sim=1.020000 '
        'wall=42.020000 x=0.001000 y=0.000000 yaw=0.002000 '
        'stop_event=trial-stop-42 stop_received_wall=42.015000"\n'
    )
    rows = ground_truth(path)
    assert [row[4] for row in rows] == ["leased", "emergency_stop"]
    assert rows[1][1] == 42.02


def test_status_parser_accepts_current_watchdog_epoch_metadata(tmp_path):
    from qualify_gazebo_stop import ground_truth
    path = tmp_path / "watchdog_current_format.log"
    path.write_text(
        'data: "zero_only wheel_targets_zero=true sim=2.000000 wall=109.500000 '
        'boot=12345678-1234-5678-1234-567812345678 epoch=3 pid=4242 '
        'x=0.000000 y=0.000000 yaw=0.000000 stop_event=none stop_received_wall=0.000000"\n'
    )
    rows = ground_truth(path)
    assert len(rows) == 1
    assert rows[0][4:6] == ("zero_only", True)
    assert rows[0][0:2] == (2.0, 109.5)


def test_immediate_stop_dispatches_both_independent_paths():
    from unittest.mock import Mock
    from verify_policy_navigation import STOP_EVENT, dispatch_immediate_stop
    requests = Mock()
    gazebo = Mock()
    publisher = Mock()
    sentinel = object()
    requests.submit.return_value = sentinel
    result = dispatch_immediate_stop(requests, gazebo, publisher, "stop-77")
    assert result is sentinel
    args = requests.submit.call_args.args
    assert args[0] == gazebo.request
    assert args[1] == STOP_EVENT
    assert args[2].data == "stop-77"
    assert publisher.publish.call_args.args[0].data == "stop-77"
