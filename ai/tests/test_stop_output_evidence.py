from pathlib import Path
import sys

import pytest

pytest.importorskip("rclpy")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from verify_policy_navigation import verify_stop_output


def publication(started, finished, velocity):
    return {
        "event": "cmd_vel_publish_return",
        "publish_started_ns": round(started * 1e9),
        "publish_finished_ns": round(finished * 1e9),
        "linear_x": velocity,
        "angular_z": 0.0,
    }


def test_reader_backlog_is_separate_from_supervisor_output():
    sent = [publication(10.004, 10.005, 0.02), publication(10.015, 10.016, 0.0)]
    observed = [(10.017, 0.02, 0.0), (10.018, 0.0, 0.0)]
    assert verify_stop_output(sent, observed, 10.0, 10.01, 10.016) == 10.018


def test_actually_published_post_detection_nonzero_fails():
    sent = [publication(10.012, 10.013, 0.02), publication(10.015, 10.016, 0.0)]
    with pytest.raises(AssertionError, match="published nonzero"):
        verify_stop_output(sent, [(10.018, 0.0, 0.0)], 10.0, 10.01, 10.016)


def test_nonzero_after_reader_zero_fails():
    sent = [publication(10.015, 10.016, 0.0)]
    observed = [(10.018, 0.0, 0.0), (10.019, 0.02, 0.0)]
    with pytest.raises(AssertionError, match="observer received nonzero"):
        verify_stop_output(sent, observed, 10.0, 10.01, 10.016)


def test_missing_zero_source_fails():
    with pytest.raises(AssertionError, match="missing from source trace"):
        verify_stop_output([], [(10.018, 0.0, 0.0)], 10.0, 10.01, 10.016)
