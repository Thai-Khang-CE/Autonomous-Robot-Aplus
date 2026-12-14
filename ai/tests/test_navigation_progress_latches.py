from __future__ import annotations

import pytest
from geometry_msgs.msg import Twist, TwistStamped

from verify_navigation_safety import ReadinessObserver


def _observer():
    observer = object.__new__(ReadinessObserver)
    observer.max_command_linear_mps = 0.07
    observer.max_command_angular_radps = 0.15
    observer.candidate_rows = []
    observer.final_rows = []
    observer.candidate_envelope_violation = False
    observer.final_command_envelope_violation = False
    return observer


@pytest.mark.parametrize(
    ("linear_x", "angular_z", "expected_violation"),
    [
        (0.0, 0.0, False),
        (0.07, -0.15, False),
        (-0.0001, 0.0, True),
        (0.0701, 0.0, True),
        (0.0, 0.1501, True),
    ],
)
def test_candidate_envelope_latch_matches_recorded_candidate_history(
    linear_x, angular_z, expected_violation
):
    observer = _observer()
    message = TwistStamped()
    message.header.stamp.sec = 12
    message.twist.linear.x = linear_x
    message.twist.angular.z = angular_z

    observer._on_candidate(message)

    assert observer.candidate_envelope_violation is expected_violation
    assert len(observer.candidate_rows) == 1
    assert observer.candidate_rows[0][2:4] == (linear_x, angular_z)


@pytest.mark.parametrize(
    ("linear_x", "angular_z", "expected_violation"),
    [
        (0.0, 0.0, False),
        (0.07, 0.15, False),
        (-0.0001, 0.0, True),
        (0.0701, 0.0, True),
        (0.0, -0.1501, True),
    ],
)
def test_final_command_envelope_latch_matches_recorded_command_history(
    linear_x, angular_z, expected_violation
):
    observer = _observer()
    message = Twist()
    message.linear.x = linear_x
    message.angular.z = angular_z

    observer._on_final(message)

    assert observer.final_command_envelope_violation is expected_violation
    assert len(observer.final_rows) == 1
    assert observer.final_rows[0][1:] == (linear_x, angular_z)


def test_envelope_latches_remain_set_after_later_valid_messages():
    observer = _observer()
    invalid_candidate = TwistStamped()
    invalid_candidate.twist.linear.x = 0.08
    valid_candidate = TwistStamped()
    valid_candidate.twist.linear.x = 0.01
    invalid_final = Twist()
    invalid_final.angular.z = 0.2
    valid_final = Twist()
    valid_final.angular.z = 0.01

    observer._on_candidate(invalid_candidate)
    observer._on_candidate(valid_candidate)
    observer._on_final(invalid_final)
    observer._on_final(valid_final)

    assert observer.candidate_envelope_violation is True
    assert observer.final_command_envelope_violation is True
    assert len(observer.candidate_rows) == 2
    assert len(observer.final_rows) == 2
