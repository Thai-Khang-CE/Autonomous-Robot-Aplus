import math

import pytest

from robot_aplus_rl.bounded_motion import (
    bounded_motion_window_is_valid,
    downstream_zero_latches_by_deadline,
)


@pytest.mark.parametrize("duration_s", [0.0, 0.5, 0.8])
def test_policy_motion_window_accepts_authorized_bounds(duration_s: float) -> None:
    assert bounded_motion_window_is_valid(duration_s, policy_controlled=True)


@pytest.mark.parametrize("duration_s", [-0.001, 0.800001, math.inf, math.nan])
def test_policy_motion_window_rejects_values_outside_authorized_bounds(
    duration_s: float,
) -> None:
    assert not bounded_motion_window_is_valid(duration_s, policy_controlled=True)


@pytest.mark.parametrize("duration_s", [0.0, 0.5])
def test_synthetic_motion_pulse_retains_original_bound(duration_s: float) -> None:
    assert bounded_motion_window_is_valid(duration_s, policy_controlled=False)


@pytest.mark.parametrize("duration_s", [0.500001, 0.8])
def test_synthetic_motion_pulse_rejects_policy_only_extension(
    duration_s: float,
) -> None:
    assert not bounded_motion_window_is_valid(duration_s, policy_controlled=False)


def test_downstream_zero_latch_allows_command_propagation_within_stop_limit() -> None:
    trigger = 100.0
    samples = [
        (trigger - 0.02, False),
        (trigger + 0.004, False),
        (trigger + 0.025, True),
        (trigger + 0.21, True),
    ]

    assert downstream_zero_latches_by_deadline(
        samples, trigger_wall_s=trigger, max_latency_s=0.85
    )


@pytest.mark.parametrize(
    "samples",
    [
        [(100.01, False), (100.86, True)],
        [(100.01, True), (100.02, False)],
        [(100.01, False), (100.02, False)],
        [(100.02, True), (100.01, True)],
        [(100.01, 1)],
        [(math.nan, True)],
        [(math.inf, True)],
        [(100.01, True), (100.02, "false")],
    ],
)
def test_downstream_zero_latch_rejects_late_invalid_or_reactivated_state(
    samples: list[tuple[object, object]],
) -> None:
    assert not downstream_zero_latches_by_deadline(
        samples, trigger_wall_s=100.0, max_latency_s=0.85
    )


@pytest.mark.parametrize(
    ("trigger_wall_s", "max_latency_s"),
    [
        (math.nan, 0.85),
        (100.0, math.inf),
        (1e308, 1e308),
        (100.0, -0.001),
        (True, 0.85),
        (100.0, True),
    ],
)
def test_downstream_zero_latch_rejects_invalid_clock_or_limit(
    trigger_wall_s: float, max_latency_s: float
) -> None:
    assert not downstream_zero_latches_by_deadline(
        [(100.1, True)],
        trigger_wall_s=trigger_wall_s,
        max_latency_s=max_latency_s,
    )


def test_downstream_zero_latch_accepts_zero_at_exact_deadline() -> None:
    assert downstream_zero_latches_by_deadline(
        [(100.85, True), (101.05, True)],
        trigger_wall_s=100.0,
        max_latency_s=0.85,
    )
