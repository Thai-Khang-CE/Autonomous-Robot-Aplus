from __future__ import annotations

import math

import pytest

from robot_aplus_rl.localization_feedback_refresh import (
    amcl_measurement_is_fresh_after_request,
    localization_refresh_retry_is_allowed,
    no_motion_refresh_is_allowed,
)


def _refresh_request(**overrides):
    values = {
        "localization_required": True,
        "has_valid_localization": False,
        "localization_reason": "localization_measurement_stale_or_future",
        "request_pending": False,
        "attempts": 0,
        "current_sim_s": 10.0,
        "last_request_sim_s": 9.0,
        "supervisor_armed": False,
        "downstream_armed": False,
        "watchdog_state": "zero_only",
        "wheel_targets_zero": True,
    }
    values.update(overrides)
    return no_motion_refresh_is_allowed(**values)


def test_refresh_is_allowed_only_for_recoverable_stale_localization_while_disarmed():
    assert _refresh_request()
    assert not _refresh_request(supervisor_armed=True)
    assert not _refresh_request(downstream_armed=True)
    assert not _refresh_request(watchdog_state="leased")
    assert not _refresh_request(wheel_targets_zero=False)
    assert not _refresh_request(localization_reason="localization_covariance_invalid")
    assert not _refresh_request(has_valid_localization=True)
    assert not _refresh_request(localization_required=False)
    assert not _refresh_request(request_pending=True)


def test_refresh_is_rate_limited_and_bounded():
    assert not _refresh_request(current_sim_s=10.099, last_request_sim_s=10.0)
    assert _refresh_request(current_sim_s=10.101, last_request_sim_s=10.0)
    assert not _refresh_request(attempts=12)


@pytest.mark.parametrize("current_sim_s", [math.nan, math.inf, -math.inf])
def test_refresh_rejects_invalid_simulation_time(current_sim_s: float):
    assert not _refresh_request(current_sim_s=current_sim_s)


def _measurement(**overrides):
    values = {
        "request_wall_s": 100.0,
        "request_sim_ns": 10_000_000_000,
        "previous_source_sim_ns": 9_900_000_000,
        "received_wall_s": 100.1,
        "source_sim_ns": 10_033_000_000,
        "current_sim_ns": 10_100_000_000,
        "scan_sim_ns": 10_033_000_000,
        "sample_epoch": 2,
        "active_epoch": 2,
        "epoch_started_sim_ns": 10_000_000_000,
    }
    values.update(overrides)
    return amcl_measurement_is_fresh_after_request(**values)


def test_fresh_post_request_measurement_in_current_epoch_is_accepted():
    assert _measurement()


@pytest.mark.parametrize(
    "overrides",
    [
        {"received_wall_s": 99.999},
        {"source_sim_ns": 9_999_999_999},
        {"source_sim_ns": 9_950_000_000},
        {"source_sim_ns": 9_900_000_000},
        {"current_sim_ns": 10_333_000_001},
        {"sample_epoch": 1},
        {"active_epoch": 3},
        {"source_sim_ns": 10_200_000_000, "current_sim_ns": 10_100_000_000},
        {"source_sim_ns": 10_033_000_000, "scan_sim_ns": 10_200_000_000},
        {"source_sim_ns": -1},
        {"request_wall_s": math.inf},
    ],
)
def test_stale_pre_request_cross_epoch_or_unsynchronized_measurement_is_rejected(overrides):
    assert not _measurement(**overrides)


def test_historical_322ms_localization_measurement_is_rejected_despite_fresh_receipt():
    assert not _measurement(
        request_sim_ns=8_200_000_000,
        previous_source_sim_ns=8_000_000_000,
        source_sim_ns=8_267_000_000,
        current_sim_ns=8_589_000_000,
        scan_sim_ns=8_267_000_000,
    )


def test_exact_300ms_localization_measurement_boundary_is_checked_in_integer_time():
    assert _measurement(
        request_sim_ns=9_000_000_000,
        previous_source_sim_ns=9_500_000_000,
        source_sim_ns=10_000_000_000,
        current_sim_ns=10_300_000_000,
        scan_sim_ns=10_000_000_000,
    )
    assert not _measurement(
        request_sim_ns=9_000_000_000,
        previous_source_sim_ns=9_500_000_000,
        source_sim_ns=10_000_000_000,
        current_sim_ns=10_300_000_001,
        scan_sim_ns=10_000_000_000,
    )


def _supervisor_readiness(**overrides):
    sample = {
        "valid": True, "epoch": 2, "epoch_started_sim_ns": 10_000_000_000,
        "current_sim_ns": 10_100_000_000,
        "map_transform_scan_sim_ns": 10_033_000_000,
        "map_transform_received_monotonic_ns": 100_050_000_000,
        "amcl_pose_source_sim_ns": 10_033_000_000,
        "amcl_pose_received_monotonic_ns": 100_050_000_000,
        "scan_source_sim_ns": 10_033_000_000,
    }
    sample.update(overrides.pop("sample", {}))
    status = {
        "epoch": 2, "localization_required": True,
        "has_valid_localization": True, "localization_reason": "valid",
        "localization_measurement": sample,
    }
    status.update(overrides.pop("status", {}))
    return status, overrides


def test_supervisor_readiness_accepts_fresh_post_request_current_epoch_sample():
    from robot_aplus_rl.localization_feedback_refresh import supervisor_localization_is_fresh_after_request
    status, _ = _supervisor_readiness()
    assert supervisor_localization_is_fresh_after_request(
        request_wall_ns=100_000_000_000, request_sim_ns=10_020_000_000,
        active_epoch=2, now_wall_ns=100_080_000_000,
        status=status,
    )


@pytest.mark.parametrize(
    "request_overrides, sample, state",
    [
        ({}, {"amcl_pose_received_monotonic_ns": 99_999_999_999}, {}),
        ({}, {"current_sim_ns": 10_340_000_001}, {}),
        ({}, {"map_transform_received_monotonic_ns": 99_700_000_000}, {}),
        ({}, {"epoch": 1}, {}),
        ({}, {}, {"status": {"has_valid_localization": False}}),
        ({}, {"scan_source_sim_ns": 10_300_000_000}, {}),
    ],
)
def test_supervisor_readiness_rejects_stale_or_untrusted_measurement(request_overrides, sample, state):
    from robot_aplus_rl.localization_feedback_refresh import supervisor_localization_is_fresh_after_request
    status, _ = _supervisor_readiness(sample=sample, status=state.pop("status", {}))
    args = {
        "request_wall_ns": 100_000_000_000, "request_sim_ns": 10_030_000_000,
        "active_epoch": 2, "now_wall_ns": 100_080_000_000,
        "status": status,
    }
    args.update(request_overrides)
    args.update(state)
    assert not supervisor_localization_is_fresh_after_request(**args)


def test_supervisor_readiness_allows_current_map_tf_when_amcl_correction_is_reused():
    from robot_aplus_rl.localization_feedback_refresh import supervisor_localization_is_fresh_after_request
    status, _ = _supervisor_readiness(sample={
        "amcl_pose_source_sim_ns": 10_032_000_000,
        "amcl_pose_received_monotonic_ns": 100_050_000_000,
        "map_transform_scan_sim_ns": 10_033_000_000,
        "scan_source_sim_ns": 10_033_000_000,
        "current_sim_ns": 10_100_000_000,
    })
    assert supervisor_localization_is_fresh_after_request(
        request_wall_ns=100_000_000_000,
        request_sim_ns=10_034_000_000,
        active_epoch=2,
        now_wall_ns=100_080_000_000,
        status=status,
    )



def _refresh_retry(**overrides):
    values = {
        "localization_required": True,
        "has_valid_localization": False,
        "localization_reason": "localization_missing",
        "localization_detail": "odometry_tf_lookup_failed",
        "request_pending": False,
        "previous_request_acknowledged": True,
        "attempts": 1,
        "current_sim_s": 10.2,
        "last_request_sim_s": 10.0,
        "supervisor_armed": False,
        "downstream_armed": False,
        "watchdog_state": "zero_only",
        "wheel_targets_zero": True,
        "epoch_matches": True,
        "sensor_state_fresh": True,
    }
    values.update(overrides)
    return localization_refresh_retry_is_allowed(**values)


def test_localization_refresh_retries_after_exact_tf_lookup_failure_while_zero_only():
    assert _refresh_retry()


@pytest.mark.parametrize(
    "overrides",
    [
        {"previous_request_acknowledged": False},
        {"localization_detail": "unclassified_failure"},
        {"localization_required": False},
        {"has_valid_localization": True},
        {"supervisor_armed": True},
        {"downstream_armed": True},
        {"watchdog_state": "leased"},
        {"wheel_targets_zero": False},
        {"epoch_matches": False},
        {"sensor_state_fresh": False},
        {"request_pending": True},
        {"attempts": 12},
        {"current_sim_s": 10.099},
        {"localization_reason": "clock_rewound"},
    ],
)
def test_localization_refresh_retry_rejects_unsafe_or_unbounded_state(overrides):
    assert not _refresh_retry(**overrides)


def test_worker_refresh_requires_isolated_stale_amcl_pose():
    from robot_aplus_rl.localization_feedback_refresh import worker_amcl_pose_needs_refresh

    status = {
        "input_session_active": True,
        "localization_required": True,
        "has_valid_localization": True,
        "localization_reason": "valid",
        "failures": ["worker_amcl_pose_stale_or_future"],
        "localization_ages_s": {"amcl_pose": 0.31, "map_transform": 0.01},
    }
    assert worker_amcl_pose_needs_refresh(status, 0.3)
    for age in (0.3, -0.31, float("nan"), True):
        assert not worker_amcl_pose_needs_refresh(
            {**status, "localization_ages_s": {"amcl_pose": age}}, 0.3,
        )
    assert not worker_amcl_pose_needs_refresh(
        {**status, "failures": [*status["failures"], "worker_epoch_mismatch"]}, 0.3,
    )
