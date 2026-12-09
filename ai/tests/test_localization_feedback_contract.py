from __future__ import annotations

import math

import pytest

from robot_aplus_rl.localization_feedback_contract import (
    localization_error_limits,
    validate_amcl_motion_update_thresholds,
)


def _contract(position: float = 0.05, yaw: float = 0.1):
    return {
        "localization": {
            "maximum_map_odom_position_error_m": position,
            "maximum_map_odom_yaw_error_rad": yaw,
        }
    }


def test_contract_requires_protocol_and_runtime_bounds_to_match():
    limits = localization_error_limits(_contract(), _contract())

    assert limits.maximum_position_error_m == 0.05
    assert limits.maximum_yaw_error_rad == 0.1


def test_contract_accepts_errors_at_the_configured_boundary():
    limits = localization_error_limits(_contract(), _contract())

    assert limits.accepts(0.05, 0.1)


@pytest.mark.parametrize(
    ("position_error", "yaw_error"),
    [(0.050001, 0.0), (0.0, 0.100001), (math.nan, 0.0), (0.0, math.inf)],
)
def test_contract_rejects_excessive_or_nonfinite_localization_errors(
    position_error: float, yaw_error: float
):
    limits = localization_error_limits(_contract(), _contract())

    assert not limits.accepts(position_error, yaw_error)


def test_contract_rejects_protocol_runtime_mismatch():
    with pytest.raises(ValueError, match="do not match"):
        localization_error_limits(_contract(0.05, 0.1), _contract(0.25, 0.25))


def test_contract_rejects_relaxed_localization_bounds():
    with pytest.raises(ValueError, match="qualified Stage C ceiling"):
        localization_error_limits(_contract(0.25, 0.25), _contract(0.25, 0.25))


def test_contract_rejects_missing_localization_bounds():
    with pytest.raises(ValueError, match="lacks valid map-to-odom limits"):
        localization_error_limits({}, {})


def _amcl_runtime_contract(distance: float = 0.02, angle: float = 0.04):
    return {"localization": {
        "amcl_update_min_d_m": distance,
        "amcl_update_min_a_rad": angle,
    }}


def _nav2_amcl_config(distance: float = 0.02, angle: float = 0.04):
    return {"amcl": {"ros__parameters": {
        "update_min_d": distance,
        "update_min_a": angle,
    }}}


def test_amcl_thresholds_match_the_runtime_localization_contract():
    assert validate_amcl_motion_update_thresholds(
        _nav2_amcl_config(), _amcl_runtime_contract()
    ) == (0.02, 0.04)


@pytest.mark.parametrize(
    ("distance", "angle"),
    [(0.25, 0.2), (0.02, 0.2), (0.25, 0.04)],
)
def test_amcl_threshold_mismatch_fails_closed(distance: float, angle: float):
    with pytest.raises(ValueError, match="do not match the frozen runtime contract"):
        validate_amcl_motion_update_thresholds(
            _nav2_amcl_config(distance, angle), _amcl_runtime_contract()
        )


@pytest.mark.parametrize(
    ("distance", "angle"),
    [(0.0, 0.04), (-0.02, 0.04), (math.nan, 0.04), (0.02, math.inf)],
)
def test_amcl_thresholds_must_be_finite_and_positive(distance: float, angle: float):
    with pytest.raises(ValueError, match="finite and positive"):
        validate_amcl_motion_update_thresholds(
            _nav2_amcl_config(distance, angle), _amcl_runtime_contract()
        )


def test_amcl_threshold_validator_rejects_missing_parameters():
    with pytest.raises(ValueError, match="missing or invalid"):
        validate_amcl_motion_update_thresholds({}, _amcl_runtime_contract())
