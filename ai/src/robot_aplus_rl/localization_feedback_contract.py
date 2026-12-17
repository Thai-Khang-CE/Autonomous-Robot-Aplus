"""Fail-closed helpers for the Stage C AMCL pose-accuracy contract."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any


_MAXIMUM_POSITION_ERROR_M = 0.05
_MAXIMUM_YAW_ERROR_RAD = 0.1


@dataclass(frozen=True)
class LocalizationErrorLimits:
    """Localization bounds shared by the working protocol and runtime contract."""

    maximum_position_error_m: float
    maximum_yaw_error_rad: float

    def accepts(self, position_error_m: float, yaw_error_rad: float) -> bool:
        values = (position_error_m, yaw_error_rad)
        return (
            all(math.isfinite(value) for value in values)
            and position_error_m <= self.maximum_position_error_m
            and yaw_error_rad <= self.maximum_yaw_error_rad
        )


def localization_error_limits(
    protocol: Mapping[str, Any], runtime_contract: Mapping[str, Any]
) -> LocalizationErrorLimits:
    """Resolve equal, finite protocol/runtime bounds without allowing relaxation."""

    try:
        protocol_bounds = protocol["localization"]
        runtime_bounds = runtime_contract["localization"]
        protocol_values = (
            float(protocol_bounds["maximum_map_odom_position_error_m"]),
            float(protocol_bounds["maximum_map_odom_yaw_error_rad"]),
        )
        runtime_values = (
            float(runtime_bounds["maximum_map_odom_position_error_m"]),
            float(runtime_bounds["maximum_map_odom_yaw_error_rad"]),
        )
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError("protocol/runtime contract lacks valid map-to-odom limits") from exc

    if not all(math.isfinite(value) and value > 0 for value in protocol_values + runtime_values):
        raise ValueError("map-to-odom limits must be finite positive numbers")
    if protocol_values != runtime_values:
        raise ValueError("protocol and runtime map-to-odom limits do not match")
    if (protocol_values[0] > _MAXIMUM_POSITION_ERROR_M
            or protocol_values[1] > _MAXIMUM_YAW_ERROR_RAD):
        raise ValueError("map-to-odom limits exceed the qualified Stage C ceiling")

    return LocalizationErrorLimits(*protocol_values)


def validate_amcl_motion_update_thresholds(
    nav2_config: Mapping[str, Any], runtime_contract: Mapping[str, Any]
) -> tuple[float, float]:
    """Require AMCL correction cadence to match the frozen runtime contract.

    The policy input contract invalidates a map-to-odom correction after bounded
    odometry travel. AMCL must therefore be configured to request corrections
    before that bound is reached. A slower Nav2 default leaves policy input
    without a valid goal-localization estimate while the robot is moving.
    """

    try:
        amcl_parameters = nav2_config["amcl"]["ros__parameters"]
        localization_parameters = runtime_contract["localization"]
        actual = (
            float(amcl_parameters["update_min_d"]),
            float(amcl_parameters["update_min_a"]),
        )
        expected = (
            float(localization_parameters["amcl_update_min_d_m"]),
            float(localization_parameters["amcl_update_min_a_rad"]),
        )
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError("Nav2 AMCL update thresholds are missing or invalid") from exc

    if not all(math.isfinite(value) and value > 0.0 for value in actual + expected):
        raise ValueError("Nav2 AMCL update thresholds must be finite and positive")
    if actual != expected:
        raise ValueError(
            "Nav2 AMCL update_min_d/update_min_a do not match the frozen runtime "
            f"contract: actual={actual}, expected={expected}"
        )
    return actual
