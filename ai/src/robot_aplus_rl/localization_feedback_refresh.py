"""Fail-closed eligibility and validation for disarmed AMCL no-motion refreshes."""

from __future__ import annotations

import math


RECOVERABLE_LOCALIZATION_REASONS = frozenset({
    "localization_missing",
    "localization_stream_stale",
    "localization_measurement_stale_or_future",
})
RECOVERABLE_LOCALIZATION_DETAILS = frozenset({
    "odometry_tf_lookup_failed",
    "amcl_pose_not_observed",
    "no_amcl_pose_at_or_before_map_transform",
    "no_map_transform_in_current_sim_time",
    "map_transform_measurement_age",
})


def localization_refresh_retry_is_allowed(
    *,
    localization_required: bool,
    has_valid_localization: bool,
    localization_reason: str,
    localization_detail: str | None,
    request_pending: bool,
    previous_request_acknowledged: bool,
    attempts: int,
    current_sim_s: float,
    last_request_sim_s: float | None,
    supervisor_armed: bool,
    downstream_armed: bool,
    watchdog_state: str,
    wheel_targets_zero: bool,
    epoch_matches: bool,
    sensor_state_fresh: bool,
    minimum_interval_sim_s: float = 0.10,
    maximum_attempts: int = 12,
) -> bool:
    """Permit only an acknowledged, bounded no-motion retry while fully disarmed."""
    if (
        type(previous_request_acknowledged) is not bool
        or previous_request_acknowledged is not True
        or type(epoch_matches) is not bool
        or epoch_matches is not True
        or type(sensor_state_fresh) is not bool
        or sensor_state_fresh is not True
        or localization_detail not in RECOVERABLE_LOCALIZATION_DETAILS
    ):
        return False
    return no_motion_refresh_is_allowed(
        localization_required=localization_required,
        has_valid_localization=has_valid_localization,
        localization_reason=localization_reason,
        request_pending=request_pending,
        attempts=attempts,
        current_sim_s=current_sim_s,
        last_request_sim_s=last_request_sim_s,
        supervisor_armed=supervisor_armed,
        downstream_armed=downstream_armed,
        watchdog_state=watchdog_state,
        wheel_targets_zero=wheel_targets_zero,
        minimum_interval_sim_s=minimum_interval_sim_s,
        maximum_attempts=maximum_attempts,
    )


def worker_amcl_pose_needs_refresh(status: dict, maximum_age_s: float) -> bool:
    """Identify stale AMCL pose as the only obstacle to worker readiness."""
    if (status.get("input_session_active") is not True
            or status.get("localization_required") is not True
            or status.get("has_valid_localization") is not True
            or status.get("localization_reason") != "valid"
            or status.get("failures") != ["worker_amcl_pose_stale_or_future"]):
        return False
    ages = status.get("localization_ages_s")
    age = ages.get("amcl_pose") if isinstance(ages, dict) else None
    return type(age) in (int, float) and math.isfinite(age) and age > maximum_age_s


def no_motion_refresh_is_allowed(
    *,
    localization_required: bool,
    has_valid_localization: bool,
    localization_reason: str,
    request_pending: bool,
    attempts: int,
    current_sim_s: float,
    last_request_sim_s: float | None,
    supervisor_armed: bool,
    downstream_armed: bool,
    watchdog_state: str,
    wheel_targets_zero: bool,
    minimum_interval_sim_s: float = 0.10,
    maximum_attempts: int = 12,
) -> bool:
    """Allow a refresh only for recoverable localization staleness while disarmed."""
    if (
        type(localization_required) is not bool
        or type(has_valid_localization) is not bool
        or type(request_pending) is not bool
        or type(supervisor_armed) is not bool
        or type(downstream_armed) is not bool
        or type(wheel_targets_zero) is not bool
        or type(attempts) is not int
        or type(maximum_attempts) is not int
        or attempts < 0
        or maximum_attempts <= 0
        or attempts >= maximum_attempts
        or not math.isfinite(current_sim_s)
        or not math.isfinite(minimum_interval_sim_s)
        or minimum_interval_sim_s <= 0.0
    ):
        return False
    if last_request_sim_s is not None and not math.isfinite(last_request_sim_s):
        return False
    if (
        not localization_required
        or has_valid_localization
        or localization_reason not in RECOVERABLE_LOCALIZATION_REASONS
        or request_pending
        or supervisor_armed
        or downstream_armed
        or watchdog_state != "zero_only"
        or not wheel_targets_zero
    ):
        return False
    return (
        last_request_sim_s is None
        or current_sim_s - last_request_sim_s >= minimum_interval_sim_s
    )


def amcl_measurement_is_fresh_after_request(
    *,
    request_wall_s: float,
    request_sim_ns: int,
    previous_source_sim_ns: int | None,
    received_wall_s: float,
    source_sim_ns: int,
    current_sim_ns: int,
    scan_sim_ns: int,
    sample_epoch: int,
    active_epoch: int,
    epoch_started_sim_ns: int,
    maximum_age_sim_ns: int = 300_000_000,
    maximum_scan_skew_sim_ns: int = 150_000_000,
) -> bool:
    """Validate a real AMCL pose received after a request using integer ROS times."""
    if (
        not math.isfinite(request_wall_s)
        or not math.isfinite(received_wall_s)
        or received_wall_s < request_wall_s
        or type(request_sim_ns) is not int
        or type(source_sim_ns) is not int
        or type(current_sim_ns) is not int
        or type(scan_sim_ns) is not int
        or type(epoch_started_sim_ns) is not int
        or type(maximum_age_sim_ns) is not int
        or type(maximum_scan_skew_sim_ns) is not int
        or maximum_age_sim_ns <= 0
        or maximum_scan_skew_sim_ns <= 0
        or type(sample_epoch) is not int
        or type(active_epoch) is not int
        or sample_epoch != active_epoch
        or source_sim_ns <= request_sim_ns
        or (previous_source_sim_ns is not None and (
            type(previous_source_sim_ns) is not int
            or source_sim_ns <= previous_source_sim_ns
        ))
        or not epoch_started_sim_ns <= source_sim_ns <= current_sim_ns
        or not 0 <= current_sim_ns - source_sim_ns <= maximum_age_sim_ns
        or abs(source_sim_ns - scan_sim_ns) > maximum_scan_skew_sim_ns
    ):
        return False
    return True


def supervisor_localization_is_fresh_after_request(
    *,
    request_wall_ns: int,
    request_sim_ns: int,
    active_epoch: int,
    now_wall_ns: int,
    status: dict,
    maximum_age_sim_ns: int = 300_000_000,
    maximum_wall_age_ns: int = 300_000_000,
    maximum_scan_skew_sim_ns: int = 150_000_000,
) -> bool:
    """Validate localization from the supervisor after a no-motion update request.

    AMCL may reuse a filter correction while publishing fresh map-to-odom TF from later
    scans. Therefore this validates the correction's epoch and receipt after the request,
    while applying the 300 ms source-age bound to the underlying map-to-odom measurement.
    Overall arm readiness is checked separately before the caller can report pre-arm ready.
    """
    if (
        type(request_wall_ns) is not int
        or type(request_sim_ns) is not int
        or type(active_epoch) is not int
        or type(now_wall_ns) is not int
        or not isinstance(status, dict)
        or status.get("localization_required") is not True
        or status.get("has_valid_localization") is not True
        or status.get("localization_reason") != "valid"
        or type(status.get("epoch")) is not int
        or status["epoch"] != active_epoch
    ):
        return False
    sample = status.get("localization_measurement")
    if not isinstance(sample, dict) or sample.get("valid") is not True:
        return False
    integer_fields = (
        "epoch", "epoch_started_sim_ns", "current_sim_ns",
        "map_transform_scan_sim_ns", "map_transform_received_monotonic_ns",
        "amcl_pose_source_sim_ns", "amcl_pose_received_monotonic_ns",
        "scan_source_sim_ns",
    )
    if any(type(sample.get(name)) is not int for name in integer_fields):
        return False
    if sample["epoch"] != active_epoch:
        return False
    if not (
        sample["epoch_started_sim_ns"] <= request_sim_ns <= sample["current_sim_ns"]
        and sample["epoch_started_sim_ns"] <= sample["map_transform_scan_sim_ns"]
        <= sample["current_sim_ns"]
        and sample["epoch_started_sim_ns"] <= sample["amcl_pose_source_sim_ns"]
        <= sample["current_sim_ns"]
        and sample["epoch_started_sim_ns"] <= sample["scan_source_sim_ns"]
        <= sample["current_sim_ns"]
    ):
        return False
    map_age = sample["current_sim_ns"] - sample["map_transform_scan_sim_ns"]
    map_receipt_age = now_wall_ns - sample["map_transform_received_monotonic_ns"]
    return (
        sample["amcl_pose_source_sim_ns"] <= sample["map_transform_scan_sim_ns"] + 1
        and sample["amcl_pose_received_monotonic_ns"] >= request_wall_ns
        and sample["amcl_pose_received_monotonic_ns"] <= now_wall_ns
        and 0 <= map_age <= maximum_age_sim_ns
        and 0 <= map_receipt_age <= maximum_wall_age_ns
        and abs(sample["map_transform_scan_sim_ns"] - sample["scan_source_sim_ns"])
        <= maximum_scan_skew_sim_ns
    )
