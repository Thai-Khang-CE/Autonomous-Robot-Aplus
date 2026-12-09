"""Fail-closed validation for Nav2 commands before the policy safety supervisor."""

from __future__ import annotations

import math


NAV2_MAX_CLOCK_LEAD_NS = 20_000_000
NAV2_CLOCK_WAIT_S = 0.050


def nav2_clock_wait_decision(
    *, source_sim_ns: int, observed_sim_ns: int | None, source_epoch: int,
    observed_epoch: int, received_wall_s: float, now_wall_s: float,
) -> str:
    """Allow forwarding only after the same-epoch clock reaches the source stamp."""
    if observed_sim_ns is None or observed_epoch != source_epoch:
        return "reject"
    age = now_wall_s - received_wall_s
    if not 0.0 <= age < NAV2_CLOCK_WAIT_S:
        return "reject"
    lead = source_sim_ns - observed_sim_ns
    if lead > NAV2_MAX_CLOCK_LEAD_NS:
        return "reject"
    return "wait" if lead > 0 else "revalidate"



def nav2_command_rejection_reason(
    *,
    linear_x: float,
    linear_y: float,
    linear_z: float,
    angular_x: float,
    angular_y: float,
    angular_z: float,
    frame_id: str,
    source_sim_ns: int,
    current_sim_ns: int | None,
    epoch_started_sim_ns: int | None,
    clock_received_wall_s: float | None,
    now_wall_s: float,
    max_linear_mps: float,
    max_angular_radps: float,
    max_source_age_s: float = 0.300,
    future_tolerance_s: float = 0.000002,
) -> str | None:
    """Return a fail-closed reason, or ``None`` for a fresh planar command.

    Nav2 header stamps and ``current_sim_ns`` are ROS simulation time. Wall
    freshness uses only monotonic receipt timestamps. The two domains are never
    subtracted from one another.
    """
    values = (linear_x, linear_y, linear_z, angular_x, angular_y, angular_z)
    if not all(math.isfinite(value) for value in values):
        return "non_finite_command"
    if frame_id not in {"base_link", "base_footprint"}:
        return "unsupported_command_frame"
    if any(value != 0.0 for value in (linear_y, linear_z, angular_x, angular_y)):
        return "non_planar_command"
    if linear_x < 0.0 or linear_x > max_linear_mps or abs(angular_z) > max_angular_radps:
        return "command_outside_benchmark_envelope"
    if current_sim_ns is None or epoch_started_sim_ns is None:
        return "simulation_clock_not_ready"
    if source_sim_ns <= 0:
        return "invalid_source_stamp"
    if source_sim_ns < epoch_started_sim_ns:
        return "command_from_previous_simulation_epoch"
    future_tolerance_ns = int(future_tolerance_s * 1_000_000_000)
    age_ns = current_sim_ns - source_sim_ns
    if age_ns < -future_tolerance_ns:
        return "source_stamp_in_future"
    if age_ns > int(max_source_age_s * 1_000_000_000):
        return "source_command_stale"
    if clock_received_wall_s is None:
        return "simulation_clock_not_observed"
    clock_age_wall_s = now_wall_s - clock_received_wall_s
    if not 0.0 <= clock_age_wall_s <= max_source_age_s:
        return "simulation_clock_stale"
    return None
