from __future__ import annotations

import math
from collections.abc import Iterable


MAX_BOUNDED_POLICY_WINDOW_S = 0.8
MAX_BOUNDED_SYNTHETIC_PULSE_S = 0.5
MAX_CONTROLLED_POLICY_PILOT_WINDOW_S = 2.5


def _is_finite_number(value: object) -> bool:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def bounded_motion_window_is_valid(
    duration_s: float, *, policy_controlled: bool
) -> bool:
    maximum_s = (
        MAX_BOUNDED_POLICY_WINDOW_S
        if policy_controlled
        else MAX_BOUNDED_SYNTHETIC_PULSE_S
    )
    return math.isfinite(duration_s) and 0.0 <= duration_s <= maximum_s



def controlled_policy_pilot_is_valid(
    duration_s: float, *,
    is_policy_controlled: bool,
    is_benchmark_navigation: bool,
    is_navigation_episode: bool,
    has_external_abort_guard: bool,
    pulse_duration_s: float,
    max_linear_mps: float,
    max_angular_radps: float,
) -> bool:
    """Keep a longer pilot inside the existing deadline and spatial envelope.

    This is a separate, explicitly selected pilot. Original smoke limits,
    controller limits and the frozen benchmark episode contract do not change.
    """
    return (
        _is_finite_number(duration_s)
        and MAX_BOUNDED_POLICY_WINDOW_S < duration_s <= MAX_CONTROLLED_POLICY_PILOT_WINDOW_S
        and is_policy_controlled is True
        and is_benchmark_navigation is True
        and is_navigation_episode is False
        and has_external_abort_guard is True
        and _is_finite_number(pulse_duration_s) and pulse_duration_s == 0.0
        and _is_finite_number(max_linear_mps) and 0.0 < max_linear_mps <= 0.02
        and _is_finite_number(max_angular_radps) and 0.0 < max_angular_radps <= 0.04
    )

def downstream_zero_latches_by_deadline(
    samples: Iterable[tuple[float, bool]],
    *,
    trigger_wall_s: float,
    max_latency_s: float,
) -> bool:
    """Require the downstream wheel target to latch zero and stay there.

    The timestamps must be monotonic wall-clock observations from one clock
    domain. Samples before the trigger are ignored for the latch decision, but
    the whole input must remain well-formed and ordered.
    """
    if (
        not _is_finite_number(trigger_wall_s)
        or not _is_finite_number(max_latency_s)
        or max_latency_s < 0.0
    ):
        return False

    deadline_wall_s = trigger_wall_s + max_latency_s
    if not _is_finite_number(deadline_wall_s):
        return False
    previous_wall_s: float | None = None
    first_zero_wall_s: float | None = None

    try:
        for sample in samples:
            if not isinstance(sample, (tuple, list)) or len(sample) != 2:
                return False
            wall_s, wheel_targets_zero = sample
            if (
                not _is_finite_number(wall_s)
                or type(wheel_targets_zero) is not bool
                or (previous_wall_s is not None and wall_s <= previous_wall_s)
            ):
                return False
            previous_wall_s = float(wall_s)

            if wall_s < trigger_wall_s:
                continue
            if first_zero_wall_s is None:
                if wheel_targets_zero:
                    if wall_s > deadline_wall_s:
                        return False
                    first_zero_wall_s = float(wall_s)
                elif wall_s >= deadline_wall_s:
                    return False
            elif not wheel_targets_zero:
                return False
    except (TypeError, ValueError, OverflowError):
        return False

    return first_zero_wall_s is not None
