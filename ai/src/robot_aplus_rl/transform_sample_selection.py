"""Choose a coherent planar map/odom TF sample without widening time limits."""
from __future__ import annotations

from dataclasses import dataclass
import math
from collections.abc import Sequence

from .navigation_readiness import transform_stamp_is_valid

TRANSFORM_HISTORY_CAPACITY = 32


@dataclass(frozen=True)
class MapOdomSample:
    received_wall_s: float
    stamp_sim_s: float
    epoch: int
    pose_2d: tuple[float, float, float]


def _finite(value) -> bool:
    return type(value) in (int, float) and math.isfinite(value)


def _well_formed(sample) -> bool:
    return (
        isinstance(sample, MapOdomSample)
        and type(sample.epoch) is int and sample.epoch >= 0
        and _finite(sample.received_wall_s) and _finite(sample.stamp_sim_s)
        and isinstance(sample.pose_2d, tuple) and len(sample.pose_2d) == 3
        and all(_finite(value) for value in sample.pose_2d)
    )


def select_map_odom_sample(
    samples: Sequence[MapOdomSample], *, now_wall_s: float,
    current_sim_s: float | None, epoch: int, max_age_s: float,
    max_future_s: float,
) -> MapOdomSample | None:
    """Return a still-valid complete sample, never the unconfirmed future one.

    A fresh postdated transform can arrive before the matching independent
    clock subscription. Only in that case may an already-received earlier
    sample satisfy the original timestamp and receipt-age contract. The
    unconfirmed lead itself is bounded by the existing freshness budget.
    No sample's receipt time, stamp, epoch or planar pose is rewritten.
    """
    if (not samples or type(epoch) is not int or epoch < 0
            or not all(_finite(value) for value in (
                now_wall_s, current_sim_s, max_age_s, max_future_s))
            or max_age_s < 0.0 or max_future_s < 0.0):
        return None
    recent = samples[-TRANSFORM_HISTORY_CAPACITY:]
    latest = recent[-1]
    if (not _well_formed(latest) or latest.epoch != epoch
            or not 0.0 <= now_wall_s - latest.received_wall_s <= max_age_s):
        return None
    if transform_stamp_is_valid(
        latest.stamp_sim_s, current_sim_s, max_age_s=max_age_s,
        max_future_s=max_future_s,
    ):
        return latest
    unconfirmed_lead = latest.stamp_sim_s - current_sim_s - max_future_s
    if not 0.0 < unconfirmed_lead <= max_age_s:
        # Malformed, stale, grossly future or previous-epoch data cannot be
        # hidden by an otherwise valid history entry.
        return None
    for sample in reversed(recent[:-1]):
        if (_well_formed(sample) and sample.epoch == epoch
                and 0.0 <= now_wall_s - sample.received_wall_s <= max_age_s
                and transform_stamp_is_valid(
                    sample.stamp_sim_s, current_sim_s, max_age_s=max_age_s,
                    max_future_s=max_future_s,
                )):
            return sample
    return None
