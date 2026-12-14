"""Preserve strict TF limits while joining independently delivered clock data."""
from collections import deque
import math
from types import SimpleNamespace
import pytest
from robot_aplus_rl.transform_sample_selection import (
    MapOdomSample, TRANSFORM_HISTORY_CAPACITY, select_map_odom_sample,
)


def sample(receipt=9.97, stamp=71.368, epoch=0, pose=(1., 2., .1)):
    return MapOdomSample(receipt, stamp, epoch, pose)


def select(rows, **overrides):
    args = dict(now_wall_s=10., current_sim_s=70.398, epoch=0,
                max_age_s=.3, max_future_s=1.000001)
    args.update(overrides)
    return select_map_odom_sample(rows, **args)


def test_actual_failure_timestamp_pattern_uses_previous_complete_valid_sample():
    previous = sample()
    pending = sample(9.99, 71.4, pose=(4., 5., .2))
    assert select([previous, pending]) is previous
    assert select([previous, pending]).pose_2d == (1., 2., .1)
    assert select([previous, pending], current_sim_s=70.404) is pending


def test_future_sample_alone_never_authorizes():
    assert select([sample(9.99, 71.4)]) is None


@pytest.mark.parametrize("latest", [
    sample(9.99, math.nan), sample(9.99, math.inf),
    sample(9.99, 70.), sample(9.69, 71.4), sample(10.001, 71.4),
    sample(9.99, 71.8), sample(9.99, 71.4, epoch=1),
    sample(9.99, 71.4, pose=(math.nan, 0., 0.)),
])
def test_invalid_stale_grossly_future_or_foreign_latest_sample_does_not_hide_behind_history(latest):
    assert select([sample(), latest]) is None


def test_stale_or_previous_epoch_history_cannot_satisfy_pending_transform():
    pending = sample(9.99, 71.4)
    assert select([sample(9.69), pending]) is None
    assert select([sample(epoch=1), pending]) is None
    assert select([sample(stamp=70.), pending]) is None


@pytest.mark.parametrize("query", [
    {"current_sim_s":None}, {"current_sim_s":math.nan},
    {"epoch":-1}, {"epoch":True}, {"max_age_s":-.1},
    {"max_future_s":math.inf}, {"now_wall_s":math.nan},
])
def test_invalid_clock_epoch_and_budget_queries_reject(query):
    assert select([sample()], **query) is None


def test_selection_never_rewrites_source_receipt_or_extends_age_budget():
    previous = sample()
    pending = sample(9.99, 71.4)
    assert select([previous, pending]).received_wall_s == 9.97
    assert select([previous, pending], now_wall_s=10.271) is None


def test_history_lookup_is_bounded():
    old_valid = sample()
    pending = sample(9.99, 71.4)
    assert select([old_valid] + [pending]*TRANSFORM_HISTORY_CAPACITY) is None


def test_current_epoch_recovery_needs_new_data():
    prior = sample(epoch=0)
    assert select([prior], epoch=1) is None
    fresh = sample(epoch=1)
    assert select([fresh], epoch=1) is fresh
