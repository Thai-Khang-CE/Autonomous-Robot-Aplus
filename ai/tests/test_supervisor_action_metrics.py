from __future__ import annotations

import pytest

from robot_aplus_rl.benchmark_result_ingestion import (
    IngestionError,
    _supervisor_action_metrics,
)


BOOT = "metric-test-boot"
WORKER_PID = 33
SUPERVISOR_PID = 44
CANDIDATE_TICK_NS = 1_000_000_000


def _worker_trace(*, epoch: int = 2, include_candidate: bool = True):
    rows = [{
        "event": "policy_feedback_decision", "clock": "CLOCK_MONOTONIC",
        "boot_id": BOOT, "pid": WORKER_PID,
        "tick_started_monotonic_ns": CANDIDATE_TICK_NS,
        "clock_epoch": epoch, "monotonic_ns": CANDIDATE_TICK_NS + 1,
    }]
    if include_candidate:
        rows.append({
            "event": "policy_candidate", "clock": "CLOCK_MONOTONIC",
            "boot_id": BOOT, "pid": WORKER_PID,
            "tick_started_monotonic_ns": CANDIDATE_TICK_NS,
            "candidate_created_at": CANDIDATE_TICK_NS / 1e9,
            "linear_x": 0.08, "angular_z": -0.03,
            "monotonic_ns": CANDIDATE_TICK_NS + 2,
        })
    return rows


def _supervisor_trace(*, published: list[tuple[float, float]] | None = None,
                      epoch: int = 2, tagged: bool = True, returns: bool = True):
    published = published or [(0.08, -0.03)]
    rows = []
    for index, (linear, angular) in enumerate(published, start=1):
        timer_sequence = index if tagged else None
        base_ns = 2_000_000_000 + index * 100
        rows.extend([
            {"event": "timer_start", "sequence": index,
             "clock": "CLOCK_MONOTONIC", "boot_id": BOOT,
             "pid": SUPERVISOR_PID, "monotonic_ns": base_ns},
            {"event": "cmd_vel_publish_call", "sequence": index,
             "timer_sequence": timer_sequence, "clock": "CLOCK_MONOTONIC",
             "boot_id": BOOT, "pid": SUPERVISOR_PID,
             "linear_x": linear, "angular_z": angular,
             "monotonic_ns": base_ns + 10},
        ])
        if returns:
            rows.append({
                "event": "cmd_vel_publish_return", "sequence": index,
                "timer_sequence": timer_sequence, "clock": "CLOCK_MONOTONIC",
                "boot_id": BOOT, "pid": SUPERVISOR_PID,
                "linear_x": linear, "angular_z": angular,
                "monotonic_ns": base_ns + 20,
            })
        rows.extend([
            {"event": "supervisor_decision", "sequence": index,
             "clock": "CLOCK_MONOTONIC", "boot_id": BOOT,
             "pid": SUPERVISOR_PID, "epoch": epoch,
             "candidate_created_at": CANDIDATE_TICK_NS / 1e9,
             "monotonic_ns": base_ns + 30},
            {"event": "timer_end", "sequence": index,
             "clock": "CLOCK_MONOTONIC", "boot_id": BOOT,
             "pid": SUPERVISOR_PID, "monotonic_ns": base_ns + 40},
        ])
    return rows


def _measure(worker, supervisor):
    return _supervisor_action_metrics(
        worker, supervisor, boot_id=BOOT, worker_pid=WORKER_PID,
        supervisor_pid=SUPERVISOR_PID, expected_epoch=2,
    )


def test_identical_worker_candidate_and_published_command_is_not_modified():
    assert _measure(_worker_trace(), _supervisor_trace()) == (1, 0)


def test_changed_final_command_is_counted_as_a_supervisor_modification():
    assert _measure(_worker_trace(), _supervisor_trace(published=[(0.02, 0.0)])) == (1, 1)


def test_reused_candidate_is_counted_once_per_supervisor_tick():
    assert _measure(
        _worker_trace(), _supervisor_trace(published=[(0.08, -0.03), (0.04, 0.0)])
    ) == (2, 1)


def test_missing_candidate_join_returns_unknown_instead_of_zero():
    assert _measure(_worker_trace(include_candidate=False), _supervisor_trace()) == (None, None)


def test_legacy_unlabelled_publish_is_joined_only_inside_a_unique_timer_interval():
    assert _measure(_worker_trace(), _supervisor_trace(tagged=False)) == (1, 0)


def test_missing_publish_return_makes_the_metric_unknown():
    assert _measure(_worker_trace(), _supervisor_trace(returns=False)) == (None, None)


def test_duplicate_publish_sequence_outside_timer_interval_makes_metric_unknown():
    trace = _supervisor_trace()
    duplicate = next(row for row in trace if row["event"] == "cmd_vel_publish_call")
    trace.append({**duplicate, "timer_sequence": 99, "monotonic_ns": 3_000_000_000})
    assert _measure(_worker_trace(), trace) == (None, None)


def test_candidate_from_another_epoch_is_rejected():
    with pytest.raises(IngestionError, match="crosses the recorded clock epoch"):
        _measure(_worker_trace(epoch=1), _supervisor_trace())


def test_duplicate_candidate_tick_makes_the_metric_unknown():
    worker = _worker_trace()
    worker.append(dict(worker[-1]))
    assert _measure(worker, _supervisor_trace()) == (None, None)
