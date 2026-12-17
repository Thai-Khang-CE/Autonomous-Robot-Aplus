import json

from robot_aplus_rl.policy_trace import (
    find_acknowledged_prearm_candidate, find_applied_nonzero_candidate,
    read_complete_policy_trace,
    worker_policy_inference_state,
)


def _candidate(created_ns=12_000_000_000, linear=0.01, angular=0.0):
    return (12.1, created_ns / 1e9, linear, angular, created_ns)


def test_correlates_observed_nonzero_candidate_to_same_applied_tick():
    tick = 12_000_000_000
    records = [
        {"event": "policy_feedback_decision", "tick_started_monotonic_ns": tick,
         "monotonic_ns": tick + 100, "reason": "applied"},
        {"event": "policy_candidate", "tick_started_monotonic_ns": tick,
         "monotonic_ns": tick + 200, "linear_x": 0.01, "angular_z": 0.0},
    ]
    result = find_applied_nonzero_candidate(records, [_candidate()])
    assert result is not None
    assert result["tick_started_monotonic_ns"] == tick


def test_rejects_initial_arming_zero_candidate():
    tick = 12_000_000_000
    records = [
        {"event": "policy_feedback_decision", "tick_started_monotonic_ns": tick,
         "monotonic_ns": tick + 100, "reason": "arming"},
        {"event": "policy_candidate", "tick_started_monotonic_ns": tick,
         "monotonic_ns": tick + 200, "linear_x": 0.0, "angular_z": 0.0},
    ]
    assert find_applied_nonzero_candidate(records, [_candidate(linear=0.0)]) is None


def test_rejects_candidate_without_applied_decision():
    tick = 12_000_000_000
    records = [
        {"event": "policy_feedback_decision", "tick_started_monotonic_ns": tick,
         "monotonic_ns": tick + 100, "reason": "arming"},
        {"event": "policy_candidate", "tick_started_monotonic_ns": tick,
         "monotonic_ns": tick + 200, "linear_x": 0.01, "angular_z": 0.0},
    ]
    assert find_applied_nonzero_candidate(records, [_candidate()]) is None


def test_rejects_mismatched_candidate_values_or_tick():
    tick = 12_000_000_000
    records = [
        {"event": "policy_feedback_decision", "tick_started_monotonic_ns": tick,
         "monotonic_ns": tick + 100, "reason": "applied"},
        {"event": "policy_candidate", "tick_started_monotonic_ns": tick,
         "monotonic_ns": tick + 200, "linear_x": 0.02, "angular_z": 0.0},
    ]
    assert find_applied_nonzero_candidate(records, [_candidate()]) is None


def test_jsonl_reader_ignores_incomplete_final_record(tmp_path):
    path = tmp_path / "worker.jsonl"
    path.write_text(json.dumps({"event": "complete"}) + "\n" + '{"event":', encoding="utf-8")
    assert read_complete_policy_trace(path) == [{"event": "complete"}]


def _current_epoch_records(tick=12_000_000_000, epoch=0):
    return [
        {"event": "policy_feedback_decision", "tick_started_monotonic_ns": tick,
         "monotonic_ns": tick + 100, "reason": "applied", "clock_epoch": epoch},
        {"event": "policy_candidate", "tick_started_monotonic_ns": tick,
         "monotonic_ns": tick + 200, "clock_epoch": epoch,
         "decision_reason": "applied", "linear_x": 0.01, "angular_z": 0.0},
    ]


def test_requires_fresh_candidate_from_watchdog_current_epoch():
    tick = 12_000_000_000
    rows = [(12.0003, 12.0, 0.01, 0.0, tick)]
    result = find_applied_nonzero_candidate(
        _current_epoch_records(tick), rows, now_wall_s=12.2,
        max_age_s=0.3, expected_epoch=0,
    )
    assert result is not None
    assert result["worker_epoch"] == 0


def test_rejects_candidate_after_watchdog_epoch_diverges():
    tick = 12_000_000_000
    rows = [(12.0003, 12.0, 0.01, 0.0, tick)]
    assert find_applied_nonzero_candidate(
        _current_epoch_records(tick, epoch=1), rows, now_wall_s=12.2,
        max_age_s=0.3, expected_epoch=0,
    ) is None


def test_rejects_candidate_preceding_latest_worker_epoch_invalidation():
    tick = 12_000_000_000
    records = _current_epoch_records(tick, epoch=0)
    records.append({
        "event": "policy_input_epoch_invalidated",
        "monotonic_ns": tick + 150_000_000,
        "next_worker_epoch": 1,
    })
    rows = [(12.0003, 12.0, 0.01, 0.0, tick)]
    assert find_applied_nonzero_candidate(
        records, rows, now_wall_s=12.2, max_age_s=0.3, expected_epoch=0,
    ) is None


def test_rejects_stale_candidate_even_when_ros_received_timestamp_is_recent():
    tick = 11_500_000_000
    rows = [(12.1, 11.5, 0.01, 0.0, tick)]
    assert find_applied_nonzero_candidate(
        _current_epoch_records(tick), rows, now_wall_s=12.2,
        max_age_s=0.3, expected_epoch=0,
    ) is None


def test_rejects_malformed_candidate_timestamps():
    tick = 12_000_000_000
    rows = [(float("nan"), 12.0, 0.01, 0.0, tick)]
    assert find_applied_nonzero_candidate(
        _current_epoch_records(tick), rows, now_wall_s=12.2,
        max_age_s=0.3, expected_epoch=0,
    ) is None


def test_accepts_fresh_candidate_after_invalidation_in_matching_new_epoch():
    tick = 12_000_000_000
    records = _current_epoch_records(tick, epoch=1)
    records.insert(0, {
        "event": "policy_input_epoch_invalidated",
        "monotonic_ns": tick - 100,
        "next_worker_epoch": 1,
    })
    rows = [(12.0003, 12.0, 0.01, 0.0, tick)]
    result = find_applied_nonzero_candidate(
        records, rows, now_wall_s=12.2, max_age_s=0.3, expected_epoch=1,
    )
    assert result is not None
    assert result["worker_epoch"] == 1



def test_rejects_old_nonzero_candidate_after_latest_zero_decision_in_new_epoch():
    old_tick = 12_000_000_000
    new_tick = 12_100_000_000
    records = _current_epoch_records(old_tick, epoch=0) + [
        {"event": "policy_feedback_decision", "tick_started_monotonic_ns": new_tick,
         "monotonic_ns": new_tick + 100, "reason": "applied", "clock_epoch": 1},
        {"event": "policy_candidate", "tick_started_monotonic_ns": new_tick,
         "monotonic_ns": new_tick + 200, "clock_epoch": 1,
         "decision_reason": "applied", "linear_x": 0.0, "angular_z": 0.0},
    ]
    rows = [
        (12.0003, 12.0, 0.01, 0.0, old_tick),
        (12.1003, 12.1, 0.0, 0.0, new_tick),
    ]

    assert find_applied_nonzero_candidate(
        records, rows, now_wall_s=12.2, max_age_s=0.3, expected_epoch=0,
    ) is None


def test_rejects_untraced_latest_topic_candidate_instead_of_reusing_old_nonzero():
    old_tick = 12_000_000_000
    latest_tick = 12_050_000_000
    rows = [
        (12.0003, 12.0, 0.01, 0.0, old_tick),
        (12.0503, 12.05, 0.02, 0.0, latest_tick),
    ]

    assert find_applied_nonzero_candidate(
        _current_epoch_records(old_tick), rows, now_wall_s=12.2,
        max_age_s=0.3, expected_epoch=0,
    ) is None



def test_rejects_old_nonzero_candidate_after_later_zero_in_same_epoch():
    old_tick = 12_000_000_000
    new_tick = 12_100_000_000
    records = _current_epoch_records(old_tick, epoch=0) + [
        {"event": "policy_feedback_decision", "tick_started_monotonic_ns": new_tick,
         "monotonic_ns": new_tick + 100, "reason": "applied", "clock_epoch": 0},
        {"event": "policy_candidate", "tick_started_monotonic_ns": new_tick,
         "monotonic_ns": new_tick + 200, "clock_epoch": 0,
         "decision_reason": "applied", "linear_x": 0.0, "angular_z": 0.0},
    ]
    rows = [
        (12.0003, 12.0, 0.01, 0.0, old_tick),
        (12.1003, 12.1, 0.0, 0.0, new_tick),
    ]

    assert find_applied_nonzero_candidate(
        records, rows, now_wall_s=12.2, max_age_s=0.3, expected_epoch=0,
    ) is None


def test_accepts_newest_candidate_when_latest_trace_and_ros_row_match():
    old_tick = 12_000_000_000
    newest_tick = 12_100_000_000
    newest_records = _current_epoch_records(newest_tick, epoch=0)
    newest_records[-1]["linear_x"] = 0.02
    newest_records[-1]["angular_z"] = 0.01
    records = _current_epoch_records(old_tick, epoch=0) + newest_records
    rows = [
        (12.0003, 12.0, 0.01, 0.0, old_tick),
        (12.1003, 12.1, 0.02, 0.01, newest_tick),
    ]

    result = find_applied_nonzero_candidate(
        records, rows, now_wall_s=12.2, max_age_s=0.3, expected_epoch=0,
    )

    assert result is not None
    assert result["tick_started_monotonic_ns"] == newest_tick
    assert result["linear_x"] == 0.02
    assert result["angular_z"] == 0.01

def test_worker_inference_state_waits_while_worker_is_topology_gated():
    records = [{
        "event": "policy_feedback_decision",
        "tick_started_monotonic_ns": 12_000_000_000,
        "monotonic_ns": 12_000_000_100,
        "reason": "clock_topology_unverified",
        "clock_epoch": 0,
    }]
    state = worker_policy_inference_state(records, expected_epoch=0)
    assert state["state"] == "waiting_for_applied_current_epoch_decision"
    assert state["hard_failure"] is False


def test_worker_inference_state_accepts_applied_decision_in_current_epoch():
    state = worker_policy_inference_state(
        _current_epoch_records(tick=12_000_000_000, epoch=0), expected_epoch=0
    )
    assert state["state"] == "applied_current_epoch"
    assert state["hard_failure"] is False


def test_worker_inference_state_rejects_worker_epoch_mismatch():
    state = worker_policy_inference_state(
        _current_epoch_records(tick=12_000_000_000, epoch=1), expected_epoch=0
    )
    assert state["state"] == "failed_closed"
    assert state["reason"] == "worker_epoch_mismatch"


def test_worker_inference_state_rejects_localization_boundary_and_monitor_fault():
    records = _current_epoch_records(tick=12_000_000_000, epoch=0)
    records[0]["localization_reason"] = "localization_boundary_requires_new_session"
    state = worker_policy_inference_state(records, expected_epoch=0)
    assert state["reason"] == "localization_session_boundary"
    records[0]["localization_reason"] = None
    records.append({"event": "localization_monitor_fault_latched"})
    state = worker_policy_inference_state(records, expected_epoch=0)
    assert state["reason"] == "localization_monitor_fault_latched"


def test_worker_inference_state_rejects_decision_preceding_epoch_invalidation():
    records = _current_epoch_records(tick=12_000_000_000, epoch=0)
    records.append({
        "event": "policy_input_epoch_invalidated",
        "monotonic_ns": 12_000_000_150,
        "next_worker_epoch": 1,
    })
    state = worker_policy_inference_state(records, expected_epoch=0)
    assert state["state"] == "failed_closed"
    assert state["reason"] == "worker_epoch_transition_pending"


def test_worker_inference_state_accepts_applied_tick_after_matching_invalidation():
    records = [{
        "event": "policy_input_epoch_invalidated",
        "monotonic_ns": 12_000_000_100,
        "next_worker_epoch": 1,
    }] + _current_epoch_records(tick=12_100_000_000, epoch=1)
    state = worker_policy_inference_state(records, expected_epoch=1)
    assert state["state"] == "applied_current_epoch"
    assert state["hard_failure"] is False

def _prearm_barrier(barrier_id="barrier-1", tick=12_000_000_000):
    return {
        "event": "trace_visibility_barrier",
        "clock": "CLOCK_MONOTONIC",
        "barrier_id": barrier_id,
        "through_tick_started_monotonic_ns": tick,
    }


def test_prearm_candidate_requires_visible_fifo_barrier_and_finishes_before_deadline():
    tick = 12_001_000_000
    rows = [(12.0013, 12.001, 0.01, 0.0, tick)]
    records = _current_epoch_records(tick) + [_prearm_barrier(tick=tick)]

    result = find_acknowledged_prearm_candidate(
        records, rows, barrier_id="barrier-1", acknowledged_tick=tick,
        correlation_started_wall_s=12.0, correlation_deadline_wall_s=12.3,
        snapshot_completed_wall_s=12.3, max_age_s=0.3, expected_epoch=0,
    )

    assert result is not None
    assert result["tick_started_monotonic_ns"] == tick


def test_prearm_candidate_rejects_missing_or_mismatched_barrier():
    tick = 12_000_000_000
    rows = [(12.0003, 12.0, 0.01, 0.0, tick)]
    records = _current_epoch_records(tick)

    assert find_acknowledged_prearm_candidate(
        records, rows, barrier_id="barrier-1", acknowledged_tick=tick,
        correlation_started_wall_s=11.9, correlation_deadline_wall_s=12.3,
        snapshot_completed_wall_s=12.1, max_age_s=0.3, expected_epoch=0,
    ) is None
    assert find_acknowledged_prearm_candidate(
        records + [_prearm_barrier(tick=tick + 1)], rows,
        barrier_id="barrier-1", acknowledged_tick=tick,
        correlation_started_wall_s=11.9, correlation_deadline_wall_s=12.3,
        snapshot_completed_wall_s=12.1, max_age_s=0.3, expected_epoch=0,
    ) is None


def test_prearm_candidate_rejects_visibility_after_original_deadline():
    tick = 12_000_000_000
    rows = [(12.0003, 12.0, 0.01, 0.0, tick)]
    records = _current_epoch_records(tick) + [_prearm_barrier(tick=tick)]

    assert find_acknowledged_prearm_candidate(
        records, rows, barrier_id="barrier-1", acknowledged_tick=tick,
        correlation_started_wall_s=11.9, correlation_deadline_wall_s=12.3,
        snapshot_completed_wall_s=12.300001, max_age_s=0.3, expected_epoch=0,
    ) is None
