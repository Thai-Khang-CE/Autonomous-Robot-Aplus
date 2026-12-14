import json

from robot_aplus_rl.policy_trace import find_applied_nonzero_candidate, read_complete_policy_trace


def _candidate(created_ns=12_000_000_000, linear=0.01, angular=0.0):
    return (12.1, created_ns / 1e9, linear, angular, created_ns)


def test_correlates_observed_nonzero_candidate_to_same_applied_tick():
    tick = 12_000_000_000
    records = [
        {"event": "policy_feedback_decision", "tick_started_monotonic_ns": tick,
         "reason": "applied"},
        {"event": "policy_candidate", "tick_started_monotonic_ns": tick,
         "linear_x": 0.01, "angular_z": 0.0},
    ]
    result = find_applied_nonzero_candidate(records, [_candidate()])
    assert result is not None
    assert result["tick_started_monotonic_ns"] == tick


def test_rejects_initial_arming_zero_candidate():
    tick = 12_000_000_000
    records = [
        {"event": "policy_feedback_decision", "tick_started_monotonic_ns": tick,
         "reason": "arming"},
        {"event": "policy_candidate", "tick_started_monotonic_ns": tick,
         "linear_x": 0.0, "angular_z": 0.0},
    ]
    assert find_applied_nonzero_candidate(records, [_candidate(linear=0.0)]) is None


def test_rejects_candidate_without_applied_decision():
    tick = 12_000_000_000
    records = [
        {"event": "policy_feedback_decision", "tick_started_monotonic_ns": tick,
         "reason": "arming"},
        {"event": "policy_candidate", "tick_started_monotonic_ns": tick,
         "linear_x": 0.01, "angular_z": 0.0},
    ]
    assert find_applied_nonzero_candidate(records, [_candidate()]) is None


def test_rejects_mismatched_candidate_values_or_tick():
    tick = 12_000_000_000
    records = [
        {"event": "policy_feedback_decision", "tick_started_monotonic_ns": tick,
         "reason": "applied"},
        {"event": "policy_candidate", "tick_started_monotonic_ns": tick,
         "linear_x": 0.02, "angular_z": 0.0},
    ]
    assert find_applied_nonzero_candidate(records, [_candidate()]) is None


def test_jsonl_reader_ignores_incomplete_final_record(tmp_path):
    path = tmp_path / "worker.jsonl"
    path.write_text(json.dumps({"event": "complete"}) + "\n" + '{"event":', encoding="utf-8")
    assert read_complete_policy_trace(path) == [{"event": "complete"}]
